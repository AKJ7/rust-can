//! Thorsis Technologies' (ifak system's) isCAN adapters, through `iscandrv.dll`.
//!
//! The library is for Windows and comes with the adapter's driver.
//!
//! The interface name is `iscan`, and the channel is the number of the device, `0` by
//! default. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `poll_interval` | 0.001 | how many seconds to wait before looking for messages again |
//! | `library` | | the path of the library; else `RUST_CAN_ISCAN_LIBRARY` |
//!
//! - **Bitrates** are 5, 10, 20, 50, 100, 125, 250, 500 (the default), 800 and 1000 kbit/s. An
//!   exact timing can't be set.
//! - **Times** are the computer's, as the adapter gives none.
//! - **Errors** on the bus, such as bus-off, are errors of receiving, not messages.
//! - **Detection** finds nothing: the library can't list devices.
//!
//! Ported from python-can's `iscan`, which waits 10 ms before it looks for messages again,
//! and fails when the adapter is still sending. Here, that is waited for.
#![allow(unsafe_code)]

use std::sync::Mutex;
use std::thread;
use std::time::Duration;

use crate::detect;
use crate::vendor::{
    Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, listed, lock, messages_lost,
    poll_interval,
};
use crate::{Bus, BusConfig, Capabilities, Error, ErrorKind, Message, Options, Result};

const BITRATES: &[(u32, u8)] = &[
    (5_000, 0),
    (10_000, 1),
    (20_000, 2),
    (50_000, 3),
    (100_000, 4),
    (125_000, 5),
    (250_000, 6),
    (500_000, 7),
    (800_000, 8),
    (1_000_000, 9),
];

const OK: u8 = 0;
const NO_ACCESS: u8 = 1;
const NOT_FOUND: u8 = 2;
const TRANSMITTING: u8 = 7;
const NO_MESSAGE: u8 = 8;
const BUFFER_OVERRUN: u8 = 11;
const DATA_OVERRUN: u8 = 19;

/// `ulong` has 32 bits, as this is only for Windows.
#[repr(C)]
#[derive(Clone, Copy)]
struct RawMessage {
    id: u32,
    extended: u8,
    remote: u8,
    len: u8,
    data: [u8; 8],
}

crate::vendor_library! {
    struct Api("the isCAN driver") {
        env: "RUST_CAN_ISCAN_LIBRARY",
        names: ["iscandrv.dll"],
        locations: [],
        abi: "C",
        required {
            fn isCAN_DeviceInitEx(device: u8, baudrate: u8) -> u8;
            fn isCAN_ReceiveMessageEx(device: u8, message: *mut RawMessage) -> u8;
            fn isCAN_TransmitMessageEx(device: u8, message: *const RawMessage) -> u8;
            fn isCAN_CloseDevice(device: u8) -> u8;
        }
    }
}

fn failed(kind: ErrorKind, doing: &str, code: u8) -> Error {
    let why = match code {
        NO_ACCESS => "no access to the device",
        NOT_FOUND => "there is no such device",
        3 => "the driver failed",
        4 => "invalid parameter",
        5 => "only possible when online",
        6 => "the device doesn't answer",
        TRANSMITTING => "the device is sending a message",
        NO_MESSAGE => "no message received",
        9 => "the thread is not started",
        10 => "the thread is started already",
        BUFFER_OVERRUN => "buffer overrun",
        12 => "the device is not initialized",
        15 => "another program is using the device",
        16 => "bus error",
        17 => "bus-off",
        18 => "error passive",
        DATA_OVERRUN => "data overrun",
        20 => "error warning",
        30 => "send error",
        31 => "nobody acknowledged the message",
        32 => "critical bus error",
        35 => "the callback thread is blocked",
        40 => "a licence number is needed",
        _ => "unknown error",
    };
    Error::new(kind, format!("{doing}: {why}")).with_code(code.into())
}

struct Iscan {
    api: &'static Api,
    device: u8,
    pause: Duration,
    /// Held for each call. What the library does with threads is not documented.
    calls: Mutex<()>,
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let basics = Basics::new(config, &mut options)?;
    let pause = poll_interval(&mut options, Duration::from_millis(1))?;
    options.finish();
    basics.refuse("isCAN", true, true, true)?;
    let baudrate = listed(BITRATES, basics.bitrate)?;
    let channel = match config.channel.trim() {
        "" => "0",
        channel => channel,
    };
    let device: u8 = channel.parse().map_err(|_| {
        let message = format!("`{channel}` is not the number of an isCAN device");
        Error::new(ErrorKind::InvalidInput, message)
    })?;
    let api = Api::load(basics.library.as_deref())?;
    // SAFETY: plain numbers.
    let code = unsafe { (api.isCAN_DeviceInitEx)(device, baudrate) };
    if code != OK {
        let doing = format!("can't open isCAN device {device}");
        return Err(failed(ErrorKind::Initialization, &doing, code));
    }
    let info = basics.info("iscan", channel, Capabilities::CONFIGURE);
    let driver = Iscan {
        api,
        device,
        pause,
        calls: Mutex::default(),
    };
    Ok(Box::new(DriverBus::new(info, false, driver)))
}

fn operation(doing: &str, code: u8) -> Error {
    let kind = match code {
        NO_ACCESS | NOT_FOUND => ErrorKind::Closed,
        _ => ErrorKind::Operation,
    };
    failed(kind, doing, code)
}

impl Driver for Iscan {
    const TELLS_LOSSES: bool = true;

    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let message = RawMessage {
            id: frame.id,
            extended: frame.extended.into(),
            remote: frame.remote.into(),
            len: frame.len,
            data: frame.classic_data(),
        };
        let _calls = lock(&self.calls);
        // SAFETY: the device is open, and the message is only read.
        match unsafe { (self.api.isCAN_TransmitMessageEx)(self.device, &raw const message) } {
            OK => Ok(true),
            TRANSMITTING => Ok(false),
            code => Err(operation("can't send", code)),
        }
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut m = RawMessage {
            id: 0,
            extended: 0,
            remote: 0,
            len: 0,
            data: [0; 8],
        };
        let code = {
            let _calls = lock(&self.calls);
            // SAFETY: the device is open, and there is room for a message.
            unsafe { (self.api.isCAN_ReceiveMessageEx)(self.device, &raw mut m) }
        };
        match code {
            OK => {
                let frame = RawFrame {
                    id: m.id,
                    extended: m.extended != 0,
                    remote: m.remote != 0,
                    fd: false,
                    brs: false,
                    esi: false,
                    len: m.len.into(),
                    data: &m.data,
                };
                Ok(Reading::Message(Message::now(frame.build()?)))
            }
            NO_MESSAGE => {
                thread::sleep(wait.min(self.pause));
                Ok(Reading::Empty)
            }
            BUFFER_OVERRUN | DATA_OVERRUN => Ok(Reading::Lost(messages_lost())),
            code => Err(operation("can't receive", code)),
        }
    }
}

impl Drop for Iscan {
    fn drop(&mut self) {
        // SAFETY: the device is not used again.
        let code = unsafe { (self.api.isCAN_CloseDevice)(self.device) };
        if code != OK {
            log::debug!("iscan: {}", operation("can't close the device", code));
        }
    }
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Api::load(None)?.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;

    /// As python-can declares it for Windows.
    #[test]
    fn layout() {
        assert_eq!(size_of::<RawMessage>(), 16);
        assert_eq!(offset_of!(RawMessage, extended), 4);
        assert_eq!(offset_of!(RawMessage, len), 6);
        assert_eq!(offset_of!(RawMessage, data), 7);
    }
}
