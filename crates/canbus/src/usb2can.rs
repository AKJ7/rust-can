//! 8devices' USB2CAN adapter, through its library `usb2can.dll` with the CANAL API.
//!
//! The library is for Windows, and there is only one for 32-bit programs. On Linux, the
//! adapter is a network interface; use `socketcan`.
//!
//! The interface name is `usb2can`. The channel is the serial number of the adapter, such as
//! `ED000200`; without one, it is the first that is connected. These options are read from
//! [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `serial` | | the serial number, instead of the channel |
//! | `flags` | 8 | what `CanalOpen` gets as its flags |
//! | `dll` | | the path of the library, as python-can calls it |
//! | `library` | | the same; else `RUST_CAN_USB2CAN_LIBRARY` |
//!
//! - **Bitrates** default to 500 kbit/s. They are given to the adapter in whole kbit/s, with
//!   1000 as the most. An exact timing is for a clock of 32 MHz.
//! - **Times** are the computer's: the unit of the adapter's is not documented.
//! - **Listen-only mode** is refused, as python-can knows no flag for it.
//!
//! Ported from python-can's `usb2can`. That looks for adapters with Windows' management
//! service; here, the USB devices are listed.
#![allow(unsafe_code)]

use std::ffi::{CString, c_char};
use std::path::PathBuf;
use std::time::Duration;

use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{
    Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, classic_timing, flags, messages_lost,
    violation,
};
use crate::{
    Bus, BusConfig, Capabilities, Error, ErrorClass, ErrorFrame, ErrorKind, Frame, Message,
    Options, ProtocolViolation, Result, Timing,
};

const CLOCK: u32 = 32_000_000;
const DEFAULT_FLAGS: u32 = 8;
/// As Linux's driver has them.
#[cfg(any(target_os = "linux", target_os = "macos", windows))]
const USB_IDS: [(u16, u16); 1] = [(0x0483, 0x1234)];

const EXTENDED: u32 = 1;
const REMOTE: u32 = 2;
const ERROR: u32 = 4;
/// On every message to send. python-can has it without a name.
const SENDING: u32 = 0x8000_0000;

const OK: i32 = 0;
const FIFO_EMPTY: i32 = 8;
const FIFO_FULL: i32 = 9;
const OVERRUN: i32 = 18;
const RECEIVE_EMPTY: i32 = 19;
const TRANSMIT_FULL: i32 = 21;
const TIMEOUT: i32 = 32;
const NOT_OPEN: i32 = 33;
const COMMUNICATION: i32 = 37;

/// `ulong` and `long` have 32 bits, as this is only for Windows.
#[repr(C)]
#[derive(Clone, Copy)]
struct CanalMessage {
    flags: u32,
    /// For the driver.
    obid: u32,
    id: u32,
    len: u8,
    data: [u8; 8],
    time: u32,
}

crate::vendor_library! {
    struct Api("8devices' USB2CAN") {
        env: "RUST_CAN_USB2CAN_LIBRARY",
        names: ["usb2can.dll"],
        locations: [],
        abi: "system",
        required {
            fn CanalOpen(config: *const c_char, flags: u32) -> i32;
            fn CanalClose(handle: i32) -> i32;
            fn CanalSend(handle: i32, message: *const CanalMessage) -> i32;
            fn CanalReceive(handle: i32, message: *mut CanalMessage) -> i32;
            fn CanalBlockingReceive(handle: i32, message: *mut CanalMessage, millis: u32) -> i32;
        }
    }
}

fn failed(kind: ErrorKind, doing: &str, code: i32) -> Error {
    let why = match code {
        1 => "wrong bitrate",
        2 => "bus-off",
        3 => "error passive",
        4 => "error warning",
        5 => "invalid identifier",
        6 => "invalid message",
        7 => "invalid channel",
        FIFO_EMPTY => "the queue is empty",
        FIFO_FULL => "the queue is full",
        10 => "wrong size of a queue",
        12 => "unspecified error",
        13 => "hardware error",
        14 => "initialization failed",
        15 => "not initialized",
        16 => "initialized already",
        17 => "not supported",
        OVERRUN => "overrun",
        20 => "wrong value of a register",
        28 => "a library is missing",
        30 => "only one program can use it",
        31 => "the adapter's driver is missing",
        TIMEOUT => "timeout",
        NOT_OPEN => "the adapter is not open",
        34 => "invalid parameter",
        35 => "out of memory",
        36 => "internal error",
        COMMUNICATION => "the adapter doesn't answer",
        _ => "unknown error",
    };
    Error::new(kind, format!("{doing}: {why}")).with_code(code.into())
}

struct Usb2can {
    api: &'static Api,
    handle: i32,
}

#[cfg(any(target_os = "linux", target_os = "macos", windows))]
fn serial_numbers() -> Result<Vec<String>> {
    crate::usb::serial_numbers("usb2can", &USB_IDS)
}

#[cfg(not(any(target_os = "linux", target_os = "macos", windows)))]
fn serial_numbers() -> Result<Vec<String>> {
    Ok(Vec::new())
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let mut basics = Basics::new(config, &mut options)?;
    let serial = options.string("serial").filter(|s| !s.is_empty());
    let flags = options.int("flags")?.unwrap_or(DEFAULT_FLAGS);
    let dll = options.string("dll").map(PathBuf::from);
    options.finish();
    basics.refuse("the USB2CAN library", true, false, true)?;
    let speed = if let Some(Timing::Classic(timing)) = &basics.timing {
        let t = classic_timing(Some(timing), basics.bitrate, CLOCK)?;
        basics.bitrate = t.bitrate();
        format!("0;{};{};{};{}", t.tseg1(), t.tseg2(), t.sjw(), t.brp())
    } else {
        let kbaud = (basics.bitrate / 1000).min(1000);
        basics.bitrate = kbaud * 1000;
        kbaud.to_string()
    };
    if basics.bitrate == 0 {
        let message = "the adapter can't do less than 1 kbit/s";
        return Err(Error::new(ErrorKind::InvalidInput, message));
    }

    let api = Api::load(basics.library.or(dll).as_deref())?;
    basics.library = None;
    let channel = match serial.unwrap_or_else(|| config.channel.trim().to_owned()) {
        serial if serial.is_empty() => serial_numbers()?.into_iter().next().ok_or_else(|| {
            let message = "no USB2CAN adapter is connected";
            Error::new(ErrorKind::Initialization, message)
        })?,
        serial => serial,
    };
    let setup = CString::new(format!("{channel};{speed}"))
        .ok()
        .filter(|_| channel.is_ascii() && !channel.contains(';'))
        .ok_or_else(|| {
            let message = format!("`{channel}` is not a serial number");
            Error::new(ErrorKind::InvalidInput, message)
        })?;
    // SAFETY: the setup is a C string.
    let handle = unsafe { (api.CanalOpen)(setup.as_ptr(), flags) };
    if handle <= 0 {
        let message = format!("can't open the USB2CAN adapter {channel}");
        let error = Error::new(ErrorKind::Initialization, message);
        return Err(error.with_code(handle.into()));
    }
    let info = basics.info(
        "usb2can",
        channel,
        Capabilities::CONFIGURE | Capabilities::ERROR_FRAMES,
    );
    let driver = Usb2can { api, handle };
    Ok(Box::new(DriverBus::new(info, false, driver)))
}

fn operation(doing: &str, code: i32) -> Error {
    let kind = match code {
        NOT_OPEN | COMMUNICATION => ErrorKind::Closed,
        _ => ErrorKind::Operation,
    };
    failed(kind, doing, code)
}

impl Driver for Usb2can {
    const TELLS_LOSSES: bool = true;

    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let message = CanalMessage {
            flags: SENDING | flags(&[(frame.extended, EXTENDED), (frame.remote, REMOTE)]),
            obid: 0,
            id: frame.id,
            len: frame.len,
            data: frame.classic_data(),
            time: 0,
        };
        // SAFETY: the adapter is open, and the message is only read.
        match unsafe { (self.api.CanalSend)(self.handle, &raw const message) } {
            OK => Ok(true),
            FIFO_FULL | TRANSMIT_FULL => Ok(false),
            code => Err(operation("can't send", code)),
        }
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut m = CanalMessage {
            flags: 0,
            obid: 0,
            id: 0,
            len: 0,
            data: [0; 8],
            time: 0,
        };
        // 0 would be forever, and what is left of a millisecond shouldn't be spent on asking.
        let millis = u32::try_from(wait.as_micros().div_ceil(1000)).unwrap_or(u32::MAX);
        // SAFETY: the adapter is open, and there is room for a message.
        let code = unsafe {
            if millis == 0 {
                (self.api.CanalReceive)(self.handle, &raw mut m)
            } else {
                (self.api.CanalBlockingReceive)(self.handle, &raw mut m, millis)
            }
        };
        let frame: Frame = match code {
            OK if m.flags & ERROR != 0 => ErrorFrame::new(ErrorClass::BUS_ERROR).into(),
            OK => RawFrame {
                id: m.id,
                extended: m.flags & EXTENDED != 0,
                remote: m.flags & REMOTE != 0,
                fd: false,
                brs: false,
                esi: false,
                len: m.len.into(),
                data: &m.data,
            }
            .build()?,
            FIFO_EMPTY | RECEIVE_EMPTY | TIMEOUT => return Ok(Reading::Empty),
            OVERRUN => return Ok(Reading::Lost(messages_lost())),
            22 => violation(ProtocolViolation::Stuff).into(),
            23 => violation(ProtocolViolation::Form).into(),
            24 => violation(ProtocolViolation::Ack).into(),
            25 => violation(ProtocolViolation::Bit1).into(),
            26 => violation(ProtocolViolation::Bit0).into(),
            27 => violation(ProtocolViolation::Crc).into(),
            code => return Err(operation("can't receive", code)),
        };
        Ok(Reading::Message(Message::now(frame)))
    }
}

impl Drop for Usb2can {
    fn drop(&mut self) {
        // SAFETY: the handle is not used again.
        let code = unsafe { (self.api.CanalClose)(self.handle) };
        if code != OK {
            log::debug!("usb2can: {}", operation("can't close the adapter", code));
        }
    }
}

/// The adapters that are connected, if there is a library for them.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    Api::load(None)?;
    let serials = serial_numbers()?.into_iter();
    let detected = serials.map(|serial| {
        let description = format!("USB2CAN {serial}");
        Detected::new(BusConfig::new("usb2can", serial), description)
    });
    Ok(detected.collect())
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
        assert_eq!(size_of::<CanalMessage>(), 28);
        assert_eq!(offset_of!(CanalMessage, id), 8);
        assert_eq!(offset_of!(CanalMessage, len), 12);
        assert_eq!(offset_of!(CanalMessage, data), 13);
        assert_eq!(offset_of!(CanalMessage, time), 24);
    }
}
