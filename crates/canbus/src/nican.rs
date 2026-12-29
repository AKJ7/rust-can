//! National Instruments' older CAN interfaces, through `nican.dll`.
//!
//! The library is for Windows, and only for 32-bit programs. It comes with NI-CAN. Interfaces
//! that NI-XNET supports are better used with `nixnet`.
//!
//! The interface name is `nican`, and the channel is the name of the network interface object,
//! `CAN0` by default. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `log_errors` | true | errors on the bus are messages |
//! | `library` | | the path of the library; else `RUST_CAN_NICAN_LIBRARY` |
//!
//! - **Bitrates** are what was set in NI's Measurement & Automation Explorer, if the
//!   configuration has none. An exact timing can't be set.
//! - **Listen-only mode** can't be set.
//! - **Filters** work in this library. python-can gives them to the adapter, which takes only
//!   one per kind of identifier, and only when the bus opens.
//!
//! Ported from python-can's `nican`.
#![allow(unsafe_code)]

use std::ffi::{CStr, CString, c_char, c_void};
use std::time::Duration;

use crate::detect;
use crate::vendor::{Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, flags};
use crate::{
    Bus, BusConfig, BusState, Capabilities, Error, ErrorClass, ErrorFrame, ErrorKind, Frame,
    Message, Options, Result, Timestamp, TimestampSource,
};

const START_ON_OPEN: u32 = 0x8000_0006;
const BAUD_RATE: u32 = 0x8000_0007;
const COMPARE_STANDARD: u32 = 0x8001_0001;
const MASK_STANDARD: u32 = 0x8001_0002;
const COMPARE_EXTENDED: u32 = 0x8001_0003;
const MASK_EXTENDED: u32 = 0x8001_0004;
const LOG_ERRORS: u32 = 0x8001_000A;

const START: u32 = 0x8000_0001;
const RESET: u32 = 0x8000_0003;
const READ_AVAILABLE: u32 = 1;

/// 0xBFF62001.
const TIMEOUT: i32 = -1_074_388_991;
/// 0xBFF62008: the write queue is full. python-can doesn't know this one; it is from NI's
/// list of errors.
const WRITE_OVERFLOW: i32 = -1_074_388_984;

const EXTENDED: u32 = 0x2000_0000;
const TYPE_REMOTE: u8 = 1;
const TYPE_ERROR: u8 = 2;

/// From 1601, where Windows' time starts, to 1970, in units of 100 ns.
const TO_1970: u64 = 116_444_736_000_000_000;

/// `ulong` has 32 bits, as this is only for Windows.
#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct Received {
    /// In units of 100 ns since 1601.
    time: u64,
    id: u32,
    kind: u8,
    len: u8,
    data: [u8; 8],
}

/// python-can gives its size with the padding at the end.
#[repr(C)]
struct Sent {
    id: u32,
    remote: u8,
    len: u8,
    data: [u8; 8],
}

crate::vendor_library! {
    struct Api("NI-CAN") {
        env: "RUST_CAN_NICAN_LIBRARY",
        names: ["nican.dll"],
        locations: [],
        abi: "system",
        required {
            fn ncConfig(name: *const c_char, count: u32, attributes: *const u32, values: *const u32)
                -> i32;
            fn ncOpenObject(name: *const c_char, handle: *mut u32) -> i32;
            fn ncCloseObject(handle: u32) -> i32;
            fn ncAction(handle: u32, operation: u32, parameter: u32) -> i32;
            fn ncRead(handle: u32, size: u32, data: *mut c_void) -> i32;
            fn ncWrite(handle: u32, size: u32, data: *const c_void) -> i32;
            fn ncWaitForState(handle: u32, desired: u32, millis: u32, state: *mut u32) -> i32;
            fn ncStatusToString(status: i32, size: u32, text: *mut c_char);
        }
    }
}

impl Api {
    fn text(&self, status: i32) -> String {
        let mut text = [0_u8; 1024];
        // SAFETY: there is room for one byte less than it is told, so that it ends with a 0.
        unsafe { (self.ncStatusToString)(status, 1023, text.as_mut_ptr().cast()) };
        let text = CStr::from_bytes_until_nul(&text).unwrap_or_default();
        text.to_string_lossy().trim().to_owned()
    }

    /// Negative numbers are errors, and positive ones only warnings.
    fn checked(&self, kind: ErrorKind, doing: &str, status: i32) -> Result<()> {
        if status < 0 {
            let message = format!("{doing}: {}", self.text(status));
            return Err(Error::new(kind, message).with_code(status.into()));
        }
        if status > 0 {
            log::warn!("nican: {doing}: {}", self.text(status));
        }
        Ok(())
    }
}

struct Nican {
    api: &'static Api,
    handle: u32,
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let basics = Basics::new(config, &mut options)?;
    let log_errors = options.bool("log_errors")?.unwrap_or(true);
    options.finish();
    basics.refuse("NI-CAN", true, true, true)?;
    let channel = match config.channel.trim() {
        "" => "CAN0",
        channel => channel,
    };
    let name = CString::new(channel)
        .map_err(|_| Error::new(ErrorKind::InvalidInput, "the channel contains a zero byte"))?;

    let mut settings = vec![
        (START_ON_OPEN, 1),
        (LOG_ERRORS, log_errors.into()),
        (COMPARE_STANDARD, 0),
        (MASK_STANDARD, 0),
        (COMPARE_EXTENDED, 0),
        (MASK_EXTENDED, 0),
    ];
    let bitrate = config.nominal_bitrate();
    settings.extend(bitrate.map(|bitrate| (BAUD_RATE, bitrate)));
    let (attributes, values): (Vec<u32>, Vec<u32>) = settings.into_iter().unzip();
    let count = u32::try_from(attributes.len()).unwrap_or(0);

    let api = Api::load(basics.library.as_deref())?;
    // SAFETY: the name is a C string, and there are as many of both as it says.
    let status =
        unsafe { (api.ncConfig)(name.as_ptr(), count, attributes.as_ptr(), values.as_ptr()) };
    let failed = ErrorKind::Initialization;
    api.checked(failed, &format!("can't configure {channel}"), status)?;
    let mut handle = 0;
    // SAFETY: as above, and there is room for the handle.
    let status = unsafe { (api.ncOpenObject)(name.as_ptr(), &raw mut handle) };
    api.checked(failed, &format!("can't open {channel}"), status)?;

    let mut capabilities = Capabilities::HARDWARE_TIMESTAMPS | Capabilities::CONFIGURE;
    capabilities.set(Capabilities::ERROR_FRAMES, log_errors);
    let mut info = basics.info("nican", channel, capabilities);
    info.bitrate = bitrate;
    Ok(Box::new(DriverBus::new(info, false, Nican { api, handle })))
}

impl Driver for Nican {
    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let message = Sent {
            id: frame.id | flags(&[(frame.extended, EXTENDED)]),
            remote: frame.remote.into(),
            len: frame.len,
            data: frame.classic_data(),
        };
        let size = u32::try_from(size_of::<Sent>()).unwrap_or(0);
        // SAFETY: the object is open, and the message is only read, and as large as it says.
        let status = unsafe { (self.api.ncWrite)(self.handle, size, (&raw const message).cast()) };
        if status == WRITE_OVERFLOW {
            return Ok(false);
        }
        self.api
            .checked(ErrorKind::Operation, "can't send", status)?;
        Ok(true)
    }

    /// `ncWaitForState` must only be called by one thread at a time, which the turns of
    /// receiving are for. Sending doesn't need it.
    fn read(&self, wait: Duration) -> Result<Reading> {
        let millis = u32::try_from(wait.as_micros().div_ceil(1000)).unwrap_or(u32::MAX - 1);
        let mut state = 0;
        // SAFETY: the object is open, and there is room for the state.
        let status = unsafe {
            (self.api.ncWaitForState)(self.handle, READ_AVAILABLE, millis, &raw mut state)
        };
        if status == TIMEOUT {
            return Ok(Reading::Empty);
        }
        let failed = ErrorKind::Operation;
        self.api
            .checked(failed, "can't wait for messages", status)?;
        let mut m = Received::default();
        let size = u32::try_from(size_of::<Received>()).unwrap_or(0);
        // SAFETY: the object is open, and there is as much room as it says.
        let status = unsafe { (self.api.ncRead)(self.handle, size, (&raw mut m).cast()) };
        self.api.checked(failed, "can't receive", status)?;
        let frame: Frame = if m.kind == TYPE_ERROR {
            // What the numbers mean is only documented as texts.
            log::debug!("nican: error {:#x} on the bus", { m.id });
            ErrorFrame::new(ErrorClass::BUS_ERROR).into()
        } else {
            RawFrame {
                id: m.id,
                extended: m.id & EXTENDED != 0,
                remote: m.kind == TYPE_REMOTE,
                fd: false,
                brs: false,
                esi: false,
                len: m.len.into(),
                data: &{ m.data },
            }
            .build()?
        };
        let nanos = m.time.saturating_sub(TO_1970).saturating_mul(100);
        let time = Timestamp::from_nanos(nanos, TimestampSource::Hardware);
        Ok(Reading::Message(Message::new(frame, time)))
    }

    /// Restarts the controller, as after bus-off. This empties both queues.
    fn set_state(&self, state: BusState) -> Result<()> {
        if state != BusState::Active {
            let message = "NI-CAN can only make the controller active";
            return Err(Error::new(ErrorKind::Unsupported, message));
        }
        for operation in [RESET, START] {
            // SAFETY: plain numbers.
            let status = unsafe { (self.api.ncAction)(self.handle, operation, 0) };
            self.api
                .checked(ErrorKind::Operation, "can't restart the controller", status)?;
        }
        Ok(())
    }
}

impl Drop for Nican {
    fn drop(&mut self) {
        // SAFETY: the handle is not used again.
        let status = unsafe { (self.api.ncCloseObject)(self.handle) };
        let closed = self
            .api
            .checked(ErrorKind::Operation, "can't close the object", status);
        if let Err(e) = closed {
            log::debug!("nican: {e}");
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

    /// As python-can declares them for Windows.
    #[test]
    fn layout() {
        assert_eq!(size_of::<Received>(), 22);
        assert_eq!(offset_of!(Received, id), 8);
        assert_eq!(offset_of!(Received, data), 14);
        assert_eq!(size_of::<Sent>(), 16);
        assert_eq!(offset_of!(Sent, data), 6);
        assert_eq!(TIMEOUT.to_ne_bytes(), 0xBFF6_2001_u32.to_ne_bytes());
        assert_eq!(WRITE_OVERFLOW.to_ne_bytes(), 0xBFF6_2008_u32.to_ne_bytes());
    }
}
