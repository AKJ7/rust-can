//! Kvaser's LIN adapters, through `LINlib`.
//!
//! The library has no way to find out which channels have LIN: Kvaser Device Guide shows it.
#![allow(unsafe_code)]
// `long` has 32 or 64 bits, so conversions of it do nothing on some systems.
#![allow(clippy::useless_conversion)]

use std::ffi::{c_int, c_uint, c_ulong};
use std::sync::Mutex;
use std::time::Duration;

use super::{
    Checksum, Driver, LinBus, LinChannel, LinError, LinErrorKind, LinEvent, LinFrame, LinId,
    LinInfo, LinMessage, LinMode, Settings, padded, response,
};
use crate::clock::DeviceClock;
use crate::detect;
use crate::vendor::{Reading, lock, nothing_yet};
use crate::{Error, ErrorKind, Result, Timestamp};

const CHANNEL_MASTER: c_int = 1;
const CHANNEL_SLAVE: c_int = 2;

const SETUP_ENHANCED_CHECKSUM: c_uint = 1;
const SETUP_VARIABLE_DLC: c_uint = 2;

const FLAG_TX: c_uint = 1;
const FLAG_WAKEUP: c_uint = 4;
const FLAG_NODATA: c_uint = 8;
const ERRORS: &[(c_uint, LinErrorKind)] = &[
    (16, LinErrorKind::Checksum),
    (32, LinErrorKind::Parity),
    (64, LinErrorKind::Sync),
    (128, LinErrorKind::Bit),
];

const ERR_NOMSG: c_int = -1;
const ERR_TIMEOUT: c_int = -11;
const ERR_INVALID_HANDLE: c_int = -14;
const ERR_DEVICE_REMOVED: c_int = -20;

/// `LinMessageInfo`.
#[repr(C)]
#[derive(Default)]
struct MessageInfo {
    /// In milliseconds.
    timestamp: c_ulong,
    synch_break_length: c_ulong,
    frame_length: c_ulong,
    bitrate: c_ulong,
    checksum: u8,
    id_par: u8,
    z: u16,
    synch_edge_time: [c_ulong; 4],
    byte_time: [c_ulong; 8],
}

crate::vendor_library! {
    struct Api("Kvaser's LINlib") {
        env: "RUST_CAN_KVASER_LIN_LIBRARY",
        names: ["linlib.dll", "liblinlib.so", "liblinlib.so.1"],
        locations: [],
        abi: "system",
        required {
            fn linInitializeLibrary();
            fn linOpenChannel(channel: c_int, flags: c_int) -> c_int;
            fn linClose(handle: c_int) -> c_int;
            fn linSetBitrate(handle: c_int, bitrate: c_uint) -> c_int;
            fn linBusOn(handle: c_int) -> c_int;
            fn linBusOff(handle: c_int) -> c_int;
            fn linWriteMessage(handle: c_int, id: c_uint, data: *const u8, len: c_uint) -> c_int;
            fn linRequestMessage(handle: c_int, id: c_uint) -> c_int;
            fn linUpdateMessage(handle: c_int, id: c_uint, data: *const u8, len: c_uint) -> c_int;
            fn linReadMessageWait(
                handle: c_int, id: *mut c_uint, data: *mut u8, len: *mut c_uint,
                flags: *mut c_uint, info: *mut MessageInfo, timeout: c_ulong,
            ) -> c_int;
        }
        optional {
            fn linSetupLIN(handle: c_int, flags: c_uint, bitrate: c_uint) -> c_int;
        }
    }
}

fn error(kind: ErrorKind, doing: &str, status: c_int) -> Error {
    // The library has no texts for them.
    let text = match status {
        -3 => "the channel is not on the bus",
        -4 => "the channel is on the bus already",
        -5 => "only a master can",
        -6 => "only a slave can",
        -7 => "a parameter is wrong",
        -8 => "the hardware was not found; is the LIN side powered?",
        -9 => "out of memory",
        -10 => "there is no such channel",
        -12 => "the library is not initialized",
        ERR_INVALID_HANDLE => "the handle is invalid",
        -16 => "the adapter reported an error",
        ERR_DEVICE_REMOVED => "the adapter was removed",
        -23 => "access denied",
        -26 => "not implemented",
        _ => "",
    };
    let message = if text.is_empty() {
        format!("{doing}: error {status}")
    } else {
        format!("{doing}: {text}")
    };
    Error::new(kind, message).with_code(status.into())
}

/// An open handle, which is closed when this is dropped.
struct Handle {
    api: &'static Api,
    raw: c_int,
}

impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: the handle is open, and not used again.
        unsafe {
            (self.api.linBusOff)(self.raw);
            (self.api.linClose)(self.raw);
        }
    }
}

struct KvaserLin {
    /// Kvaser's handles are for one thread at a time.
    handle: Mutex<Handle>,
    info: LinInfo,
    clock: Mutex<DeviceClock>,
}

pub(super) fn open(settings: &Settings) -> Result<Box<dyn LinBus>> {
    let number: c_int = super::channel_number(&settings.info, 0)?;
    let api = Api::load(settings.library.as_deref())?;
    let opened = |doing, status| {
        if status < 0 {
            return Err(error(ErrorKind::Initialization, doing, status));
        }
        Ok(status)
    };
    let mode = match settings.info.mode {
        LinMode::Master => CHANNEL_MASTER,
        LinMode::Slave => CHANNEL_SLAVE,
    };
    // SAFETY: takes nothing, and may be called often.
    unsafe { (api.linInitializeLibrary)() };
    // SAFETY: plain numbers.
    let raw = opened("can't open the channel", unsafe {
        (api.linOpenChannel)(number, mode)
    })?;
    let handle = Handle { api, raw };
    // SAFETY: the handle is open.
    let status = unsafe { (api.linSetBitrate)(raw, settings.info.baudrate) };
    opened("can't set the baud rate", status)?;
    // SAFETY: as above.
    opened("can't go on the bus", unsafe { (api.linBusOn)(raw) })?;
    let mut flags = SETUP_VARIABLE_DLC;
    if settings.info.checksum == Checksum::Enhanced {
        flags |= SETUP_ENHANCED_CHECKSUM;
    }
    // SAFETY: as above.
    let set = api.linSetupLIN.map(|setup| unsafe { setup(raw, flags, 0) });
    if set.is_none_or(|status| status < 0) {
        log::warn!(
            "kvaser_lin: the adapter's firmware can't be told the checksum and lengths, so it \
             uses what is stored in it"
        );
    }
    let driver = KvaserLin {
        handle: Mutex::new(handle),
        info: settings.info.clone(),
        clock: Mutex::new(DeviceClock::new(1_000_000, 1 << 32)),
    };
    Ok(Box::new(LinChannel::new(settings, driver)))
}

/// The error of a call that failed on an open channel.
fn checked(doing: &str, status: c_int) -> Result<()> {
    let kind = match status {
        0.. => return Ok(()),
        ERR_INVALID_HANDLE | ERR_DEVICE_REMOVED => ErrorKind::Closed,
        _ => ErrorKind::Operation,
    };
    Err(error(kind, doing, status))
}

impl Driver for KvaserLin {
    const CHECKSUM_PER_FRAME: bool = false;

    fn publish(&self, frame: &LinFrame) -> Result<()> {
        let (data, len) = padded(frame);
        let handle = lock(&self.handle);
        // SAFETY: the handle is open, and there are more data than `len`.
        checked("can't send", unsafe {
            (handle.api.linWriteMessage)(
                handle.raw,
                frame.id().as_raw().into(),
                data.as_ptr(),
                len.into(),
            )
        })
    }

    fn send_header(&self, id: LinId, _len: Option<u8>) -> Result<()> {
        let handle = lock(&self.handle);
        // SAFETY: the handle is open.
        checked("can't send", unsafe {
            (handle.api.linRequestMessage)(handle.raw, id.as_raw().into())
        })
    }

    fn set_response(&self, frame: &LinFrame) -> Result<()> {
        let (data, len) = padded(frame);
        let handle = lock(&self.handle);
        // SAFETY: as in `publish`.
        checked("can't set a response", unsafe {
            (handle.api.linUpdateMessage)(
                handle.raw,
                frame.id().as_raw().into(),
                data.as_ptr(),
                len.into(),
            )
        })
    }

    fn read(&self, wait: Duration) -> Result<Reading<LinMessage>> {
        let (mut id, mut len, mut flags) = (0, 0, 0);
        let mut data = [0u8; 8];
        let mut info = MessageInfo::default();
        let status = {
            let handle = lock(&self.handle);
            // SAFETY: the handle is open, and there is room for everything: LIN has no
            // more than 8 bytes of data.
            unsafe {
                (handle.api.linReadMessageWait)(
                    handle.raw,
                    &raw mut id,
                    data.as_mut_ptr(),
                    &raw mut len,
                    &raw mut flags,
                    &raw mut info,
                    0,
                )
            }
        };
        if matches!(status, ERR_NOMSG | ERR_TIMEOUT) {
            return Ok(nothing_yet(wait));
        }
        checked("can't receive", status)?;
        let id = LinId::from_low_bits(id.to_le_bytes()[0]);
        let data = &data[..(len as usize).min(8)];
        let event = event(id, data, flags, self.info.checksum);
        // The low half is enough, and all there is on Windows.
        let ticks = u64::from(info.timestamp) & 0xFFFF_FFFF;
        let time = lock(&self.clock).time(ticks, Timestamp::now());
        let own = flags & FLAG_TX != 0;
        Ok(Reading::Message(super::message(
            &self.info, event, time, own,
        )))
    }
}

fn event(id: LinId, data: &[u8], flags: c_uint, checksum: Checksum) -> LinEvent {
    if flags & FLAG_WAKEUP != 0 {
        return LinEvent::WakeUp;
    }
    if let Some((_, kind)) = ERRORS.iter().find(|(flag, _)| flags & flag != 0) {
        return LinError::new(*kind).with_id(id).with_data(data).into();
    }
    if flags & FLAG_NODATA != 0 {
        return LinEvent::NoResponse(id);
    }
    response(id, data, checksum)
}

/// The library.
#[allow(clippy::unnecessary_wraps)] // as every backend's
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Api::load(None)?.library.path(), ""))
}
