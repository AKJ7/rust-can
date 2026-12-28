//! PEAK-System's LIN adapters, through the PLIN-API.
//!
//! If another program already uses the channel as asked for, it is left as it is.
#![allow(unsafe_code)]

use std::ffi::{CStr, c_char, c_void};
use std::sync::Mutex;
use std::time::Duration;

use super::{
    Checksum, Driver, LinBus, LinChannel, LinError, LinErrorKind, LinEvent, LinFrame, LinId,
    LinInfo, LinMessage, LinMode, Settings, padded, response,
};
use crate::clock::DeviceClock;
use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{Reading, lock, nothing_yet};
use crate::{BusConfig, Error, ErrorKind, Result, Timestamp};

const OK: u32 = 0;
const ERR_RCV_QUEUE_EMPTY: u32 = 3;
const ERR_ILLEGAL_HARDWARE: u32 = 5;

const HWP_NAME: u16 = 1;
const HWP_CHANNEL_NUMBER: u16 = 3;
const HWP_BAUDRATE: u16 = 6;

const MODE_SLAVE: u8 = 1;
const MODE_MASTER: u8 = 2;

const MST_STANDARD: u8 = 0;
const MST_BUS_SLEEP: u8 = 1;
const MST_BUS_WAKE_UP: u8 = 2;
/// Messages were lost, in the adapter, on the way or in the client's queue.
const MST_OVERRUN: std::ops::RangeInclusive<u8> = 5..=7;

const DIR_PUBLISHER: u8 = 1;
const DIR_SUBSCRIBER: u8 = 2;
const DIR_SUBSCRIBER_AUTO_LENGTH: u8 = 3;

const CST_CLASSIC: u8 = 1;
const CST_ENHANCED: u8 = 2;
const CST_AUTO: u8 = 3;

const FRAME_FLAG_RESPONSE_ENABLE: u16 = 1;

const MSG_ERR_SLAVE_NOT_RESPONDING: i32 = 0x08;
const MSG_ERR_OTHER_RESPONSE: i32 = 0x200;
/// The other flags, by how much they say.
const ERRORS: &[(i32, LinErrorKind)] = &[
    (0x40 | 0x80, LinErrorKind::Short),
    (0x01, LinErrorKind::Sync),
    (0x02 | 0x04, LinErrorKind::Parity),
    (0x20, LinErrorKind::Checksum),
    (0x10, LinErrorKind::Incomplete),
];

const LANGUAGE_ENGLISH: u8 = 9;

/// `TLINMsg`.
#[repr(C)]
struct Msg {
    id: u8,
    len: u8,
    direction: u8,
    checksum_type: u8,
    data: [u8; 8],
    checksum: u8,
}

/// `TLINRcvMsg`.
#[repr(C)]
#[derive(Debug, Clone, Default)]
struct RcvMsg {
    kind: u8,
    id: u8,
    len: u8,
    direction: u8,
    checksum_type: u8,
    data: [u8; 8],
    checksum: u8,
    errors: i32,
    /// In microseconds.
    time: u64,
    hardware: u16,
}

/// `TLINFrameEntry`.
#[repr(C)]
struct FrameEntry {
    id: u8,
    len: u8,
    direction: u8,
    checksum_type: u8,
    flags: u16,
    data: [u8; 8],
}

/// `TLINHardwareStatus`.
#[repr(C)]
#[derive(Default)]
struct HardwareStatus {
    mode: u8,
    status: u8,
    free_on_send_queue: u8,
    free_on_schedule_pool: u16,
    receive_buffer_overrun: u16,
}

crate::vendor_library! {
    struct Api("PEAK's PLIN-API") {
        env: "RUST_CAN_PLIN_LIBRARY",
        names: ["PLinApi.dll"],
        locations: [],
        abi: "system",
        required {
            fn LIN_RegisterClient(name: *const c_char, window: u32, client: *mut u8) -> u32;
            fn LIN_RemoveClient(client: u8) -> u32;
            fn LIN_ConnectClient(client: u8, hardware: u16) -> u32;
            fn LIN_DisconnectClient(client: u8, hardware: u16) -> u32;
            fn LIN_SetClientFilter(client: u8, hardware: u16, mask: u64) -> u32;
            fn LIN_Read(client: u8, msg: *mut RcvMsg) -> u32;
            fn LIN_Write(client: u8, hardware: u16, msg: *mut Msg) -> u32;
            fn LIN_InitializeHardware(client: u8, hardware: u16, mode: u8, baudrate: u16) -> u32;
            fn LIN_GetAvailableHardware(buffer: *mut u16, size: u16, count: *mut i32) -> u32;
            fn LIN_GetHardwareParam(
                hardware: u16, param: u16, buffer: *mut c_void, size: u16,
            ) -> u32;
            fn LIN_GetStatus(hardware: u16, status: *mut HardwareStatus) -> u32;
            fn LIN_SetFrameEntry(client: u8, hardware: u16, entry: *mut FrameEntry) -> u32;
            fn LIN_GetErrorText(error: u32, language: u8, text: *mut c_char, size: u16) -> u32;
        }
    }
}

impl Api {
    fn error(&self, kind: ErrorKind, doing: &str, code: u32) -> Error {
        let mut buffer = [0u8; 256];
        // SAFETY: the buffer has the size that is given.
        let status = unsafe {
            (self.LIN_GetErrorText)(code, LANGUAGE_ENGLISH, buffer.as_mut_ptr().cast(), 256)
        };
        let text = CStr::from_bytes_until_nul(&buffer).unwrap_or_default();
        let message = if status == OK && !text.is_empty() {
            format!("{doing}: {}", text.to_string_lossy().trim())
        } else {
            format!("{doing}: error {code}")
        };
        Error::new(kind, message).with_code(code.into())
    }

    fn number(&self, hardware: u16, param: u16) -> Option<i32> {
        let mut value = 0i32;
        // SAFETY: there is room for a number, whose size is given.
        let status =
            unsafe { (self.LIN_GetHardwareParam)(hardware, param, (&raw mut value).cast(), 4) };
        (status == OK).then_some(value)
    }

    fn name(&self, hardware: u16) -> Option<String> {
        let mut buffer = [0u8; 48];
        // SAFETY: the buffer has the size that is given.
        let status = unsafe {
            (self.LIN_GetHardwareParam)(hardware, HWP_NAME, buffer.as_mut_ptr().cast(), 48)
        };
        let name = CStr::from_bytes_until_nul(&buffer).ok()?.to_string_lossy();
        let name = name.trim();
        if status != OK || name.is_empty() {
            return None;
        }
        // From 0.
        let number = self.number(hardware, HWP_CHANNEL_NUMBER).unwrap_or(0) + 1;
        Some(format!("{name}, channel {number}"))
    }
}

/// A client that is registered, and connected to a channel. Dropping it undoes both.
struct Plin {
    api: &'static Api,
    client: u8,
    hardware: u16,
    info: LinInfo,
    clock: Mutex<DeviceClock>,
}

impl Drop for Plin {
    fn drop(&mut self) {
        // SAFETY: plain numbers; the client is not used again.
        unsafe {
            (self.api.LIN_DisconnectClient)(self.client, self.hardware);
            (self.api.LIN_RemoveClient)(self.client);
        }
    }
}

pub(super) fn open(settings: &Settings) -> Result<Box<dyn LinBus>> {
    let hardware = super::channel_number(&settings.info, 1)?;
    let api = Api::load(settings.library.as_deref())?;
    let failed = |doing, code| Err(api.error(ErrorKind::Initialization, doing, code));
    let mut client = 0;
    // SAFETY: the name is a C string, there is no window, and there is room for the client.
    let status = unsafe { (api.LIN_RegisterClient)(c"rust-can".as_ptr(), 0, &raw mut client) };
    if status != OK {
        return failed("can't register with the driver", status);
    }
    // From here on, dropping it cleans up.
    let plin = Plin {
        api,
        client,
        hardware,
        info: settings.info.clone(),
        clock: Mutex::new(DeviceClock::new(1000, u64::MAX)),
    };
    // SAFETY: plain numbers.
    let status = unsafe { (api.LIN_ConnectClient)(client, hardware) };
    if status != OK {
        return failed("can't connect to the channel", status);
    }
    plin.initialize()?;
    // SAFETY: plain numbers.
    let status = unsafe { (api.LIN_SetClientFilter)(client, hardware, u64::MAX) };
    if status != OK {
        return failed("can't receive every identifier", status);
    }
    let device = api.name(hardware);
    let channel = LinChannel::new(settings, plin);
    Ok(Box::new(match device {
        Some(device) => channel.with_device(device),
        None => channel,
    }))
}

impl Plin {
    fn check(&self, doing: &str, code: u32) -> Result<()> {
        let kind = match code {
            OK => return Ok(()),
            // An unplugged adapter.
            ERR_ILLEGAL_HARDWARE => ErrorKind::Closed,
            _ => ErrorKind::Operation,
        };
        Err(self.api.error(kind, doing, code))
    }

    fn initialize(&self) -> Result<()> {
        let mode = match self.info.mode {
            LinMode::Master => MODE_MASTER,
            LinMode::Slave => MODE_SLAVE,
        };
        let mut status = HardwareStatus::default();
        // SAFETY: there is room for the status.
        let known = unsafe { (self.api.LIN_GetStatus)(self.hardware, &raw mut status) } == OK;
        let baudrate = self.api.number(self.hardware, HWP_BAUDRATE);
        if known
            && status.mode == mode
            && baudrate.is_some_and(|b| i64::from(b) == i64::from(self.info.baudrate))
        {
            log::info!("plin: another program set the channel up, as asked for");
            return Ok(());
        }
        // At most 20000, which was checked.
        let baudrate = u16::try_from(self.info.baudrate).unwrap_or(u16::MAX);
        // SAFETY: plain numbers.
        let code = unsafe {
            (self.api.LIN_InitializeHardware)(self.client, self.hardware, mode, baudrate)
        };
        if code != OK {
            let doing = "can't set the channel up";
            return Err(self.api.error(ErrorKind::Initialization, doing, code));
        }
        if self.info.mode == LinMode::Slave {
            // Receive every frame, and answer none yet.
            for id in 0..=LinId::MAX.as_raw() {
                self.set_entry(FrameEntry {
                    id,
                    len: 8,
                    direction: DIR_SUBSCRIBER_AUTO_LENGTH,
                    checksum_type: CST_AUTO,
                    flags: 0,
                    data: [0; 8],
                })?;
            }
        }
        Ok(())
    }

    fn set_entry(&self, mut entry: FrameEntry) -> Result<()> {
        // SAFETY: the entry is only read.
        let code =
            unsafe { (self.api.LIN_SetFrameEntry)(self.client, self.hardware, &raw mut entry) };
        self.check("can't set a response", code)
    }

    fn write(
        &self,
        id: LinId,
        direction: u8,
        len: u8,
        checksum: Checksum,
        data: [u8; 8],
    ) -> Result<()> {
        let mut msg = Msg {
            id: id.protected(),
            len,
            direction,
            checksum_type: checksum_type(checksum),
            data,
            // The adapter computes it.
            checksum: 0,
        };
        // SAFETY: the message is only read.
        let code = unsafe { (self.api.LIN_Write)(self.client, self.hardware, &raw mut msg) };
        self.check("can't send", code)
    }
}

fn checksum_type(checksum: Checksum) -> u8 {
    match checksum {
        Checksum::Classic => CST_CLASSIC,
        Checksum::Enhanced => CST_ENHANCED,
    }
}

impl Driver for Plin {
    const CHECKSUM_PER_FRAME: bool = true;

    fn publish(&self, frame: &LinFrame) -> Result<()> {
        let (data, len) = padded(frame);
        self.write(frame.id(), DIR_PUBLISHER, len, frame.checksum_type(), data)
    }

    fn send_header(&self, id: LinId, len: Option<u8>) -> Result<()> {
        let direction = match len {
            Some(_) => DIR_SUBSCRIBER,
            None => DIR_SUBSCRIBER_AUTO_LENGTH,
        };
        let checksum = self.info.checksum.for_id(id);
        // There must be a length even where it doesn't count.
        self.write(id, direction, len.unwrap_or(8), checksum, [0; 8])
    }

    fn set_response(&self, frame: &LinFrame) -> Result<()> {
        let (data, len) = padded(frame);
        self.set_entry(FrameEntry {
            id: frame.id().as_raw(),
            len,
            direction: DIR_PUBLISHER,
            checksum_type: checksum_type(frame.checksum_type()),
            flags: FRAME_FLAG_RESPONSE_ENABLE,
            data,
        })
    }

    fn read(&self, wait: Duration) -> Result<Reading<LinMessage>> {
        let mut msg = RcvMsg::default();
        // SAFETY: there is room for a message.
        let code = unsafe { (self.api.LIN_Read)(self.client, &raw mut msg) };
        if code == ERR_RCV_QUEUE_EMPTY {
            return Ok(nothing_yet(wait));
        }
        self.check("can't receive", code)?;
        let event = match msg.kind {
            MST_STANDARD => standard(&msg, self.info.checksum),
            MST_BUS_SLEEP => LinEvent::Sleep,
            MST_BUS_WAKE_UP => LinEvent::WakeUp,
            kind if MST_OVERRUN.contains(&kind) => return Err(crate::vendor::messages_lost()),
            _ => return Ok(Reading::Skip),
        };
        let own = msg.direction == DIR_PUBLISHER && msg.errors & MSG_ERR_OTHER_RESPONSE == 0;
        let time = lock(&self.clock).time(msg.time, Timestamp::now());
        let own = own && msg.kind == MST_STANDARD;
        Ok(Reading::Message(super::message(
            &self.info, event, time, own,
        )))
    }
}

fn standard(msg: &RcvMsg, default: Checksum) -> LinEvent {
    let id = LinId::from_low_bits(msg.id);
    let data = &msg.data[..usize::from(msg.len).min(8)];
    if msg.errors & MSG_ERR_SLAVE_NOT_RESPONDING != 0 {
        return LinEvent::NoResponse(id);
    }
    if let Some((_, kind)) = ERRORS.iter().find(|(flag, _)| msg.errors & flag != 0) {
        return LinError::new(*kind).with_id(id).with_data(data).into();
    }
    let checksum = match msg.checksum_type {
        CST_CLASSIC => Checksum::Classic,
        CST_ENHANCED => Checksum::Enhanced,
        _ => default,
    };
    response(id, data, checksum)
}

/// The channels that the driver has given a handle.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let api = Api::load(None)?;
    let mut handles = [0u16; 16];
    let mut count = 0;
    // SAFETY: there is room for as many bytes as given, and for the count.
    let status =
        unsafe { (api.LIN_GetAvailableHardware)(handles.as_mut_ptr(), 32, &raw mut count) };
    if status != OK {
        return Err(api.error(ErrorKind::Operation, "can't list the channels", status));
    }
    let count = usize::try_from(count).unwrap_or(0).min(handles.len());
    let detected = handles[..count].iter().map(|&handle| {
        let name = api
            .name(handle)
            .unwrap_or_else(|| "PEAK LIN adapter".into());
        Detected::new(BusConfig::new("plin", handle.to_string()), name)
    });
    Ok(detected.collect())
}

/// The library.
#[allow(clippy::unnecessary_wraps)] // as every backend's
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Api::load(None)?.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;

    /// As in `CANExplorer`'s ctypes declarations of `PLinApi.h`.
    #[test]
    fn layouts() {
        assert_eq!(size_of::<Msg>(), 13);
        assert_eq!(size_of::<RcvMsg>(), 40);
        assert_eq!(offset_of!(RcvMsg, errors), 16);
        assert_eq!(offset_of!(RcvMsg, time), 24);
        assert_eq!(size_of::<FrameEntry>(), 14);
        assert_eq!(offset_of!(FrameEntry, data), 6);
        assert_eq!(size_of::<HardwareStatus>(), 8);
    }
}
