//! Toomoss's USB2XXX adapters with CAN or CAN FD, through the USB2XXX library.
//!
//! The library is there for Windows, Linux and macOS, and needs the libusb that comes with it.
//!
//! The interface name is `toomoss`. The channel is `DEVICE[:CHANNEL]`: which of the connected
//! adapters, and which of its channels, both counted from 0, so `0:1` is CAN2 of the first
//! one. The default is `0`. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `listen_only` | false | acknowledge nothing, only for classic CAN; `state` = `passive` is the same |
//! | `termination` | true | the adapter's own resistor of 120 Ω |
//! | `library` | | the path of the library; else `RUST_CAN_TOOMOSS_LIBRARY` |
//!
//! - **Bitrates** default to 500 kbit/s, and to 2 Mbit/s for data. For CAN FD, an exact timing
//!   for a clock of 40 MHz can be set.
//! - **Several buses** can use the channels of one adapter, which is only opened once.
//! - **Errors** on the bus aren't reported, and nor is the state of the controller.
//!
//! Ported from `CANExplorer`, which was written from Toomoss's examples and headers. Neither
//! was tried on a device. In `CANExplorer`, the first bus to close ends those on the adapter's
//! other channels.
#![allow(unsafe_code)]

use std::collections::{BTreeMap, VecDeque};
use std::ffi::{c_int, c_uint};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::clock::DeviceClock;
use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{
    Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, flags, lock, nothing_yet,
};
use crate::{
    BitTimingFd, Bus, BusConfig, Capabilities, Direction, Error, ErrorKind, Message, Options,
    Result, Segments, Timestamp, Timing,
};

const DEFAULT_DATA_BITRATE: u32 = 2_000_000;
const CLOCK: u32 = 40_000_000;
/// As in Toomoss's examples.
const SAMPLE_POINT: f64 = 75.0;
/// More than anyone connects.
const MAX_DEVICES: usize = 20;
/// How many frames are read at once.
const BATCH: usize = 64;

const OK: c_int = 0;
const FD_EXTENDED: u32 = 0x8000_0000;
const FD_REMOTE: u32 = 0x4000_0000;
const FD_BRS: u8 = 0x01;
const FD_ESI: u8 = 0x02;
const FD_FDF: u8 = 0x04;
/// The frame is one that this channel sent, in both kinds of message.
const SENT: u8 = 0x80;
const CLASSIC_REMOTE: u8 = 0x01;
const MODE_SILENT: u8 = 2;
const MODE_TERMINATION: u8 = 0x80;

/// `CANFD_MSG`.
#[repr(C)]
#[derive(Clone, Copy)]
struct FdMessage {
    id: u32,
    /// In bytes, whatever its name says.
    dlc: u8,
    flags: u8,
    reserved: u8,
    time_high: u8,
    /// In units of 10 µs.
    time: u32,
    data: [u8; 64],
}

/// `CANFD_INIT_CONFIG`, whose `Mode` is a byte: one of Toomoss's Python files has 32 bits
/// there, but not the header.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct FdInit {
    mode: u8,
    iso_crc: u8,
    retry: u8,
    termination: u8,
    /// Prescaler, segments 1 and 2, and synchronization jump width.
    nominal: [u8; 4],
    data: [u8; 4],
    reserved: [u8; 8],
}

/// `CAN_MSG`.
#[repr(C)]
#[derive(Clone, Copy)]
struct ClassicMessage {
    id: u32,
    /// In units of 100 µs.
    time: u32,
    remote: u8,
    extended: u8,
    len: u8,
    data: [u8; 8],
    time_high: u8,
}

/// `CAN_INIT_CONFIG`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct ClassicInit {
    prescaler: u32,
    sjw: u8,
    segment1: u8,
    segment2: u8,
    mode: u8,
    automatic_recovery: u8,
    no_retry: u8,
    keep_oldest: u8,
    send_in_order: u8,
}

crate::vendor_library! {
    struct Api("Toomoss's USB2XXX") {
        env: "RUST_CAN_TOOMOSS_LIBRARY",
        names: ["USB2XXX.dll", "libUSB2XXX.so", "libUSB2XXX.dylib"],
        locations: [],
        abi: "system",
        required {
            fn USB_ScanDevice(handles: *mut c_int) -> c_int;
            fn USB_OpenDevice(handle: c_int) -> u8;
            fn USB_CloseDevice(handle: c_int) -> u8;
            fn CANFD_Init(handle: c_int, channel: u8, config: *const FdInit) -> c_int;
            fn CANFD_StartGetMsg(handle: c_int, channel: u8) -> c_int;
            fn CANFD_StopGetMsg(handle: c_int, channel: u8) -> c_int;
            fn CANFD_SendMsg(handle: c_int, channel: u8, messages: *const FdMessage, count: c_uint)
                -> c_int;
            fn CANFD_GetMsg(handle: c_int, channel: u8, messages: *mut FdMessage, count: c_int)
                -> c_int;
            fn CAN_GetCANSpeedArg(handle: c_int, config: *mut ClassicInit, bitrate: c_uint)
                -> c_int;
            fn CAN_Init(handle: c_int, channel: u8, config: *const ClassicInit) -> c_int;
            fn CAN_StartGetMsg(handle: c_int, channel: u8) -> c_int;
            fn CAN_StopGetMsg(handle: c_int, channel: u8) -> c_int;
            fn CAN_SendMsg(
                handle: c_int, channel: u8, messages: *const ClassicMessage, count: c_uint,
            ) -> c_int;
            fn CAN_GetMsgWithSize(
                handle: c_int, channel: u8, messages: *mut ClassicMessage, count: c_int,
            ) -> c_int;
        }
        optional {
            // Not in every version.
            fn CANFD_GetCANSpeedArg(
                handle: c_int, config: *mut FdInit, bitrate: c_uint, data_bitrate: c_uint,
            ) -> c_int;
        }
    }
}

fn failed(kind: ErrorKind, doing: &str, code: c_int) -> Error {
    let why = match code {
        -1 => "the adapter doesn't support it".to_owned(),
        -2 => "writing to USB failed".to_owned(),
        -3 => "reading from USB failed".to_owned(),
        -4 => "the command failed".to_owned(),
        code => format!("error {code}"),
    };
    Error::new(kind, format!("{doing}: {why}")).with_code(code.into())
}

fn checked(doing: &str, code: c_int) -> Result<()> {
    if code == OK {
        Ok(())
    } else {
        Err(failed(ErrorKind::Initialization, doing, code))
    }
}

/// `DEVICE[:CHANNEL]`.
fn parse_channel(text: &str) -> Result<(usize, u8)> {
    let (device, channel) = text.split_once(':').unwrap_or((text, ""));
    let or_first = |text: &str| match text.trim() {
        "" => "0".to_owned(),
        number => number.to_owned(),
    };
    match (or_first(device).parse(), or_first(channel).parse()) {
        (Ok(device), Ok(channel)) => Ok((device, channel)),
        _ => Err(Error::new(
            ErrorKind::InvalidInput,
            format!("`{text}` is not a Toomoss channel; use DEVICE or DEVICE:CHANNEL"),
        )),
    }
}

/// The handles of the connected adapters.
fn scan(api: &Api) -> Result<Vec<c_int>> {
    let mut handles = [0; MAX_DEVICES];
    // SAFETY: there is room for as many as Toomoss's examples have.
    let count = unsafe { (api.USB_ScanDevice)(handles.as_mut_ptr()) };
    match usize::try_from(count) {
        Ok(count) => Ok(handles[..count.min(MAX_DEVICES)].to_vec()),
        Err(_) => Err(failed(
            ErrorKind::Operation,
            "can't look for adapters",
            count,
        )),
    }
}

type Key = (PathBuf, c_int);

/// The open adapters, by library and handle. The buses on their channels share them, and the
/// last to close closes the adapter.
static OPEN: Mutex<BTreeMap<Key, Shared>> = Mutex::new(BTreeMap::new());

struct Shared {
    users: usize,
    /// Held for each call with the handle.
    calls: Arc<Mutex<()>>,
}

/// A use of an open adapter.
struct Device {
    api: &'static Api,
    key: Key,
    handle: c_int,
    calls: Arc<Mutex<()>>,
}

impl Device {
    fn open(api: &'static Api, number: usize) -> Result<Self> {
        let mut open = lock(&OPEN);
        let handles = scan(api)?;
        let missing = |why: String| Error::new(ErrorKind::Initialization, why);
        let handle = *handles.get(number).ok_or_else(|| {
            missing(format!(
                "there is no Toomoss adapter {number}, as {} are connected",
                handles.len()
            ))
        })?;
        let key = (api.library.path().to_owned(), handle);
        if let Some(shared) = open.get_mut(&key) {
            shared.users += 1;
            let calls = Arc::clone(&shared.calls);
            return Ok(Self {
                api,
                key,
                handle,
                calls,
            });
        }
        // SAFETY: a plain number.
        if unsafe { (api.USB_OpenDevice)(handle) } == 0 {
            return Err(missing(format!("can't open the Toomoss adapter {number}")));
        }
        let calls = Arc::<Mutex<()>>::default();
        let shared = Shared {
            users: 1,
            calls: Arc::clone(&calls),
        };
        open.insert(key.clone(), shared);
        Ok(Self {
            api,
            key,
            handle,
            calls,
        })
    }
}

impl Drop for Device {
    fn drop(&mut self) {
        // Held to the end, so that nobody opens it in between.
        let mut open = lock(&OPEN);
        let Some(shared) = open.get_mut(&self.key) else {
            return;
        };
        shared.users -= 1;
        if shared.users == 0 {
            open.remove(&self.key);
            // SAFETY: the handle is not used again.
            unsafe { (self.api.USB_CloseDevice)(self.handle) };
        }
    }
}

struct Toomoss {
    device: Device,
    channel: u8,
    fd: bool,
    own_messages: bool,
    clock: Mutex<DeviceClock>,
    /// Read, but not returned yet.
    read: Mutex<VecDeque<Message>>,
}

/// Prescaler, segments and jump width as bytes, if they fit.
fn registers(t: Segments) -> Result<[u8; 4]> {
    let byte = |value: u32| u8::try_from(value).ok();
    let all = [byte(t.brp), byte(t.tseg1), byte(t.tseg2), byte(t.sjw)];
    match all {
        [Some(brp), Some(tseg1), Some(tseg2), Some(sjw)] => Ok([brp, tseg1, tseg2, sjw]),
        _ => Err(Error::new(
            ErrorKind::InvalidInput,
            format!("the adapter can't do the timing {t:?}"),
        )),
    }
}

/// The timing for CAN FD that Toomoss's formula gives, or the one that was asked for.
fn fd_registers(basics: &Basics, data_bitrate: u32) -> Result<([u8; 4], [u8; 4])> {
    let given = match &basics.timing {
        Some(Timing::Fd(t)) => Some(t),
        _ => None,
    };
    let timing = match given {
        Some(t) if t.f_clock() == CLOCK => Ok(*t),
        Some(t) => t.recreate_with_f_clock(CLOCK),
        None => BitTimingFd::from_sample_point(
            CLOCK,
            basics.bitrate,
            SAMPLE_POINT,
            data_bitrate,
            SAMPLE_POINT,
        ),
    }
    .map_err(|e| {
        let what = "the adapter can't do these bitrates with its clock of 40 MHz";
        Error::new(ErrorKind::InvalidInput, format!("{what}: {e}")).with_source(e)
    })?;
    Ok((registers(timing.nominal())?, registers(timing.data())?))
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let mut basics = Basics::new(config, &mut options)?;
    let termination = options.bool("termination")?.unwrap_or(true);
    options.finish();
    let what = if basics.fd {
        "Toomoss's CAN FD"
    } else {
        "Toomoss's classic CAN"
    };
    basics.refuse(what, false, !basics.fd, basics.fd)?;
    let data_bitrate = *basics.data_bitrate.get_or_insert(DEFAULT_DATA_BITRATE);
    let (number, channel) = parse_channel(&config.channel)?;
    let timing = basics
        .fd
        .then(|| fd_registers(&basics, data_bitrate))
        .transpose();

    let api = Api::load(basics.library.as_deref())?;
    let device = Device::open(api, number)?;
    let handle = device.handle;
    {
        let _calls = lock(&device.calls);
        if basics.fd {
            let mut init = FdInit::default();
            // The library knows better, if it can calculate.
            let known = basics.timing.is_none()
                && api.CANFD_GetCANSpeedArg.is_some_and(|speed| {
                    // SAFETY: there is room for the configuration.
                    let code =
                        unsafe { speed(handle, &raw mut init, basics.bitrate, data_bitrate) };
                    code == OK
                });
            if !known {
                (init.nominal, init.data) = timing?.unwrap_or_default();
            }
            (init.mode, init.iso_crc, init.retry) = (0, 1, 1);
            init.termination = termination.into();
            // SAFETY: the adapter is open, and the configuration is only read.
            let code = unsafe { (api.CANFD_Init)(handle, channel, &raw const init) };
            checked("can't set up the channel", code)?;
            // SAFETY: plain numbers.
            let code = unsafe { (api.CANFD_StartGetMsg)(handle, channel) };
            checked("can't start to receive", code)?;
        } else {
            let mut init = ClassicInit::default();
            // SAFETY: there is room for the configuration.
            let code = unsafe { (api.CAN_GetCANSpeedArg)(handle, &raw mut init, basics.bitrate) };
            checked(
                &format!("the adapter can't do {} bit/s", basics.bitrate),
                code,
            )?;
            init.mode = flags(&[
                (basics.listen_only, MODE_SILENT),
                (termination, MODE_TERMINATION),
            ]);
            // SAFETY: the adapter is open, and the configuration is only read.
            let code = unsafe { (api.CAN_Init)(handle, channel, &raw const init) };
            checked("can't set up the channel", code)?;
            // SAFETY: plain numbers.
            let code = unsafe { (api.CAN_StartGetMsg)(handle, channel) };
            checked("can't start to receive", code)?;
        }
    }

    let mut capabilities =
        Capabilities::HARDWARE_TIMESTAMPS | Capabilities::OWN_MESSAGES | Capabilities::CONFIGURE;
    capabilities.set(Capabilities::LISTEN_ONLY, !basics.fd);
    let mut info = basics.info("toomoss", config.channel.as_str(), capabilities);
    info.device = Some(format!(
        "Toomoss adapter {number}, CAN{}",
        u32::from(channel) + 1
    ));
    let nanos_per_tick = if basics.fd { 10_000 } else { 100_000 };
    let driver = Toomoss {
        device,
        channel,
        fd: basics.fd,
        own_messages: basics.own_messages,
        clock: Mutex::new(DeviceClock::new(nanos_per_tick, 1 << 40)),
        read: Mutex::default(),
    };
    Ok(Box::new(DriverBus::new(info, basics.listen_only, driver)))
}

impl Toomoss {
    fn message(&self, frame: &RawFrame<'_>, sent: bool, high: u8, low: u32) -> Result<Message> {
        let ticks = u64::from(high) << 32 | u64::from(low);
        let time = lock(&self.clock).time(ticks, Timestamp::now());
        let direction = if sent { Direction::Tx } else { Direction::Rx };
        Ok(Message::new(frame.build()?, time).with_direction(direction))
    }

    fn fd_message(&self, m: &FdMessage) -> Result<Message> {
        let frame = RawFrame {
            id: m.id,
            extended: m.id & FD_EXTENDED != 0,
            remote: m.id & FD_REMOTE != 0,
            fd: m.flags & FD_FDF != 0,
            brs: m.flags & FD_BRS != 0,
            esi: m.flags & FD_ESI != 0,
            len: m.dlc.into(),
            data: &m.data,
        };
        self.message(&frame, m.flags & SENT != 0, m.time_high, m.time)
    }

    fn classic_message(&self, m: &ClassicMessage) -> Result<Message> {
        let frame = RawFrame {
            id: m.id,
            extended: m.extended != 0,
            remote: m.remote & CLASSIC_REMOTE != 0,
            fd: false,
            brs: false,
            esi: false,
            len: m.len.into(),
            data: &m.data,
        };
        self.message(&frame, m.remote & SENT != 0, m.time_high, m.time)
    }

    /// Reads what the library has, as each call can take a trip over USB.
    fn read_batch(&self) -> Result<Vec<Message>> {
        let (api, handle) = (self.device.api, self.device.handle);
        let room = c_int::try_from(BATCH).unwrap_or(1);
        let count = |code: c_int| {
            let error = |_| failed(ErrorKind::Operation, "can't receive", code);
            usize::try_from(code).map_err(error).map(|n| n.min(BATCH))
        };
        if self.fd {
            let empty = FdMessage {
                id: 0,
                dlc: 0,
                flags: 0,
                reserved: 0,
                time_high: 0,
                time: 0,
                data: [0; 64],
            };
            let mut messages = [empty; BATCH];
            let code = {
                let _calls = lock(&self.device.calls);
                // SAFETY: the adapter is open, and there is room for as many as it says.
                unsafe { (api.CANFD_GetMsg)(handle, self.channel, messages.as_mut_ptr(), room) }
            };
            let messages = messages[..count(code)?].iter();
            return messages.map(|m| self.fd_message(m)).collect();
        }
        let empty = ClassicMessage {
            id: 0,
            time: 0,
            remote: 0,
            extended: 0,
            len: 0,
            data: [0; 8],
            time_high: 0,
        };
        let mut messages = [empty; BATCH];
        let code = {
            let _calls = lock(&self.device.calls);
            // SAFETY: as above.
            unsafe { (api.CAN_GetMsgWithSize)(handle, self.channel, messages.as_mut_ptr(), room) }
        };
        let messages = messages[..count(code)?].iter();
        messages.map(|m| self.classic_message(m)).collect()
    }
}

impl Driver for Toomoss {
    const KNOWS_WHY: bool = false;

    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let (api, handle) = (self.device.api, self.device.handle);
        let _calls = lock(&self.device.calls);
        let sent = if self.fd {
            let message = FdMessage {
                id: frame.id | flags(&[(frame.extended, FD_EXTENDED), (frame.remote, FD_REMOTE)]),
                dlc: frame.len,
                flags: flags(&[(frame.fd, FD_FDF), (frame.brs, FD_BRS), (frame.esi, FD_ESI)]),
                reserved: 0,
                time_high: 0,
                time: 0,
                data: frame.data,
            };
            // SAFETY: the adapter is open, and the one frame is only read.
            unsafe { (api.CANFD_SendMsg)(handle, self.channel, &raw const message, 1) }
        } else {
            let message = ClassicMessage {
                id: frame.id,
                time: 0,
                remote: u8::from(frame.remote) * CLASSIC_REMOTE,
                extended: frame.extended.into(),
                len: frame.len,
                data: frame.classic_data(),
                time_high: 0,
            };
            // SAFETY: as above.
            unsafe { (api.CAN_SendMsg)(handle, self.channel, &raw const message, 1) }
        };
        match sent {
            0 => Ok(false),
            n if n > 0 => Ok(true),
            code => Err(failed(ErrorKind::Operation, "can't send", code)),
        }
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut read = lock(&self.read);
        if read.is_empty() {
            read.extend(self.read_batch()?);
        }
        match read.pop_front() {
            Some(msg) if msg.direction == Direction::Tx && !self.own_messages => Ok(Reading::Skip),
            Some(msg) => Ok(Reading::Message(msg)),
            None => Ok(nothing_yet(wait)),
        }
    }
}

impl Drop for Toomoss {
    fn drop(&mut self) {
        let (api, handle) = (self.device.api, self.device.handle);
        let _calls = lock(&self.device.calls);
        // SAFETY: plain numbers. The adapter closes after this.
        unsafe {
            if self.fd {
                (api.CANFD_StopGetMsg)(handle, self.channel);
            } else {
                (api.CAN_StopGetMsg)(handle, self.channel);
            }
        }
    }
}

/// The first two channels of each adapter: the library doesn't say how many there are.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let count = scan(Api::load(None)?)?.len();
    let channels = (0..count).flat_map(|device| [(device, 0), (device, 1)]);
    Ok(channels
        .map(|(device, channel)| {
            let config = BusConfig::new("toomoss", format!("{device}:{channel}"));
            let description = format!("Toomoss adapter {device}, CAN{}", channel + 1);
            Detected::new(config, description).with_hint("the adapter may not have this channel")
        })
        .collect())
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Api::load(None)?.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;

    /// As in Toomoss's `usb2can.h` and `usb2canfd.h`.
    #[test]
    fn layout() {
        assert_eq!(size_of::<FdMessage>(), 76);
        assert_eq!(offset_of!(FdMessage, time_high), 7);
        assert_eq!(offset_of!(FdMessage, time), 8);
        assert_eq!(offset_of!(FdMessage, data), 12);
        assert_eq!(size_of::<FdInit>(), 20);
        assert_eq!(offset_of!(FdInit, nominal), 4);
        assert_eq!(size_of::<ClassicMessage>(), 20);
        assert_eq!(offset_of!(ClassicMessage, data), 11);
        assert_eq!(offset_of!(ClassicMessage, time_high), 19);
        assert_eq!(size_of::<ClassicInit>(), 12);
        assert_eq!(offset_of!(ClassicInit, mode), 7);
    }

    #[test]
    fn channels() {
        assert_eq!(parse_channel("").unwrap(), (0, 0));
        assert_eq!(parse_channel("2").unwrap(), (2, 0));
        assert_eq!(parse_channel("1:1").unwrap(), (1, 1));
        assert!(parse_channel("x").is_err());
        assert!(parse_channel("0:1:2").is_err());
    }

    /// What Toomoss's examples have for 500 kbit/s and 2 Mbit/s.
    #[test]
    fn timings() {
        let config = BusConfig::new("toomoss", "").with_extra("fd", true);
        let basics = Basics::new(&config, &mut Options::new(&config)).unwrap();
        let (nominal, data) = fd_registers(&basics, 2_000_000).unwrap();
        assert_eq!(nominal[..3], [1, 59, 20]);
        assert_eq!(data[..3], [1, 14, 5]);
    }
}
