//! ZLG's CAN and CAN FD adapters (USBCAN, USBCANFD), through `zlgcan.dll`.
//!
//! The library is for Windows. It comes in ZLG's development kit, and needs the folder
//! `kerneldlls` next to it.
//!
//! The interface name is `zlg`. The channel is `DEVICE[:INDEX[:CHANNEL]]`: the kind of device,
//! which of several, and its channel, both counted from 0. For example, `USBCANFD-200U:0:1` is
//! the second channel of the first USBCANFD-200U. The device is one of `USBCAN1`, `USBCAN2`
//! (USBCAN-II), `USBCAN-2E-U`, `USBCAN-4E-U`, `USBCAN-8E-U`, `USBCANFD-200U`, `USBCANFD-100U`,
//! `USBCANFD-MINI`, `USBCANFD-800U`, `USBCANFD-400U` and `USBCANFD-800H`, or ZLG's number for
//! it. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `listen_only` | false | acknowledge nothing; `state` = `passive` is the same |
//! | `termination` | true | the resistor of 120 Ω that USBCANFD devices have |
//! | `library` | | the path of the library; else `RUST_CAN_ZLG_LIBRARY` |
//!
//! - **Bitrates** default to 500 kbit/s, and to 2 Mbit/s for data. Only common ones work, and
//!   an exact timing can't be set.
//! - **Several buses** can use the channels of one device, which is only opened once.
//! - **Detection** finds nothing: the library can't list devices.
//!
//! Ported from `CANExplorer`, which was written from ZLG's manual and headers. Neither was
//! tried on a device. In `CANExplorer`, the first bus to close ends those on the device's other
//! channels.
#![allow(unsafe_code)]

use std::collections::{BTreeMap, VecDeque};
use std::ffi::{CString, c_char, c_int, c_uint, c_void};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::clock::DeviceClock;
use crate::detect;
use crate::vendor::{
    Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, flags, listed, lock, nothing_yet,
};
use crate::{
    Bus, BusConfig, Capabilities, Direction, Error, ErrorClass, ErrorFrame, ErrorKind, Message,
    Options, Result, Timestamp,
};

/// Names of the devices, ZLG's numbers for them, and whether they have CAN FD.
const DEVICES: &[(&str, u32, bool)] = &[
    ("USBCAN1", 3, false),
    ("USBCAN2", 4, false),
    ("USBCAN-2E-U", 21, false),
    ("USBCAN-4E-U", 31, false),
    ("USBCAN-8E-U", 34, false),
    ("USBCANFD-200U", 41, true),
    ("USBCANFD-100U", 42, true),
    ("USBCANFD-MINI", 43, true),
    (ALWAYS_ISO, 59, true),
    ("USBCANFD-400U", 76, true),
    ("USBCANFD-800H", 85, true),
];
/// The one whose version of CAN FD can't be set.
const ALWAYS_ISO: &str = "USBCANFD-800U";

/// The bitrates in the manual's tables.
const BITRATES: &[(u32, ())] = &[
    (1_000_000, ()),
    (800_000, ()),
    (500_000, ()),
    (250_000, ()),
    (125_000, ()),
    (100_000, ()),
    (50_000, ()),
];
const DATA_BITRATES: &[(u32, ())] = &[
    (5_000_000, ()),
    (4_000_000, ()),
    (2_000_000, ()),
    (1_000_000, ()),
    (800_000, ()),
    (500_000, ()),
    (250_000, ()),
    (125_000, ()),
    (100_000, ()),
];
const DEFAULT_DATA_BITRATE: u32 = 2_000_000;

const OK: c_uint = 1;
const TYPE_CAN: u8 = 0;
const TYPE_FD: u8 = 1;
const EXTENDED: u32 = 0x8000_0000;
const REMOTE: u32 = 0x4000_0000;
const ERROR: u32 = 0x2000_0000;
const BRS: u8 = 0x01;
const ESI: u8 = 0x02;
/// The frame is one that this channel sent.
const ECHO: u8 = 0x20;
/// How many frames of each kind are read with one call.
const BATCH: usize = 64;
const SEND: u32 = 0;
const SEND_AND_RECEIVE: u32 = 2;

/// `can_frame` with 8 bytes, and `canfd_frame` with 64.
#[repr(C)]
#[derive(Clone, Copy)]
struct ZlgFrame<const N: usize> {
    id: u32,
    len: u8,
    /// Padding in the header for classic frames, which has `ECHO` too.
    flags: u8,
    reserved: [u8; 2],
    data: [u8; N],
}

/// `ZCAN_Transmit_Data` and `ZCAN_TransmitFD_Data`.
#[repr(C)]
struct Transmit<const N: usize> {
    frame: ZlgFrame<N>,
    kind: u32,
}

/// `ZCAN_Receive_Data` and `ZCAN_ReceiveFD_Data`.
#[repr(C)]
#[derive(Clone, Copy)]
struct Receive<const N: usize> {
    frame: ZlgFrame<N>,
    /// In microseconds.
    time: u64,
}

/// `ZCAN_CHANNEL_INIT_CONFIG`: the part for classic CAN...
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct CanConfig {
    acceptance_code: u32,
    acceptance_mask: u32,
    reserved: u32,
    filter: u8,
    timing: [u8; 2],
    mode: u8,
}

/// ... and that for CAN FD, whose timings are set in another way.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct FdConfig {
    acceptance_code: u32,
    acceptance_mask: u32,
    timing: u32,
    data_timing: u32,
    prescaler: u32,
    filter: u8,
    mode: u8,
    padding: u16,
    reserved: u32,
}

#[repr(C)]
union Configs {
    can: CanConfig,
    fd: FdConfig,
}

#[repr(C)]
struct InitConfig {
    kind: u32,
    config: Configs,
}

impl InitConfig {
    /// `fd` is for the adapter, not the frames.
    fn new(fd: bool, listen_only: bool) -> Self {
        let mode = listen_only.into();
        let mut config = Configs {
            // The larger one, so that there are zeros after the other.
            fd: FdConfig {
                mode: if fd { mode } else { 0 },
                ..FdConfig::default()
            },
        };
        if !fd {
            config.can = CanConfig {
                // Receive everything.
                acceptance_mask: u32::MAX,
                mode,
                ..CanConfig::default()
            };
        }
        Self {
            kind: if fd { TYPE_FD } else { TYPE_CAN }.into(),
            config,
        }
    }
}

crate::vendor_library! {
    struct Api("ZLG's zlgcan") {
        env: "RUST_CAN_ZLG_LIBRARY",
        names: ["zlgcan.dll"],
        locations: [],
        abi: "system",
        required {
            fn ZCAN_OpenDevice(kind: c_uint, index: c_uint, reserved: c_uint) -> *mut c_void;
            fn ZCAN_CloseDevice(device: *mut c_void) -> c_uint;
            fn ZCAN_SetValue(device: *mut c_void, path: *const c_char, value: *const c_void)
                -> c_uint;
            fn ZCAN_InitCAN(device: *mut c_void, channel: c_uint, config: *const InitConfig)
                -> *mut c_void;
            fn ZCAN_StartCAN(channel: *mut c_void) -> c_uint;
            fn ZCAN_ResetCAN(channel: *mut c_void) -> c_uint;
            fn ZCAN_GetReceiveNum(channel: *mut c_void, kind: u8) -> c_uint;
            fn ZCAN_Transmit(channel: *mut c_void, frames: *const Transmit<8>, count: c_uint)
                -> c_uint;
            fn ZCAN_TransmitFD(channel: *mut c_void, frames: *const Transmit<64>, count: c_uint)
                -> c_uint;
            fn ZCAN_Receive(
                channel: *mut c_void, frames: *mut Receive<8>, count: c_uint, wait: c_int,
            ) -> c_uint;
            fn ZCAN_ReceiveFD(
                channel: *mut c_void, frames: *mut Receive<64>, count: c_uint, wait: c_int,
            ) -> c_uint;
        }
    }
}

/// A channel as it is named in the configuration.
#[derive(Debug, PartialEq, Eq)]
struct Channel {
    name: String,
    kind: u32,
    has_fd: bool,
    index: u32,
    number: u32,
}

impl Channel {
    fn parse(text: &str) -> Result<Self> {
        let invalid = |why: String| Error::new(ErrorKind::InvalidInput, why);
        let mut parts = text.split(':').map(str::trim);
        let device = parts.next().unwrap_or_default();
        let name = device.to_ascii_uppercase().replace('_', "-");
        let number = name.parse().ok();
        let known = DEVICES
            .iter()
            .find(|(n, kind, _)| *n == name || Some(*kind) == number);
        let (name, kind, has_fd) = match (known, number) {
            (Some((name, kind, fd)), _) => ((*name).to_owned(), *kind, *fd),
            (None, Some(kind)) => (format!("device of type {kind}"), kind, false),
            (None, None) => {
                let names: Vec<_> = DEVICES.iter().map(|(name, _, _)| *name).collect();
                return Err(invalid(format!(
                    "`{device}` is no ZLG device; it must be one of {}, or ZLG's number",
                    names.join(", ")
                )));
            }
        };
        let mut next = || match parts.next().unwrap_or_default() {
            "" => Some(0),
            number => number.parse().ok(),
        };
        match (next(), next(), parts.next()) {
            (Some(index), Some(number), None) => Ok(Self {
                name,
                kind,
                has_fd,
                index,
                number,
            }),
            _ => Err(invalid(format!(
                "`{text}` is not a ZLG channel; use DEVICE, DEVICE:INDEX or DEVICE:INDEX:CHANNEL"
            ))),
        }
    }
}

/// A handle of the library, which may be used by any thread, but by one at a time.
#[derive(Clone, Copy)]
struct Handle(*mut c_void);

// SAFETY: it is only given to the library, which doesn't care for the thread.
unsafe impl Send for Handle {}

type Key = (PathBuf, u32, u32);

/// The open devices, by library, type and index. The buses on their channels share them, and
/// the last to close closes the device.
static OPEN: Mutex<BTreeMap<Key, Shared>> = Mutex::new(BTreeMap::new());

struct Shared {
    users: usize,
    /// Held for each call with the device or its channels.
    handle: Arc<Mutex<Handle>>,
}

/// A use of an open device.
struct Device {
    api: &'static Api,
    key: Key,
    handle: Arc<Mutex<Handle>>,
}

impl Device {
    fn open(api: &'static Api, channel: &Channel) -> Result<Self> {
        let key = (api.library.path().to_owned(), channel.kind, channel.index);
        let mut open = lock(&OPEN);
        if let Some(shared) = open.get_mut(&key) {
            shared.users += 1;
            let handle = Arc::clone(&shared.handle);
            return Ok(Self { api, key, handle });
        }
        // SAFETY: plain numbers.
        let handle = unsafe { (api.ZCAN_OpenDevice)(channel.kind, channel.index, 0) };
        if handle.is_null() {
            return Err(Error::new(
                ErrorKind::Initialization,
                format!(
                    "can't open the ZLG {} {}: is it connected, and its driver installed?",
                    channel.name, channel.index
                ),
            ));
        }
        let handle = Arc::new(Mutex::new(Handle(handle)));
        let shared = Shared {
            users: 1,
            handle: Arc::clone(&handle),
        };
        open.insert(key.clone(), shared);
        Ok(Self { api, key, handle })
    }

    fn set(&self, channel: u32, name: &str, value: &str) -> Result<()> {
        let c_string = |text: String| CString::new(text).expect("there are no 0 bytes");
        let path = c_string(format!("{channel}/{name}"));
        let text = c_string(value.to_owned());
        let handle = lock(&self.handle);
        // SAFETY: the device is open, and both are C strings, which these values are given as.
        let done =
            unsafe { (self.api.ZCAN_SetValue)(handle.0, path.as_ptr(), text.as_ptr().cast()) };
        if done == OK {
            return Ok(());
        }
        Err(Error::new(
            ErrorKind::Initialization,
            format!("the ZLG device refused to set {name} to {value}"),
        ))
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
            unsafe { (self.api.ZCAN_CloseDevice)(lock(&self.handle).0) };
        }
    }
}

struct Zlg {
    /// Guarded by the device's lock.
    channel: Handle,
    device: Device,
    has_fd: bool,
    own_messages: bool,
    clock: Mutex<DeviceClock>,
    /// What was read, but not received yet.
    read: Mutex<Waiting>,
}

type ReceiveFunction<const N: usize> =
    unsafe extern "system" fn(*mut c_void, *mut Receive<N>, c_uint, c_int) -> c_uint;

/// Frames in the order the adapter received them. The library keeps the two kinds apart, so
/// they have to be put together again by their times.
#[derive(Default)]
struct Waiting {
    classic: VecDeque<Receive<8>>,
    fd: VecDeque<Receive<64>>,
    /// Up to this time, no frame is missing that the library still has.
    complete: u64,
}

/// The next frame of either kind.
enum Next {
    Classic(Receive<8>),
    Fd(Receive<64>),
}

impl Waiting {
    fn pop(&mut self) -> Option<Next> {
        let time = |time: Option<u64>| time.filter(|t| *t <= self.complete);
        let classic = time(self.classic.front().map(|f| f.time));
        let fd = time(self.fd.front().map(|f| f.time));
        match (classic, fd) {
            (Some(c), Some(f)) if f < c => self.fd.pop_front().map(Next::Fd),
            (Some(_), _) => self.classic.pop_front().map(Next::Classic),
            (None, Some(_)) => self.fd.pop_front().map(Next::Fd),
            (None, None) => None,
        }
    }

    /// Reads more. `classic` and `fd` add frames, and return whether there may be more.
    fn fill(
        &mut self,
        mut classic: impl FnMut(&mut VecDeque<Receive<8>>) -> bool,
        mut fd: impl FnMut(&mut VecDeque<Receive<64>>) -> bool,
    ) {
        let last = |time: Option<u64>| time.unwrap_or(0);
        let mut more_classic = classic(&mut self.classic);
        // Older CAN FD frames than these have arrived by now...
        let classic_time = last(self.classic.back().map(|f| f.time));
        let more_fd = fd(&mut self.fd);
        let fd_time = last(self.fd.back().map(|f| f.time));
        if !self.fd.is_empty() && !more_classic {
            // ... and older classic ones than those by now.
            more_classic = classic(&mut self.classic);
        }
        self.complete = classic_time.max(fd_time);
        if more_fd {
            self.complete = self.complete.min(fd_time);
        }
        if more_classic {
            let read = last(self.classic.back().map(|f| f.time));
            self.complete = self.complete.min(read);
        }
    }
}

// SAFETY: the channel's handle is only used with the device's lock.
unsafe impl Sync for Zlg {}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let mut basics = Basics::new(config, &mut options)?;
    let termination = options.bool("termination")?.unwrap_or(true);
    options.finish();
    basics.refuse("zlgcan", false, true, false)?;
    let channel = Channel::parse(&config.channel)?;
    basics.refuse(
        &format!("the ZLG {}", channel.name),
        !channel.has_fd,
        false,
        false,
    )?;
    listed(BITRATES, basics.bitrate)?;
    let data_bitrate = *basics.data_bitrate.get_or_insert(DEFAULT_DATA_BITRATE);
    if basics.fd {
        listed(DATA_BITRATES, data_bitrate)?;
    }

    let api = Api::load(basics.library.as_deref())?;
    let device = Device::open(api, &channel)?;
    let set = |name, value: &str| device.set(channel.number, name, value);
    if channel.has_fd {
        if channel.name != ALWAYS_ISO {
            set("canfd_standard", "0")?;
        }
        set("canfd_abit_baud_rate", &basics.bitrate.to_string())?;
        // Also for classic CAN, as it is the same controller.
        set("canfd_dbit_baud_rate", &data_bitrate.to_string())?;
    } else {
        set("baud_rate", &basics.bitrate.to_string())?;
    }
    let init = InitConfig::new(channel.has_fd, basics.listen_only);
    let handle = {
        let device = lock(&device.handle);
        // SAFETY: the device is open, and the configuration is only read.
        unsafe { (api.ZCAN_InitCAN)(device.0, channel.number, &raw const init) }
    };
    let failed = || {
        Error::new(
            ErrorKind::Initialization,
            format!(
                "can't start channel {} of the ZLG {}",
                channel.number, channel.name
            ),
        )
    };
    if handle.is_null() {
        return Err(failed());
    }
    if channel.has_fd {
        // Spelt as ZLG does.
        set("initenal_resistance", if termination { "1" } else { "0" })?;
    }
    {
        let _device = lock(&device.handle);
        // SAFETY: the channel is initialized.
        if unsafe { (api.ZCAN_StartCAN)(handle) } != OK {
            return Err(failed());
        }
    }

    let capabilities = Capabilities::HARDWARE_TIMESTAMPS
        | Capabilities::LISTEN_ONLY
        | Capabilities::OWN_MESSAGES
        | Capabilities::ERROR_FRAMES
        | Capabilities::CONFIGURE;
    let mut info = basics.info("zlg", config.channel.as_str(), capabilities);
    info.device = Some(format!("ZLG {}", channel.name));
    let driver = Zlg {
        channel: Handle(handle),
        device,
        has_fd: channel.has_fd,
        own_messages: basics.own_messages,
        clock: Mutex::new(DeviceClock::new(1000, u64::MAX)),
        read: Mutex::default(),
    };
    Ok(Box::new(DriverBus::new(info, basics.listen_only, driver)))
}

impl<const N: usize> Transmit<N> {
    fn new(frame: &Outgoing, own_messages: bool) -> Self {
        let mut data = [0; N];
        data.copy_from_slice(&frame.data[..N]);
        Self {
            frame: ZlgFrame {
                id: frame.id | flags(&[(frame.extended, EXTENDED), (frame.remote, REMOTE)]),
                len: frame.len,
                flags: flags(&[(frame.brs, BRS), (frame.esi, ESI)]),
                reserved: [0; 2],
                data,
            },
            kind: if own_messages { SEND_AND_RECEIVE } else { SEND },
        }
    }
}

impl<const N: usize> Receive<N> {
    fn empty() -> Self {
        Self {
            frame: ZlgFrame {
                id: 0,
                len: 0,
                flags: 0,
                reserved: [0; 2],
                data: [0; N],
            },
            time: 0,
        }
    }
}

impl Zlg {
    /// Reads up to [`BATCH`] frames of a kind. Returns whether there may be more.
    fn read_kind<const N: usize>(
        &self,
        kind: u8,
        receive: ReceiveFunction<N>,
        frames: &mut VecDeque<Receive<N>>,
    ) -> bool {
        let mut buffer = [Receive::empty(); BATCH];
        let room = c_uint::try_from(BATCH).unwrap_or(1);
        let count = {
            let _device = lock(&self.device.handle);
            // SAFETY: the channel is open.
            if unsafe { (self.device.api.ZCAN_GetReceiveNum)(self.channel.0, kind) } == 0 {
                return false;
            }
            // SAFETY: there is room for as many frames as it says, and it doesn't wait.
            unsafe { receive(self.channel.0, buffer.as_mut_ptr(), room, 0) }
        };
        // An error may be a number that is far too high.
        let count = usize::try_from(count).unwrap_or(0);
        let count = if count <= BATCH { count } else { 0 };
        frames.extend(&buffer[..count]);
        count == BATCH
    }

    fn reading<const N: usize>(&self, received: &Receive<N>) -> Result<Reading> {
        let (f, fd) = (&received.frame, N > 8);
        let echo = f.flags & ECHO != 0;
        if echo && !self.own_messages {
            return Ok(Reading::Skip);
        }
        let frame = if f.id & ERROR != 0 {
            ErrorFrame::new(ErrorClass::BUS_ERROR).into()
        } else {
            RawFrame {
                id: f.id,
                extended: f.id & EXTENDED != 0,
                remote: f.id & REMOTE != 0,
                fd,
                brs: f.flags & BRS != 0,
                esi: f.flags & ESI != 0,
                len: f.len.into(),
                data: &f.data,
            }
            .build()?
        };
        let time = lock(&self.clock).time(received.time, Timestamp::now());
        let direction = if echo { Direction::Tx } else { Direction::Rx };
        Ok(Reading::Message(
            Message::new(frame, time).with_direction(direction),
        ))
    }
}

impl Driver for Zlg {
    const KNOWS_WHY: bool = false;

    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let api = self.device.api;
        let _device = lock(&self.device.handle);
        let sent = if frame.fd {
            let message = Transmit::<64>::new(frame, self.own_messages);
            // SAFETY: the channel is open, and the one frame is only read.
            unsafe { (api.ZCAN_TransmitFD)(self.channel.0, &raw const message, 1) }
        } else {
            let message = Transmit::<8>::new(frame, self.own_messages);
            // SAFETY: as above.
            unsafe { (api.ZCAN_Transmit)(self.channel.0, &raw const message, 1) }
        };
        // It says how many were sent, but never why not.
        Ok(sent == 1)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut waiting = lock(&self.read);
        let mut next = waiting.pop();
        if next.is_none() {
            let api = self.device.api;
            waiting.fill(
                |frames| self.read_kind(TYPE_CAN, api.ZCAN_Receive, frames),
                |frames| self.has_fd && self.read_kind(TYPE_FD, api.ZCAN_ReceiveFD, frames),
            );
            next = waiting.pop();
        }
        match next {
            Some(Next::Classic(frame)) => self.reading(&frame),
            Some(Next::Fd(frame)) => self.reading(&frame),
            None => Ok(nothing_yet(wait)),
        }
    }
}

impl Drop for Zlg {
    fn drop(&mut self) {
        let _device = lock(&self.device.handle);
        // SAFETY: the channel is not used again. The device closes after this.
        unsafe { (self.device.api.ZCAN_ResetCAN)(self.channel.0) };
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

    /// As in ZLG's `zlgcan.h` and `canframe.h`.
    #[test]
    fn layout() {
        assert_eq!(size_of::<ZlgFrame<8>>(), 16);
        assert_eq!(size_of::<ZlgFrame<64>>(), 72);
        assert_eq!(size_of::<Transmit<8>>(), 20);
        assert_eq!(size_of::<Receive<8>>(), 24);
        assert_eq!(size_of::<Transmit<64>>(), 76);
        assert_eq!(size_of::<Receive<64>>(), 80);
        assert_eq!(size_of::<InitConfig>(), 32);
        let config = offset_of!(InitConfig, config);
        assert_eq!(config + offset_of!(CanConfig, mode), 19);
        assert_eq!(config + offset_of!(FdConfig, mode), 25);
    }

    #[test]
    fn frames_of_both_kinds_are_put_in_order() {
        fn at<const N: usize>(time: u64) -> Receive<N> {
            Receive {
                time,
                ..Receive::empty()
            }
        }
        let times = |waiting: &mut Waiting| {
            let next = std::iter::from_fn(|| waiting.pop());
            let time = next.map(|next| match next {
                Next::Classic(f) => f.time,
                Next::Fd(f) => f.time,
            });
            time.collect::<Vec<_>>()
        };
        let mut waiting = Waiting::default();
        // While it reads, 3 (classic) and then 5 (CAN FD) and 6 (classic) arrive.
        let mut classic = VecDeque::from([vec![1], vec![3, 6]]);
        waiting.fill(
            |frames| {
                frames.extend(classic.pop_front().unwrap().into_iter().map(at));
                false
            },
            |frames| {
                frames.extend([2, 4].map(at));
                false
            },
        );
        assert_eq!(times(&mut waiting), [1, 2, 3, 4]);
        waiting.fill(
            |_| false,
            |frames| {
                frames.extend([5].map(at));
                false
            },
        );
        assert_eq!(times(&mut waiting), [5, 6]);
        // There are more classic frames than were read, so the later CAN FD frame waits.
        waiting.fill(
            |frames| {
                frames.extend([7, 8].map(at));
                true
            },
            |frames| {
                frames.extend([10].map(at));
                false
            },
        );
        assert_eq!(times(&mut waiting), [7, 8]);
        let mut classic = VecDeque::from([9]);
        waiting.fill(
            |frames| {
                frames.extend(classic.pop_front().map(at));
                false
            },
            |_| false,
        );
        assert_eq!(times(&mut waiting), [9, 10]);
    }

    #[test]
    fn channels() {
        let channel = |text| Channel::parse(text).unwrap();
        let all = channel("usbcanfd_200u:1:2");
        assert_eq!(
            (all.kind, all.has_fd, all.index, all.number),
            (41, true, 1, 2)
        );
        assert_eq!(channel("41::2").name, "USBCANFD-200U");
        assert_eq!(channel("USBCAN2").kind, 4);
        assert_eq!(channel("99").kind, 99);
        for bad in ["", "nothing", "USBCAN2:x", "USBCAN2:0:0:0", "USBCAN2:-1"] {
            assert!(Channel::parse(bad).is_err(), "{bad}");
        }
    }
}
