//! HMS Networks' Ixxat adapters, through the VCI: `vcinpl2.dll` for CAN FD, and `vcinpl.dll`
//! for classic CAN.
//!
//! The library is for Windows and comes with the VCI driver. On Linux, use `socketcan` with
//! the vendor's driver.
//!
//! The interface name is `ixxat`, and the channel is the number of the adapter's CAN
//! connection, from `0`, the default. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `unique_hardware_id` | | which adapter, as `HW123456`; else the first |
//! | `extended` | true | also receive frames with 29-bit identifiers |
//! | `listen_only` | false | acknowledge nothing; `state` = `passive` is the same |
//! | `rx_fifo_size` | 1024 | how many received frames the driver keeps |
//! | `tx_fifo_size` | 128 | and how many to send |
//! | `tseg1_abr`, `tseg2_abr`, `sjw_abr` | | CAN FD: the bit timing of the arbitration phase |
//! | `tseg1_dbr`, `tseg2_dbr`, `sjw_dbr` | | CAN FD: that of the data phase |
//! | `ssp_dbr` | | CAN FD: the secondary sample point of the data phase, in the same unit |
//! | `library` | | the path of the library; else `RUST_CAN_IXXAT_LIBRARY`, or `RUST_CAN_IXXAT_FD_LIBRARY` for CAN FD |
//!
//! - **Bitrates** default to 500 kbit/s, and 2 Mbit/s for data. An exact timing is for a clock
//!   of 8 MHz in classic CAN. In CAN FD, the driver picks the clock, so that only the
//!   proportions and the bitrates of the timing count.
//! - **Several programs** can use a channel. The first one decides on the bitrate and the mode,
//!   which the others then can't change; there is a warning in the log.
//! - **Periodic sending** of a single frame is done by the adapter, unless own messages are
//!   asked for. An update replaces the frame and starts its period again.
//! - **Errors** on the bus are messages with error frames.
//!
//! Ported from python-can's `ixxat`, with these differences:
//!
//! - python-can fails to receive while the controller is in an error state. Here, it has
//!   [`Bus::state`] and error frames.
//! - All filters work in this library. python-can's in the adapter are for CAN FD only, and
//!   take the bit for remote frames as part of the identifier.
//! - Bitrates that python-can has no timing for get one here.
//! - A duration below the period sends one frame, instead of going on for good.
//! - [`Bus::flush_tx`] does nothing, as the library has no call for it. python-can's waits.
#![allow(unsafe_code)]

use std::ffi::{CStr, c_char, c_void};
use std::path::Path;
use std::ptr::null_mut;
use std::sync::{Arc, Mutex, Weak};
use std::time::{Duration, Instant};

use crate::clock::DeviceClock;
use crate::detect::{self, DetectOptions, Detected};
use crate::frame::dlc_to_len;
use crate::vendor::{
    Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, cannot_listen, classic_timing, flags,
    listed, lock, new_state, violation,
};
use crate::{
    Bus, BusConfig, BusState, Capabilities, ControllerState, CyclicTask, Direction, Error,
    ErrorClass, ErrorFrame, ErrorKind, Frame, Message, Options, Protocol, ProtocolViolation,
    Result, Timestamp, Timing,
};

/// The registers BTR0 and BTR1 for bitrates.
const BITRATES: &[(u32, u16)] = &[
    (10_000, 0x311C),
    (20_000, 0x181C),
    (50_000, 0x091C),
    (100_000, 0x041C),
    (125_000, 0x031C),
    (250_000, 0x011C),
    (500_000, 0x001C),
    (667_000, 0x0018),
    (800_000, 0x0016),
    (1_000_000, 0x0014),
];
const CLOCK: u32 = 8_000_000;

/// Segments 1 and 2, jump width and secondary sample point for data bitrates.
const DATA_TIMINGS: &[(u32, [u16; 4])] = &[
    (500_000, [6400, 1600, 1600, 6400]),
    (833_333, [1600, 400, 400, 1620]),
    (1_000_000, [1600, 400, 400, 1600]),
    (1_538_461, [1000, 300, 300, 1040]),
    (2_000_000, [1600, 400, 400, 1600]),
    (4_000_000, [800, 200, 200, 800]),
    (5_000_000, [600, 200, 200, 600]),
    (6_666_666, [400, 200, 200, 402]),
    (8_000_000, [400, 100, 100, 250]),
    (10_000_000, [300, 100, 100, 200]),
];
/// The one for all others, and for arbitration: it samples at 80 %.
const TIMING: [u16; 4] = [6400, 1600, 1600, 6400];
const DEFAULT_DATA_BITRATE: u32 = 2_000_000;

const RX_QUEUE: u16 = 1024;
const TX_QUEUE: u16 = 128;
/// How many of an adapter's connections detection tries, as python-can does.
const MAX_CHANNELS: u32 = 4;

const OK: u32 = 0;
const INVALID_HANDLE: u32 = 0xE001_0007;
const ACCESS_DENIED: u32 = 0xE001_000A;
const TIMEOUT: u32 = 0xE001_000B;
const NO_MORE_ITEMS: u32 = 0xE001_000F;
const RX_EMPTY: u32 = 0xE001_0012;
const TX_FULL: u32 = 0xE001_0013;
const DISCONNECTED: u32 = 0xE001_0019;

const MODE_STANDARD: u8 = 1;
const MODE_EXTENDED: u8 = 2;
const MODE_ERRORS: u8 = 4;
const MODE_LISTEN_ONLY: u8 = 8;
const MODE_FD_LENGTH: u8 = 1;
const MODE_FD_BITRATE: u8 = 2;
const FILTER_PASS: u8 = 2;

const FEATURE_BOTH_IDS: u32 = 2;
const FEATURE_ERRORS: u32 = 8;
const FEATURE_LISTEN_ONLY: u32 = 0x40;
const FEATURE_SCHEDULER: u32 = 0x80;
const FEATURE_FD_LENGTH: u32 = 0x2000;
const FEATURE_FD_BITRATE: u32 = 0x4000;

const STATUS_OVERRUN: u32 = 2;
const STATUS_WARNING: u32 = 4;
const STATUS_BUS_OFF: u32 = 8;

/// Kinds of messages.
const DATA: u8 = 0;
const ERROR: u8 = 2;
const STATUS: u8 = 3;

/// In the second byte of a message's information.
const FD: u8 = 4;
const BRS: u8 = 8;
const ESI: u8 = 0x10;
/// In the third byte, over the length code.
const OVERRUN: u8 = 0x10;
const OWN: u8 = 0x20;
const REMOTE: u8 = 0x40;
const EXTENDED: u8 = 0x80;

type Handle = *mut c_void;

/// `VCIDEVICEINFO`.
#[repr(C)]
#[derive(Clone, Copy)]
struct DeviceInfo {
    id: i64,
    class: [u8; 16],
    versions: [u8; 8],
    hardware_id: [u8; 16],
    description: [u8; 128],
    manufacturer: [u8; 126],
    release: u16,
}

/// `CANMSG`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct ClassicMessage {
    time: u32,
    id: u32,
    info: [u8; 4],
    data: [u8; 8],
}

/// `CANMSG2`.
#[repr(C)]
#[derive(Clone, Copy)]
struct RawMessage {
    time: u32,
    reserved: u32,
    id: u32,
    info: [u8; 4],
    data: [u8; 64],
}

/// `CANCYCLICTXMSG2`. `CANCYCLICTXMSG` is the same with only eight bytes of data, so this one
/// also serves for it.
#[repr(C)]
#[derive(Clone, Copy)]
struct CyclicMessage {
    ticks: u16,
    increment_mode: u8,
    increment_index: u8,
    id: u32,
    info: [u8; 4],
    data: [u8; 64],
}

/// `CANBTP`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
struct BitRate {
    /// 0 is to have the driver find the prescaler.
    mode: u32,
    bitrate: u32,
    tseg1: u16,
    tseg2: u16,
    sjw: u16,
    ssp: u16,
}

/// `CANCAPABILITIES`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct ClassicCapabilities {
    controller: u16,
    coupling: u16,
    features: u32,
    clock: u32,
    timestamp_divisor: u32,
    cyclic_divisor: u32,
    cyclic_max_ticks: u32,
    delayed: [u32; 2],
}

/// `CANCAPABILITIES2`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct RawCapabilities {
    controller: u16,
    coupling: u16,
    features: u32,
    clock: u32,
    limits: [BitRate; 4],
    timestamp_clock: u32,
    timestamp_divisor: u32,
    cyclic_clock: u32,
    cyclic_divisor: u32,
    cyclic_max_ticks: u32,
    delayed: [u32; 3],
}

/// `CANLINESTATUS`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct ClassicStatus {
    mode: u8,
    timing: [u8; 2],
    load: u8,
    status: u32,
}

/// `CANLINESTATUS2`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct RawStatus {
    mode: u8,
    extended_mode: u8,
    load: u8,
    reserved: u8,
    timings: [BitRate; 2],
    status: u32,
}

// The two libraries differ in these functions, and in the structs that the others take.
crate::vendor_library! {
    struct Classic("Ixxat's VCI") {
        env: "RUST_CAN_IXXAT_LIBRARY",
        names: ["vcinpl.dll"],
        locations: [],
        abi: "system",
        required {
            fn canChannelInitialize(
                channel: Handle, rx_size: u16, rx_threshold: u16, tx_size: u16, tx_threshold: u16,
            ) -> u32;
            fn canControlInitialize(control: Handle, mode: u8, btr0: u8, btr1: u8) -> u32;
        }
    }
}

crate::vendor_library! {
    struct Fd("Ixxat's VCI for CAN FD") {
        env: "RUST_CAN_IXXAT_FD_LIBRARY",
        names: ["vcinpl2.dll"],
        locations: [],
        abi: "system",
        required {
            fn canChannelInitialize(
                channel: Handle, rx_size: u16, rx_threshold: u16, tx_size: u16, tx_threshold: u16,
                filter_size: u32, filter_mode: u8,
            ) -> u32;
            fn canControlInitialize(
                control: Handle, mode: u8, extended_mode: u8, standard_filter: u8,
                extended_filter: u8, standard_ids: u32, extended_ids: u32,
                bitrate: *const BitRate, data_bitrate: *const BitRate,
            ) -> u32;
        }
    }
}

crate::vendor_library! {
    /// What both have. Always loaded by the path of one of them.
    struct Api("Ixxat's VCI") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn vciInitialize() -> u32;
            fn vciEnumDeviceOpen(list: *mut Handle) -> u32;
            fn vciEnumDeviceNext(list: Handle, info: *mut DeviceInfo) -> u32;
            fn vciEnumDeviceClose(list: Handle) -> u32;
            fn vciDeviceOpen(id: *const i64, device: *mut Handle) -> u32;
            fn vciDeviceClose(device: Handle) -> u32;
            fn canChannelOpen(
                device: Handle, number: u32, exclusive: i32, channel: *mut Handle,
            ) -> u32;
            fn canChannelActivate(channel: Handle, on: i32) -> u32;
            fn canChannelPeekMessage(channel: Handle, message: *mut c_void) -> u32;
            fn canChannelReadMessage(channel: Handle, millis: u32, message: *mut c_void) -> u32;
            fn canChannelPostMessage(channel: Handle, message: *const c_void) -> u32;
            fn canChannelClose(channel: Handle) -> u32;
            fn canControlOpen(device: Handle, number: u32, control: *mut Handle) -> u32;
            fn canControlGetCaps(control: Handle, capabilities: *mut c_void) -> u32;
            fn canControlGetStatus(control: Handle, status: *mut c_void) -> u32;
            fn canControlStart(control: Handle, on: i32) -> u32;
            fn canControlReset(control: Handle) -> u32;
            fn canControlClose(control: Handle) -> u32;
            fn canSchedulerOpen(device: Handle, number: u32, scheduler: *mut Handle) -> u32;
            fn canSchedulerActivate(scheduler: Handle, on: i32) -> u32;
            fn canSchedulerAddMessage(
                scheduler: Handle, message: *const c_void, index: *mut u32,
            ) -> u32;
            fn canSchedulerStartMessage(scheduler: Handle, index: u32, count: u16) -> u32;
            fn canSchedulerRemMessage(scheduler: Handle, index: u32) -> u32;
            fn canSchedulerClose(scheduler: Handle) -> u32;
        }
        optional {
            // It has one name or the other.
            fn vciFormatError(code: u32, text: *mut c_char, size: u32);
            fn vciFormatErrorA(code: u32, text: *mut c_char, size: u32);
        }
    }
}

/// The libraries that were initialized, which is needed once.
static INITIALIZED: Mutex<Vec<&'static Path>> = Mutex::new(Vec::new());

impl Api {
    fn new(library: &Path) -> Result<&'static Self> {
        let api = Self::load(Some(library))?;
        let mut initialized = lock(&INITIALIZED);
        if !initialized.contains(&api.library.path()) {
            // SAFETY: takes nothing.
            let code = unsafe { (api.vciInitialize)() };
            api.checked(ErrorKind::Unavailable, "can't start the VCI", code)?;
            initialized.push(api.library.path());
        }
        Ok(api)
    }

    fn checked(&self, kind: ErrorKind, doing: &str, code: u32) -> Result<()> {
        if code == OK {
            return Ok(());
        }
        let mut text = [0_u8; 256];
        if let Some(format) = self.vciFormatError.or(self.vciFormatErrorA) {
            // SAFETY: there is room for one byte less than it is told, so that it ends with a 0.
            unsafe { format(code, text.as_mut_ptr().cast(), 255) };
        }
        let text = to_text(&text);
        let why = match code {
            _ if !text.is_empty() => text.as_str(),
            DISCONNECTED => "the adapter was disconnected",
            _ => "unknown error",
        };
        let kind = match code {
            INVALID_HANDLE | DISCONNECTED if kind == ErrorKind::Operation => ErrorKind::Closed,
            _ => kind,
        };
        Err(Error::new(kind, format!("{doing}: {why}")).with_code(code.into()))
    }

    /// The adapters that are connected.
    fn devices(&self) -> Result<Vec<DeviceInfo>> {
        let doing = "can't list the adapters";
        let mut list = null_mut();
        // SAFETY: there is room for the handle.
        let code = unsafe { (self.vciEnumDeviceOpen)(&raw mut list) };
        self.checked(ErrorKind::Initialization, doing, code)?;
        let mut devices = Vec::new();
        let code = loop {
            let mut info = DeviceInfo {
                id: 0,
                class: [0; 16],
                versions: [0; 8],
                hardware_id: [0; 16],
                description: [0; 128],
                manufacturer: [0; 126],
                release: 0,
            };
            // SAFETY: the list is open, and there is room for the adapter.
            let code = unsafe { (self.vciEnumDeviceNext)(list, &raw mut info) };
            if code != OK {
                break code;
            }
            devices.push(info);
        };
        // SAFETY: the list is not used again.
        unsafe { (self.vciEnumDeviceClose)(list) };
        if code != NO_MORE_ITEMS {
            self.checked(ErrorKind::Initialization, doing, code)?;
        }
        Ok(devices)
    }
}

/// The text up to the first zero byte, or all of it.
fn to_text(bytes: &[u8]) -> String {
    let text = CStr::from_bytes_until_nul(bytes).map_or(bytes, CStr::to_bytes);
    String::from_utf8_lossy(text).trim().to_owned()
}

impl DeviceInfo {
    fn hardware_id(&self) -> String {
        to_text(&self.hardware_id)
    }

    fn describe(&self) -> String {
        let name = to_text(&self.description);
        let name = if name.is_empty() {
            "Ixxat adapter"
        } else {
            &name
        };
        format!("{name}, {}", self.hardware_id())
    }
}

/// Handles of the library, which any thread may use.
macro_rules! handle {
    ($(#[$meta:meta])* $name:ident, $closed:ident) => {
        $(#[$meta])*
        struct $name {
            api: &'static Api,
            raw: Handle,
        }

        // SAFETY: the handles are the driver's, and its calls can come from any thread.
        unsafe impl Send for $name {}
        // SAFETY: as above.
        unsafe impl Sync for $name {}

        impl Drop for $name {
            fn drop(&mut self) {
                // SAFETY: the handle is not used again.
                unsafe { (self.api.$closed)(self.raw) };
            }
        }
    };
}

handle!(Device, vciDeviceClose);
handle!(
    /// A queue for receiving and one for sending.
    Channel,
    canChannelClose
);
handle!(
    /// The CAN controller.
    Control,
    canControlClose
);
handle!(
    /// What sends periodically.
    Scheduler,
    canSchedulerClose
);

impl Device {
    fn open(api: &'static Api, info: &DeviceInfo) -> Result<Self> {
        let mut raw = null_mut();
        // SAFETY: the number is from the driver, and there is room for the handle.
        let code = unsafe { (api.vciDeviceOpen)(&raw const info.id, &raw mut raw) };
        let doing = format!("can't open the {}", info.describe());
        api.checked(ErrorKind::Initialization, &doing, code)?;
        Ok(Self { api, raw })
    }

    fn channel(&self, number: u32) -> Result<Channel> {
        let (api, mut raw) = (self.api, null_mut());
        // SAFETY: the adapter is open, and there is room for the handle. 0 is to share it.
        let code = unsafe { (api.canChannelOpen)(self.raw, number, 0, &raw mut raw) };
        let doing = format!("can't open channel {number}");
        api.checked(ErrorKind::Initialization, &doing, code)?;
        Ok(Channel { api, raw })
    }
}

/// What the backend needs of a controller's capabilities.
struct Abilities {
    features: u32,
    /// Clock and divisor of the times of messages.
    timestamps: (u32, u32),
    /// The same for the periods of the scheduler.
    cyclic: (u32, u32),
    cyclic_max_ticks: u32,
}

impl Control {
    fn abilities(&self, fd: bool) -> Result<Abilities> {
        let mut classic = ClassicCapabilities::default();
        let mut raw = RawCapabilities::default();
        let to = if fd {
            (&raw mut raw).cast()
        } else {
            (&raw mut classic).cast()
        };
        // SAFETY: the controller is open, and there is room for what this library has.
        let code = unsafe { (self.api.canControlGetCaps)(self.raw, to) };
        let doing = "can't read what the adapter can do";
        self.api.checked(ErrorKind::Initialization, doing, code)?;
        Ok(if fd {
            Abilities {
                features: raw.features,
                timestamps: (raw.timestamp_clock, raw.timestamp_divisor),
                cyclic: (raw.cyclic_clock, raw.cyclic_divisor),
                cyclic_max_ticks: raw.cyclic_max_ticks,
            }
        } else {
            Abilities {
                features: classic.features,
                timestamps: (classic.clock, classic.timestamp_divisor),
                cyclic: (classic.clock, classic.cyclic_divisor),
                cyclic_max_ticks: classic.cyclic_max_ticks,
            }
        })
    }

    /// Goes on or off the bus. `false` means that another program decides on that.
    fn start(&self, on: bool) -> Result<bool> {
        // SAFETY: the controller is open.
        let code = unsafe { (self.api.canControlStart)(self.raw, on.into()) };
        if code == ACCESS_DENIED {
            return Ok(false);
        }
        let doing = "can't start or stop the controller";
        self.api.checked(ErrorKind::Operation, doing, code)?;
        Ok(true)
    }
}

/// The library's struct for a frame, with room for one of either library.
struct Buffer {
    fd: bool,
    long: RawMessage,
    short: ClassicMessage,
}

impl Buffer {
    fn new(fd: bool, message: RawMessage) -> Self {
        let mut short = ClassicMessage {
            time: message.time,
            id: message.id,
            info: message.info,
            data: [0; 8],
        };
        short.data.copy_from_slice(&message.data[..8]);
        Self {
            fd,
            long: message,
            short,
        }
    }

    fn pointer(&mut self) -> *mut c_void {
        if self.fd {
            (&raw mut self.long).cast()
        } else {
            (&raw mut self.short).cast()
        }
    }

    fn message(&self) -> RawMessage {
        if self.fd {
            return self.long;
        }
        let mut data = [0; 64];
        data[..8].copy_from_slice(&self.short.data);
        RawMessage {
            time: self.short.time,
            reserved: 0,
            id: self.short.id,
            info: self.short.info,
            data,
        }
    }
}

const NOTHING: RawMessage = RawMessage {
    time: 0,
    reserved: 0,
    id: 0,
    info: [0; 4],
    data: [0; 64],
};

/// The information of a frame to send.
fn information(frame: &Outgoing, own: bool) -> [u8; 4] {
    let kind = flags(&[(frame.fd, FD), (frame.brs, BRS), (frame.esi, ESI)]);
    let rest = flags(&[
        (own, OWN),
        (frame.remote, REMOTE),
        (frame.extended, EXTENDED),
    ]);
    [DATA, kind, rest | frame.dlc, 0]
}

struct Ixxat {
    // Closed in this order.
    scheduler: Mutex<Option<Arc<Cyclic>>>,
    channel: Channel,
    control: Control,
    device: Arc<Device>,
    number: u32,
    fd: bool,
    own_messages: bool,
    abilities: Abilities,
    /// In nanoseconds, since a tick need not be a whole number of them.
    clock: Mutex<DeviceClock>,
}

/// How many nanoseconds a number of ticks is.
fn nanos(ticks: u64, (clock, divisor): (u32, u32)) -> u64 {
    let nanos = u128::from(ticks) * u128::from(divisor) * 1_000_000_000 / u128::from(clock.max(1));
    u64::try_from(nanos).unwrap_or(u64::MAX)
}

/// The timings for CAN FD, from the options, the exact timing, or the lists.
fn timings(basics: &Basics, options: &mut Options<'_>) -> Result<[BitRate; 2]> {
    let ssp = options.int("ssp_dbr")?;
    let mut custom = |names: [&'static str; 3]| -> Result<Option<[u16; 4]>> {
        let [tseg1, tseg2, sjw] = names.map(|name| options.int(name));
        match (tseg1?, tseg2?, sjw?) {
            (Some(tseg1), Some(tseg2), Some(sjw)) => Ok(Some([tseg1, tseg2, sjw, tseg1])),
            (None, None, None) => Ok(None),
            _ => Err(Error::new(
                ErrorKind::InvalidInput,
                format!(
                    "`{}`, `{}` and `{}` go together",
                    names[0], names[1], names[2]
                ),
            )),
        }
    };
    let nominal = custom(["tseg1_abr", "tseg2_abr", "sjw_abr"])?;
    let data = custom(["tseg1_dbr", "tseg2_dbr", "sjw_dbr"])?;
    let data_bitrate = basics.data_bitrate.unwrap_or(DEFAULT_DATA_BITRATE);
    let exact = match &basics.timing {
        Some(Timing::Fd(t)) => {
            // The segment before the sample point includes the bit's first quantum.
            let of = |tseg1: u32, tseg2: u32, sjw: u32| {
                [tseg1 + 1, tseg2, sjw, tseg1 + 1].map(|n| u16::try_from(n).unwrap_or(u16::MAX))
            };
            let (n, d) = (t.nominal(), t.data());
            Some([of(n.tseg1, n.tseg2, n.sjw), of(d.tseg1, d.tseg2, d.sjw)])
        }
        _ => None,
    };
    let nominal = nominal.or(exact.map(|e| e[0])).unwrap_or(TIMING);
    let listed = || listed(DATA_TIMINGS, data_bitrate).unwrap_or(TIMING);
    let mut data = data.or(exact.map(|e| e[1])).unwrap_or_else(listed);
    data[3] = ssp.unwrap_or(data[3]);
    let of = |bitrate, [tseg1, tseg2, sjw, ssp]: [u16; 4]| BitRate {
        mode: 0,
        bitrate,
        tseg1,
        tseg2,
        sjw,
        ssp,
    };
    let mut nominal = of(basics.bitrate, nominal);
    // That is only for the data phase.
    nominal.ssp = 0;
    Ok([nominal, of(data_bitrate, data)])
}

/// Which registers a classic bitrate or timing needs, and its bitrate.
fn registers(basics: &Basics) -> Result<([u8; 2], u32)> {
    let timing = match &basics.timing {
        Some(Timing::Classic(t)) => Some(t),
        _ => None,
    };
    if let (None, Ok(registers)) = (timing, listed(BITRATES, basics.bitrate)) {
        return Ok((registers.to_be_bytes(), basics.bitrate));
    }
    let t = classic_timing(timing, basics.bitrate, CLOCK)?;
    Ok(([t.btr0(), t.btr1()], t.bitrate()))
}

/// How the library for one kind of bus sets it up.
enum Setup {
    Classic(&'static Classic, [u8; 2]),
    Fd(&'static Fd, [BitRate; 2]),
}

impl Setup {
    fn channel(&self, channel: &Channel, rx_size: u16, tx_size: u16) -> Result<()> {
        let (api, raw) = (channel.api, channel.raw);
        let code = match self {
            // SAFETY: the channel is open.
            Self::Classic(l, _) => unsafe { (l.canChannelInitialize)(raw, rx_size, 1, tx_size, 1) },
            // SAFETY: as above.
            Self::Fd(l, _) => unsafe {
                (l.canChannelInitialize)(raw, rx_size, 1, tx_size, 1, 0, FILTER_PASS)
            },
        };
        api.checked(ErrorKind::Initialization, "can't set the queues", code)?;
        // SAFETY: the channel is open.
        let code = unsafe { (api.canChannelActivate)(raw, 1) };
        api.checked(ErrorKind::Initialization, "can't use the queues", code)
    }

    /// `false` means that another program did it already.
    fn control(&self, control: &Control, mode: u8, features: u32) -> Result<bool> {
        let raw = control.raw;
        let code = match self {
            // SAFETY: the controller is open.
            Self::Classic(l, [btr0, btr1]) => unsafe {
                (l.canControlInitialize)(raw, mode, *btr0, *btr1)
            },
            Self::Fd(l, [nominal, data]) => {
                let extended_mode = flags(&[
                    (features & FEATURE_FD_LENGTH != 0, MODE_FD_LENGTH),
                    (features & FEATURE_FD_BITRATE != 0, MODE_FD_BITRATE),
                ]);
                let pass = FILTER_PASS;
                // SAFETY: as above, and the timings are only read.
                unsafe {
                    (l.canControlInitialize)(
                        raw,
                        mode,
                        extended_mode,
                        pass,
                        pass,
                        0,
                        0,
                        nominal,
                        data,
                    )
                }
            }
        };
        if code == ACCESS_DENIED {
            return Ok(false);
        }
        let doing = "can't set the bitrate";
        control
            .api
            .checked(ErrorKind::Initialization, doing, code)?;
        Ok(true)
    }
}

fn find(api: &Api, hardware_id: Option<&str>) -> Result<DeviceInfo> {
    let mut devices = api.devices()?.into_iter();
    let found = devices.find(|d| hardware_id.is_none_or(|id| d.hardware_id() == id));
    found.ok_or_else(|| {
        let message = match hardware_id {
            Some(id) => format!("there is no Ixxat adapter with the hardware ID {id}"),
            None => "there is no Ixxat adapter, or other programs use them all".to_owned(),
        };
        Error::new(ErrorKind::Initialization, message)
    })
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let mut basics = Basics::new(config, &mut options)?;
    let hardware_id = options.string("unique_hardware_id");
    let extended = options.bool("extended")?.unwrap_or(true);
    let mut size = |name: &'static str, default| match options.int(name)?.unwrap_or(default) {
        0 => Err(Error::new(
            ErrorKind::InvalidInput,
            format!("`{name}` must be at least 1"),
        )),
        size => Ok(size),
    };
    let rx_size: u16 = size("rx_fifo_size", RX_QUEUE)?;
    let tx_size: u16 = size("tx_fifo_size", TX_QUEUE)?;
    let fd_timings = timings(&basics, &mut options)?;
    options.finish();
    let text = match config.channel.trim() {
        "" => "0",
        channel => channel,
    };
    let number = text.parse().map_err(|_| {
        let message = format!("`{text}` is not a channel of an Ixxat adapter; use a number");
        Error::new(ErrorKind::InvalidInput, message)
    })?;

    let library = basics.library.as_deref();
    let (setup, api) = if basics.fd {
        basics.data_bitrate = Some(fd_timings[1].bitrate);
        let library = Fd::load(library)?;
        let api = Api::new(library.library.path())?;
        (Setup::Fd(library, fd_timings), api)
    } else {
        let (registers, bitrate) = registers(&basics)?;
        basics.bitrate = bitrate;
        let library = Classic::load(library)?;
        let api = Api::new(library.library.path())?;
        (Setup::Classic(library, registers), api)
    };
    let hardware = find(api, hardware_id.as_deref().map(str::trim))?;
    let device = Device::open(api, &hardware)?;
    let channel = device.channel(number)?;
    setup.channel(&channel, rx_size, tx_size)?;

    let mut raw = null_mut();
    // SAFETY: the adapter is open, and there is room for the handle.
    let code = unsafe { (api.canControlOpen)(device.raw, number, &raw mut raw) };
    let doing = "can't open the CAN controller";
    api.checked(ErrorKind::Initialization, doing, code)?;
    let control = Control { api, raw };
    let abilities = control.abilities(basics.fd)?;
    let can = |feature| abilities.features & feature != 0;
    if basics.fd && !can(FEATURE_FD_LENGTH) {
        let message = format!("{} has no CAN FD", hardware.describe());
        return Err(Error::new(ErrorKind::Unsupported, message));
    }
    if basics.listen_only && !can(FEATURE_LISTEN_ONLY) {
        let message = format!("{} has no listen-only mode", hardware.describe());
        return Err(Error::new(ErrorKind::Unsupported, message));
    }
    let mode = flags(&[
        // Some controllers can only have one of them.
        (!extended || can(FEATURE_BOTH_IDS), MODE_STANDARD),
        (extended, MODE_EXTENDED),
        (can(FEATURE_ERRORS), MODE_ERRORS),
        (basics.listen_only, MODE_LISTEN_ONLY),
    ]);
    if !setup.control(&control, mode, abilities.features)? {
        if basics.listen_only {
            return Err(cannot_listen("another program set up the channel"));
        }
        log::warn!("ixxat: another program set up channel {number}, so its bitrate is used");
    }
    control.start(true)?;

    let mut capabilities =
        Capabilities::HARDWARE_TIMESTAMPS | Capabilities::OWN_MESSAGES | Capabilities::CONFIGURE;
    capabilities.set(Capabilities::LISTEN_ONLY, can(FEATURE_LISTEN_ONLY));
    capabilities.set(Capabilities::ERROR_FRAMES, can(FEATURE_ERRORS));
    capabilities.set(Capabilities::PERIODIC, can(FEATURE_SCHEDULER));
    let mut info = basics.info("ixxat", text, capabilities);
    info.device = Some(hardware.describe());
    let wrap = nanos(1 << 32, abilities.timestamps);
    let driver = Ixxat {
        scheduler: Mutex::default(),
        channel,
        control,
        device: Arc::new(device),
        number,
        fd: basics.fd,
        own_messages: basics.own_messages,
        abilities,
        clock: Mutex::new(DeviceClock::new(1, wrap.max(1))),
    };
    Ok(Box::new(DriverBus::new(info, basics.listen_only, driver)))
}

impl Ixxat {
    fn message(&self, raw: &RawMessage) -> Result<Reading> {
        let [kind, second, third, _] = raw.info;
        let ticks = nanos(raw.time.into(), self.abilities.timestamps);
        let time = lock(&self.clock).time(ticks, Timestamp::now());
        let direction = if kind == DATA && third & OWN != 0 {
            Direction::Tx
        } else {
            Direction::Rx
        };
        let lost = matches!(kind, DATA | ERROR) && third & OVERRUN != 0;
        let frame: Frame = match kind {
            DATA => {
                let fd = second & FD != 0;
                let dlc = third & 15;
                RawFrame {
                    id: raw.id,
                    extended: third & EXTENDED != 0,
                    remote: third & REMOTE != 0,
                    fd,
                    brs: second & BRS != 0,
                    esi: second & ESI != 0,
                    len: if fd {
                        dlc_to_len(dlc).unwrap_or(0)
                    } else {
                        dlc.into()
                    },
                    data: &raw.data,
                }
                .build()?
            }
            ERROR => violation(match raw.data[0] {
                1 => ProtocolViolation::Stuff,
                2 => ProtocolViolation::Form,
                3 => ProtocolViolation::Ack,
                4 => ProtocolViolation::Bit,
                6 => ProtocolViolation::Crc,
                _ => ProtocolViolation::Unspecified,
            })
            .into(),
            STATUS => status_frame(raw.data[0]).into(),
            // The controller started or stopped, or the counter for the time is full.
            _ => return Ok(Reading::Skip),
        };
        let message = Message::new(frame, time).with_direction(direction);
        Ok(if lost {
            Reading::AfterLoss(message)
        } else {
            Reading::Message(message)
        })
    }

    /// The scheduler, opened when it is first needed. `None` if another program has it.
    fn scheduler(&self) -> Result<Option<Arc<Cyclic>>> {
        let mut scheduler = lock(&self.scheduler);
        if scheduler.is_none() {
            let (api, mut raw) = (self.device.api, null_mut());
            // SAFETY: the adapter is open, and there is room for the handle.
            let code =
                unsafe { (api.canSchedulerOpen)(self.device.raw, self.number, &raw mut raw) };
            if code == ACCESS_DENIED {
                log::debug!("ixxat: another program uses the scheduler");
                return Ok(None);
            }
            let doing = "can't open the scheduler";
            api.checked(ErrorKind::Operation, doing, code)?;
            let opened = Scheduler { api, raw };
            // SAFETY: the scheduler is open.
            let code = unsafe { (api.canSchedulerActivate)(raw, 1) };
            api.checked(ErrorKind::Operation, "can't start the scheduler", code)?;
            *scheduler = Some(Arc::new(Cyclic {
                scheduler: opened,
                _device: Arc::clone(&self.device),
            }));
        }
        Ok(scheduler.clone())
    }
}

/// The error frame for a status message.
fn status_frame(status: u8) -> ErrorFrame {
    let has = |bit| u32::from(status) & bit != 0;
    if has(STATUS_BUS_OFF) {
        new_state(ControllerState::BusOff)
    } else if has(STATUS_WARNING) {
        new_state(ControllerState::Warning)
    } else if has(STATUS_OVERRUN) {
        ErrorFrame::new(ErrorClass::CONTROLLER)
    } else {
        new_state(ControllerState::Active)
    }
}

impl Driver for Ixxat {
    const TELLS_LOSSES: bool = true;

    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let message = RawMessage {
            id: frame.id,
            info: information(frame, self.own_messages),
            data: frame.data,
            ..NOTHING
        };
        let mut buffer = Buffer::new(self.fd, message);
        let api = self.channel.api;
        // SAFETY: the channel is open, and this is the struct of the library in use.
        let code = unsafe { (api.canChannelPostMessage)(self.channel.raw, buffer.pointer()) };
        if code == TX_FULL {
            return Ok(false);
        }
        api.checked(ErrorKind::Operation, "can't send", code)?;
        Ok(true)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut buffer = Buffer::new(self.fd, NOTHING);
        let (api, raw) = (self.channel.api, self.channel.raw);
        let code = if wait.is_zero() {
            // SAFETY: the channel is open, and there is room for the library's struct.
            unsafe { (api.canChannelPeekMessage)(raw, buffer.pointer()) }
        } else {
            let millis = u32::try_from(wait.as_micros().div_ceil(1000)).unwrap_or(1000);
            // SAFETY: as above.
            unsafe { (api.canChannelReadMessage)(raw, millis, buffer.pointer()) }
        };
        if matches!(code, TIMEOUT | RX_EMPTY) {
            return Ok(Reading::Empty);
        }
        api.checked(ErrorKind::Operation, "can't receive", code)?;
        self.message(&buffer.message())
    }

    fn state(&self) -> Result<BusState> {
        let mut classic = ClassicStatus::default();
        let mut long = RawStatus::default();
        let to = if self.fd {
            (&raw mut long).cast()
        } else {
            (&raw mut classic).cast()
        };
        let api = self.control.api;
        // SAFETY: the controller is open, and there is room for what this library has.
        let code = unsafe { (api.canControlGetStatus)(self.control.raw, to) };
        api.checked(ErrorKind::Operation, "can't read the status", code)?;
        let status = if self.fd { long.status } else { classic.status };
        Ok(if status & STATUS_BUS_OFF != 0 {
            BusState::BusOff
        } else if status & STATUS_WARNING != 0 {
            BusState::Warning
        } else {
            BusState::Active
        })
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        if state != BusState::Active {
            let message = "an open Ixxat channel can only be made active";
            return Err(Error::new(ErrorKind::Unsupported, message));
        }
        if self.control.start(false)? && self.control.start(true)? {
            return Ok(());
        }
        let message = "another program set up the channel, so only that one can start it again";
        Err(Error::new(ErrorKind::Operation, message))
    }

    fn periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        let [frame] = frames else {
            return Ok(None);
        };
        // The library doesn't say whether own messages work here, so then a thread sends.
        if self.own_messages || self.abilities.features & FEATURE_SCHEDULER == 0 {
            return Ok(None);
        }
        let Some((ticks, count)) = self.abilities.schedule(period, duration) else {
            return Ok(None);
        };
        let Some(cyclic) = self.scheduler()? else {
            return Ok(None);
        };
        let index = cyclic.add(frame, ticks, count)?;
        Ok(Some(Box::new(Task {
            cyclic: Arc::downgrade(&cyclic),
            index,
            ticks,
            period,
            protocol: frame.protocol(),
            end: duration.and_then(|d| Instant::now().checked_add(d)),
            stopped: false,
        })))
    }
}

impl Abilities {
    /// The period in ticks, and how many frames; 0 for no end. `None` if the scheduler can't
    /// do it.
    fn schedule(&self, period: Duration, duration: Option<Duration>) -> Option<(u16, u16)> {
        let (clock, divisor) = self.cyclic;
        let per_tick = u128::from(divisor.max(1)) * 1_000_000_000;
        let ticks = (period.as_nanos() * u128::from(clock) + per_tick / 2) / per_tick;
        let ticks = u16::try_from(ticks).ok()?;
        if ticks == 0 || u32::from(ticks) > self.cyclic_max_ticks {
            return None;
        }
        Some((ticks, frame_count(period, duration)?))
    }
}

/// One frame at the start of each period that begins within the duration; 0 for no end.
fn frame_count(period: Duration, duration: Option<Duration>) -> Option<u16> {
    let Some(duration) = duration else {
        return Some(0);
    };
    let count = duration.as_nanos().div_ceil(period.as_nanos().max(1));
    u16::try_from(count.max(1)).ok()
}

impl Drop for Ixxat {
    fn drop(&mut self) {
        // Has to stop before the channel does.
        lock(&self.scheduler).take();
        // Refused if another program set it up, which then goes on.
        if matches!(self.control.start(false), Ok(true)) {
            // SAFETY: the controller is still open.
            unsafe { (self.control.api.canControlReset)(self.control.raw) };
        }
    }
}

/// The open scheduler. It closes before the adapter, whichever is dropped first.
struct Cyclic {
    scheduler: Scheduler,
    _device: Arc<Device>,
}

impl Cyclic {
    /// Adds a frame to the list and starts it.
    fn add(&self, frame: &Frame, ticks: u16, count: u16) -> Result<u32> {
        let frame = Outgoing::new(frame);
        let message = CyclicMessage {
            ticks,
            increment_mode: 0,
            increment_index: 0,
            id: frame.id,
            info: information(&frame, false),
            data: frame.data,
        };
        let Scheduler { api, raw } = self.scheduler;
        let mut index = 0;
        // SAFETY: the scheduler is open, and the struct starts with that of either library.
        let code = unsafe {
            (api.canSchedulerAddMessage)(raw, (&raw const message).cast(), &raw mut index)
        };
        let doing = "can't add a periodic frame";
        api.checked(ErrorKind::Operation, doing, code)?;
        // SAFETY: the scheduler is open.
        let code = unsafe { (api.canSchedulerStartMessage)(raw, index, count) };
        let started = api.checked(ErrorKind::Operation, "can't start a periodic frame", code);
        if started.is_err() {
            // The first error is the one to report.
            let _ = self.remove(index);
        }
        started.map(|()| index)
    }

    /// Stops a frame, and takes it off the list.
    fn remove(&self, index: u32) -> Result<()> {
        let Scheduler { api, raw } = self.scheduler;
        // SAFETY: the scheduler is open.
        let code = unsafe { (api.canSchedulerRemMessage)(raw, index) };
        api.checked(ErrorKind::Operation, "can't stop a periodic frame", code)
    }
}

/// A frame that the adapter sends.
struct Task {
    /// Gone once the bus is closed.
    cyclic: Weak<Cyclic>,
    index: u32,
    ticks: u16,
    period: Duration,
    protocol: Protocol,
    end: Option<Instant>,
    stopped: bool,
}

impl CyclicTask for Task {
    fn update(&mut self, frames: &[Frame]) -> Result<()> {
        let cyclic = self.cyclic.upgrade().filter(|_| self.is_running());
        let Some(cyclic) = cyclic else {
            return Err(Error::new(ErrorKind::Closed, "the periodic task has ended"));
        };
        let frame = match frames {
            [frame] if frame.protocol() == self.protocol => frame,
            _ => {
                return Err(Error::new(
                    ErrorKind::InvalidInput,
                    "an update needs as many frames as before, of the same protocols",
                ));
            }
        };
        let left = self
            .end
            .map(|end| end.saturating_duration_since(Instant::now()));
        let count = frame_count(self.period, left).unwrap_or(u16::MAX);
        // The old one goes on if there is a problem with the new one.
        let index = cyclic.add(frame, self.ticks, count)?;
        let old = std::mem::replace(&mut self.index, index);
        cyclic.remove(old)
    }

    fn stop(&mut self) -> Result<()> {
        if std::mem::replace(&mut self.stopped, true) {
            return Ok(());
        }
        self.cyclic
            .upgrade()
            .map_or(Ok(()), |cyclic| cyclic.remove(self.index))
    }

    fn is_running(&self) -> bool {
        !self.stopped
            && self.cyclic.strong_count() > 0
            && self.end.is_none_or(|end| Instant::now() < end)
    }
}

impl Drop for Task {
    fn drop(&mut self) {
        if let Err(e) = self.stop() {
            log::error!("ixxat: {e}");
        }
    }
}

/// The channels of the adapters that no program has for itself.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let api = Api::new(Classic::load(None)?.library.path())?;
    let mut detected = Vec::new();
    for hardware in api.devices()? {
        let device = match Device::open(api, &hardware) {
            Ok(device) => device,
            Err(e) => {
                log::debug!("ixxat: {e}");
                continue;
            }
        };
        let channels = (0..MAX_CHANNELS).take_while(|n| device.channel(*n).is_ok());
        detected.extend(channels.map(|channel| {
            let config = BusConfig::new("ixxat", channel.to_string())
                .with_extra("unique_hardware_id", hardware.hardware_id());
            Detected::new(
                config,
                format!("{}, channel {channel}", hardware.describe()),
            )
        }));
    }
    Ok(detected)
}

/// The library.
pub(crate) fn check() -> Result<String> {
    let library = Classic::load(None)?;
    Ok(detect::library(library.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;
    use crate::BitTiming;

    /// As python-can declares them, except for the timings in `CANLINESTATUS2`, which it
    /// has as single bytes.
    #[test]
    fn layout() {
        assert_eq!(size_of::<DeviceInfo>(), 304);
        assert_eq!(offset_of!(DeviceInfo, hardware_id), 32);
        assert_eq!(offset_of!(DeviceInfo, description), 48);
        assert_eq!(offset_of!(DeviceInfo, release), 302);
        assert_eq!(size_of::<ClassicMessage>(), 20);
        assert_eq!(offset_of!(ClassicMessage, data), 12);
        assert_eq!(size_of::<RawMessage>(), 80);
        assert_eq!(offset_of!(RawMessage, id), 8);
        assert_eq!(offset_of!(RawMessage, data), 16);
        assert_eq!(size_of::<CyclicMessage>(), 76);
        assert_eq!(offset_of!(CyclicMessage, id), 4);
        assert_eq!(offset_of!(CyclicMessage, data), 12);
        assert_eq!(size_of::<BitRate>(), 16);
        assert_eq!(size_of::<ClassicCapabilities>(), 32);
        assert_eq!(offset_of!(ClassicCapabilities, cyclic_divisor), 16);
        assert_eq!(size_of::<RawCapabilities>(), 108);
        assert_eq!(offset_of!(RawCapabilities, timestamp_clock), 76);
        assert_eq!(offset_of!(RawCapabilities, cyclic_max_ticks), 92);
        assert_eq!(size_of::<ClassicStatus>(), 8);
        assert_eq!(size_of::<RawStatus>(), 40);
        assert_eq!(offset_of!(RawStatus, status), 36);
    }

    #[test]
    fn registers_are_for_the_bitrates() {
        for (bitrate, registers) in BITRATES {
            let [btr0, btr1] = registers.to_be_bytes();
            let timing = BitTiming::from_registers(CLOCK, btr0, btr1).unwrap();
            // Those for 667 and 800 kbit/s are the nearest that there are.
            let off = timing.bitrate().abs_diff(*bitrate);
            assert!(off <= bitrate / 50, "{bitrate}: {}", timing.bitrate());
        }
    }

    #[test]
    fn schedules() {
        let abilities = Abilities {
            features: 0,
            timestamps: (0, 0),
            // A tick of 500 µs.
            cyclic: (8_000_000, 4_000),
            cyclic_max_ticks: 60_000,
        };
        let ms = Duration::from_millis;
        assert_eq!(abilities.schedule(ms(10), None), Some((20, 0)));
        assert_eq!(abilities.schedule(ms(10), Some(ms(25))), Some((20, 3)));
        assert_eq!(abilities.schedule(ms(10), Some(ms(1))), Some((20, 1)));
        assert_eq!(abilities.schedule(ms(31_000), None), None);
        assert_eq!(abilities.schedule(Duration::from_micros(100), None), None);
        assert_eq!(abilities.schedule(ms(1), Some(ms(100_000))), None);
    }

    #[test]
    fn ticks_that_are_not_whole_nanoseconds() {
        assert_eq!(nanos(3, (3_000_000, 1)), 1_000);
        assert_eq!(nanos(1 << 32, (80_000_000, 80)), (1 << 32) * 1_000);
        assert_eq!(nanos(1, (0, 0)), 0);
    }
}
