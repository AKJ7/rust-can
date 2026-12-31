//! Kvaser adapters on macOS, through [MacCAN's driver] (`libUVCANKVL.dylib`).
//!
//! Kvaser has no CANlib for macOS. `MacCAN`'s driver works without one, and supports the Leaf
//! Light v2, the Leaf Pro HS v2 and the U100P. The Leaf v3 needs the patch
//! `tools/maccan-leaf-v3.patch` of [CANExplorer], whose `packaging/maccan.py` builds the
//! library with it. Of an adapter with several channels, the driver only has the first.
//!
//! The interface name is `kvaser_mac`, and the channel is the number of the adapter, `0`
//! (the default) to `7`. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `listen_only` | false | don't take part in the bus, not even with acknowledgements |
//! | `library` | | the path of the library; else `RUST_CAN_KVASER_MAC_LIBRARY` |
//!
//! Without a path, the library is looked for next to the program, then in
//! `/usr/local/lib` and `/opt/homebrew/lib`.
//!
//! - **Bitrates** default to 500 kbit/s, and to 2 Mbit/s for the data of CAN FD.
//! - **Times** are the adapter's. Its clock is compared with the computer's when the first
//!   message is received.
//! - **Lost messages** and an adapter that was unplugged are noticed within half a second, as
//!   the driver only tells when it is asked.
//!
//! Ported from `CANExplorer`'s `kvaser_mac`, with these differences:
//!
//! - Lost messages are an error of `recv`, not only logged.
//! - The state of the controller can be read.
//! - Exact bit timings can be set.
//!
//! [MacCAN's driver]: https://github.com/mac-can/KvaserCAN-Library
//! [CANExplorer]: https://github.com/AKJ7/CANExplorer
#![allow(unsafe_code)]

use std::collections::VecDeque;
use std::env;
use std::ffi::{c_int, c_long, c_void};
use std::path::PathBuf;
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant};

use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{
    Basics, Clock, Driver, DriverBus, Outgoing, RawFrame, Reading, classic_timing, fd_timing,
    flags, lock, messages_lost, wall_clock,
};
use crate::{
    Bus, BusConfig, BusState, Capabilities, Direction, Error, ErrorClass, ErrorFrame, ErrorKind,
    Frame, Message, Options, Result, Timing,
};

const CHANNELS: std::ops::Range<i32> = 0..8;
const DEFAULT_DATA_BITRATE: u32 = 2_000_000;

const MODE_MONITOR: u8 = 0x01;
const MODE_ERROR_FRAMES: u8 = 0x02;
const MODE_BRS: u8 = 0x40;
const MODE_FD: u8 = 0x80;

const EXTENDED: u8 = 0x01;
const REMOTE: u8 = 0x02;
const FD: u8 = 0x04;
const BRS: u8 = 0x08;
const ESI: u8 = 0x10;
/// Not a frame, but news of the controller.
const STATUS: u8 = 0x80;

const STATUS_WARNING: u8 = 0x20;
const STATUS_BUS_OFF: u8 = 0x40;

const PROPERTY_CAN_CLOCK: u16 = 23;
const PROPERTY_RX_OVERFLOWS: u16 = 29;

const OFFLINE: c_int = -9;
const MESSAGE_LOST: c_int = -10;
const TX_BUSY: c_int = -20;
const RX_EMPTY: c_int = -30;
const QUEUE_OVERRUN: c_int = -40;
const TIMEOUT: c_int = -50;
const INVALID_HANDLE: c_int = -92;
const NOT_INITIALIZED: c_int = -95;
const IN_USE: c_int = -96;
const NO_LIBRARY: c_int = -97;
const FATAL: c_int = -99;

/// What `can_test` finds. Less is no adapter.
const PRESENT: c_int = 0;
const OCCUPIED: c_int = 1;

/// The bitrates the driver has a timing for; the index is 0 for the first, -1 for the next, …
const PRESETS: [u32; 9] = [
    1_000_000, 800_000, 500_000, 250_000, 125_000, 100_000, 50_000, 20_000, 10_000,
];

/// As below.
const LIBRARY: &str = "libUVCANKVL.dylib";
const LIBRARY_VARIABLE: &str = "RUST_CAN_KVASER_MAC_LIBRARY";

/// The longest wait in the driver, so that closing the bus is never held up.
const READ_SLICE: Duration = Duration::from_millis(10);
/// How often to ask for what reading doesn't tell: lost messages, and whether the adapter is
/// still there.
const HEALTH_CHECK: Duration = Duration::from_millis(500);

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Nominal {
    brp: u16,
    tseg1: u16,
    tseg2: u16,
    sjw: u16,
    samples: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Data {
    brp: u16,
    tseg1: u16,
    tseg2: u16,
    sjw: u16,
}

/// A union in C: with a clock of zero or less, that is the index of a preset instead.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Bitrate {
    clock: i32,
    nominal: Nominal,
    data: Data,
}

#[repr(C)]
struct RawMessage {
    id: u32,
    flags: u8,
    dlc: u8,
    data: [u8; 64],
    seconds: c_long,
    nanoseconds: c_long,
}

crate::vendor_library! {
    struct Api("MacCAN's Kvaser driver") {
        env: "RUST_CAN_KVASER_MAC_LIBRARY",
        names: ["libUVCANKVL.dylib"],
        locations: ["/usr/local/lib", "/opt/homebrew/lib"],
        abi: "system",
        required {
            fn can_test(channel: i32, mode: u8, param: *const c_void, result: *mut c_int) -> c_int;
            fn can_init(channel: i32, mode: u8, param: *const c_void) -> c_int;
            fn can_start(handle: c_int, bitrate: *const Bitrate) -> c_int;
            fn can_read(handle: c_int, message: *mut RawMessage, millis: u16) -> c_int;
            fn can_write(handle: c_int, message: *const RawMessage, millis: u16) -> c_int;
            fn can_status(handle: c_int, status: *mut u8) -> c_int;
            fn can_property(handle: c_int, item: u16, value: *mut c_void, size: u32) -> c_int;
            fn can_exit(handle: c_int) -> c_int;
        }
    }
}

/// Held while channels are opened, closed and looked for.
static CHANNEL_LIST: Mutex<()> = Mutex::new(());

/// The copy an application brings along.
fn next_to_the_program() -> Option<PathBuf> {
    static FOUND: OnceLock<Option<PathBuf>> = OnceLock::new();
    let find = || {
        let path = env::current_exe().ok()?.with_file_name(LIBRARY);
        path.is_file().then_some(path)
    };
    FOUND.get_or_init(find).clone()
}

fn load(option: Option<PathBuf>) -> Result<&'static Api> {
    let chosen = env::var_os(LIBRARY_VARIABLE).is_some_and(|v| !v.is_empty());
    let path = option.or_else(|| next_to_the_program().filter(|_| !chosen));
    Api::load(path.as_deref())
}

fn failed(kind: ErrorKind, doing: &str, code: c_int) -> Error {
    let why = match code {
        -1 => "bus-off",
        -2 => "error warning",
        -3 => "bus error",
        OFFLINE => "the channel is not started",
        MESSAGE_LOST => "a message was lost",
        TX_BUSY => "the transmit queue is full",
        RX_EMPTY => "the receive queue is empty",
        QUEUE_OVERRUN => "the receive queue was full",
        TIMEOUT => "timeout",
        -90 => "the USB device can't be used",
        -91 => "invalid bitrate",
        INVALID_HANDLE => "invalid handle",
        -93 => "invalid parameter, or a mode the adapter doesn't have",
        NOT_INITIALIZED => "the driver is not initialized, or there is no adapter",
        IN_USE => "the channel is in use",
        NO_LIBRARY => "wrong library",
        -98 => "not supported",
        FATAL => "the driver failed",
        _ => "unknown error",
    };
    Error::new(kind, format!("{doing}: {why}")).with_code(code.into())
}

fn operation(doing: &str, code: c_int) -> Error {
    let kind = match code {
        OFFLINE | INVALID_HANDLE | NOT_INITIALIZED => ErrorKind::Closed,
        _ => ErrorKind::Operation,
    };
    failed(kind, doing, code)
}

/// An open channel.
struct Handle {
    api: &'static Api,
    number: c_int,
}

impl Handle {
    fn property<T: Default>(&self, item: u16) -> std::result::Result<T, c_int> {
        let mut value = T::default();
        let size = u32::try_from(size_of::<T>()).unwrap_or(0);
        // SAFETY: the channel is open, and there is room for a value of that size.
        let code = unsafe {
            (self.api.can_property)(self.number, item, (&raw mut value).cast::<c_void>(), size)
        };
        if code < 0 { Err(code) } else { Ok(value) }
    }
}

impl Drop for Handle {
    fn drop(&mut self) {
        let _guard = lock(&CHANNEL_LIST);
        // SAFETY: the handle is not used again.
        let code = unsafe { (self.api.can_exit)(self.number) };
        if code < 0 {
            // Such as of an adapter that was unplugged.
            log::debug!("kvaser_mac: {}", operation("can't close the channel", code));
        }
    }
}

/// Looks for an adapter.
fn test(api: &Api, channel: i32) -> std::result::Result<c_int, c_int> {
    let mut found = -1;
    // SAFETY: the parameter may be null, and there is room for the result.
    let code = unsafe { (api.can_test)(channel, 0, std::ptr::null(), &raw mut found) };
    if code < 0 { Err(code) } else { Ok(found) }
}

struct KvaserMac {
    handle: Handle,
    channel: i32,
    own_messages: bool,
    /// Sent, and not yet received by the program.
    own: Mutex<VecDeque<Message>>,
    receiving: Mutex<Receiving>,
}

struct Receiving {
    clock: Option<Clock>,
    /// How many the driver said it lost.
    lost: u64,
    next_check: Instant,
}

/// The classic timing closest to a bitrate, and then to sampling at 80 %.
///
/// `BitTiming` doesn't search beyond a prescaler of 32, which is too little for low
/// bitrates at 80 MHz. The driver takes up to 1024.
fn slow_timing(clock: u32, bitrate: u32) -> Option<Nominal> {
    let (clock, bitrate) = (u64::from(clock), u64::from(bitrate));
    let candidates = (8..=25_u64).filter_map(|quanta| {
        let brp = (clock + bitrate * quanta / 2) / (bitrate * quanta);
        if !(1..=1024).contains(&brp) {
            return None;
        }
        // Compared exactly, multiplied by the length of a bit.
        let bit = brp * quanta;
        let error = clock.abs_diff(bitrate * bit);
        if error * 256 > bitrate * bit {
            return None;
        }
        let tseg1 = ((4 * quanta + 2) / 5 - 1).min(16);
        let tseg2 = quanta - 1 - tseg1;
        let sampled = ((1 + tseg1) * 1000 / quanta).abs_diff(800);
        let error = error * 1_000_000_000 / bit;
        (tseg2 <= 8).then_some((error, sampled, brp, tseg1, tseg2))
    });
    let (_, _, brp, tseg1, tseg2) = candidates.min()?;
    let short = |value: u64| u16::try_from(value).unwrap_or(0);
    Some(Nominal {
        brp: short(brp),
        tseg1: short(tseg1),
        tseg2: short(tseg2),
        sjw: short(tseg2.min(4)),
        samples: 0,
    })
}

fn bitrate(basics: &mut Basics, handle: &Handle) -> Result<Bitrate> {
    if !basics.fd && basics.timing.is_none() {
        if let Some(index) = PRESETS.iter().position(|b| *b == basics.bitrate) {
            return Ok(Bitrate {
                clock: -i32::try_from(index).unwrap_or(0),
                ..Bitrate::default()
            });
        }
    }
    let clock: i32 = handle.property(PROPERTY_CAN_CLOCK).map_err(|code| {
        let doing = "can't read the clock of the controller";
        failed(ErrorKind::Initialization, doing, code)
    })?;
    let hertz = u32::try_from(clock).ok().filter(|c| *c > 0);
    let hertz = hertz.ok_or_else(|| {
        let message = format!("the controller can't have a clock of {clock} Hz");
        Error::new(ErrorKind::Initialization, message)
    })?;
    // `BitTiming` made sure that all of these are small.
    let short = |value: u32| u16::try_from(value).unwrap_or(u16::MAX);
    if basics.fd {
        let timing = match &basics.timing {
            Some(Timing::Fd(t)) => Some(t),
            _ => None,
        };
        let data = basics.data_bitrate.unwrap_or(DEFAULT_DATA_BITRATE);
        let t = fd_timing(timing, basics.bitrate, data, &[hertz])?;
        basics.data_bitrate = Some(t.data_bitrate());
        return Ok(Bitrate {
            clock,
            nominal: Nominal {
                brp: short(t.nominal().brp),
                tseg1: short(t.nominal().tseg1),
                tseg2: short(t.nominal().tseg2),
                sjw: short(t.nominal().sjw),
                samples: 0,
            },
            data: Data {
                brp: short(t.data().brp),
                tseg1: short(t.data().tseg1),
                tseg2: short(t.data().tseg2),
                sjw: short(t.data().sjw),
            },
        });
    }
    let nominal = if let Some(Timing::Classic(timing)) = &basics.timing {
        let t = classic_timing(Some(timing), basics.bitrate, hertz)?;
        Nominal {
            brp: short(t.brp()),
            tseg1: short(t.tseg1()),
            tseg2: short(t.tseg2()),
            sjw: short(t.sjw()),
            samples: u8::from(t.samples() == crate::Samples::Three),
        }
    } else {
        slow_timing(hertz, basics.bitrate).ok_or_else(|| {
            let message = format!("the adapter can't do {} bit/s", basics.bitrate);
            Error::new(ErrorKind::InvalidInput, message)
        })?
    };
    Ok(Bitrate {
        clock,
        nominal,
        data: Data::default(),
    })
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let mut basics = Basics::new(config, &mut options)?;
    options.finish();
    let name = match config.channel.trim() {
        "" => "0",
        name => name,
    };
    let channel = name.parse().ok().filter(|c| CHANNELS.contains(c));
    let channel = channel.ok_or_else(|| {
        let message = format!("`{name}` is not the number of a Kvaser adapter, 0 to 7");
        Error::new(ErrorKind::InvalidInput, message)
    })?;
    if basics.bitrate == 0 || basics.bitrate > 1_000_000 {
        let message = format!("the adapter can't do {} bit/s", basics.bitrate);
        return Err(Error::new(ErrorKind::InvalidInput, message));
    }
    let api = load(basics.library.take())?;
    let mode = MODE_ERROR_FRAMES
        | flags(&[
            (basics.listen_only, MODE_MONITOR),
            (basics.fd, MODE_FD | MODE_BRS),
        ]);
    let guard = lock(&CHANNEL_LIST);
    // SAFETY: the parameter may be null.
    let number = unsafe { (api.can_init)(channel, mode, std::ptr::null()) };
    drop(guard);
    if number < 0 {
        let doing = format!("can't open Kvaser adapter {channel}");
        return Err(failed(ErrorKind::Initialization, &doing, number));
    }
    let handle = Handle { api, number };
    let bitrate = bitrate(&mut basics, &handle)?;
    // SAFETY: the channel is open, and the bitrate is only read.
    let code = unsafe { (api.can_start)(number, &raw const bitrate) };
    if code < 0 {
        let doing = format!("can't start Kvaser adapter {channel}");
        return Err(failed(ErrorKind::Initialization, &doing, code));
    }

    let mut capabilities = Capabilities::CONFIGURE | Capabilities::ERROR_FRAMES;
    capabilities |= Capabilities::LISTEN_ONLY;
    let mut info = basics.info("kvaser_mac", name, capabilities);
    info.device = Some(format!("Kvaser adapter {channel}"));
    let driver = KvaserMac {
        // What was lost before doesn't matter to this bus.
        receiving: Mutex::new(Receiving {
            clock: None,
            lost: handle.property(PROPERTY_RX_OVERFLOWS).unwrap_or(0),
            next_check: Instant::now(),
        }),
        handle,
        channel,
        own_messages: basics.own_messages,
        own: Mutex::default(),
    };
    Ok(Box::new(DriverBus::new(info, basics.listen_only, driver)))
}

/// The frame a program gave, to receive it again.
fn own_message(frame: &Outgoing) -> Result<Message> {
    let raw = RawFrame {
        id: frame.id,
        extended: frame.extended,
        remote: frame.remote,
        fd: frame.fd,
        brs: frame.brs,
        esi: frame.esi,
        len: frame.len.into(),
        data: &frame.data,
    };
    Ok(Message::now(raw.build()?).with_direction(Direction::Tx))
}

fn received(m: &RawMessage) -> Result<Frame> {
    if m.flags & STATUS != 0 {
        // What its identifier and data mean is not documented.
        return Ok(ErrorFrame::new(ErrorClass::BUS_ERROR).into());
    }
    let fd = m.flags & FD != 0;
    let len = if fd {
        crate::frame::dlc_to_len(m.dlc).unwrap_or(64)
    } else {
        // Classic CAN has 9 to 15 too, which mean 8.
        usize::from(m.dlc.min(8))
    };
    RawFrame {
        id: m.id,
        extended: m.flags & EXTENDED != 0,
        remote: m.flags & REMOTE != 0,
        fd,
        brs: m.flags & BRS != 0,
        esi: m.flags & ESI != 0,
        len,
        data: &m.data,
    }
    .build()
}

/// The adapter's time in nanoseconds.
fn stamp(m: &RawMessage) -> u64 {
    // `c_long` has 32 bits on some systems.
    #[allow(clippy::useless_conversion)]
    let part = |value: c_long| u64::try_from(i64::from(value)).unwrap_or(0);
    let seconds = part(m.seconds).saturating_mul(1_000_000_000);
    seconds.saturating_add(part(m.nanoseconds))
}

impl Driver for KvaserMac {
    const TELLS_LOSSES: bool = true;

    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let message = RawMessage {
            id: frame.id,
            flags: flags(&[
                (frame.extended, EXTENDED),
                (frame.remote, REMOTE),
                (frame.fd, FD),
                (frame.brs, BRS),
                (frame.esi, ESI),
            ]),
            dlc: frame.dlc,
            data: frame.data,
            seconds: 0,
            nanoseconds: 0,
        };
        let own = if self.own_messages {
            Some(own_message(frame)?)
        } else {
            None
        };
        // A timeout would only be one for the acknowledgement: without room, it returns at
        // once.
        // SAFETY: the channel is open, and the message is only read.
        match unsafe { (self.handle.api.can_write)(self.handle.number, &raw const message, 0) } {
            TX_BUSY => Ok(false),
            code if code < 0 => Err(operation("can't send", code)),
            _ => {
                lock(&self.own).extend(own);
                Ok(true)
            }
        }
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        if let Some(message) = lock(&self.own).pop_front() {
            return Ok(Reading::Message(message));
        }
        // Only one thread at a time gets here.
        let mut receiving = lock(&self.receiving);
        let check = Instant::now() >= receiving.next_check;
        if check {
            receiving.next_check = Instant::now() + HEALTH_CHECK;
            if let Ok(lost) = self.handle.property(PROPERTY_RX_OVERFLOWS) {
                if lost > std::mem::replace(&mut receiving.lost, lost) {
                    return Ok(Reading::Lost(messages_lost()));
                }
            }
        }
        let mut m = RawMessage {
            id: 0,
            flags: 0,
            dlc: 0,
            data: [0; 64],
            seconds: 0,
            nanoseconds: 0,
        };
        let millis = wait.min(READ_SLICE).as_micros().div_ceil(1000);
        let millis = u16::try_from(millis).unwrap_or(0);
        // SAFETY: the channel is open, and there is room for a message.
        match unsafe { (self.handle.api.can_read)(self.handle.number, &raw mut m, millis) } {
            RX_EMPTY | TIMEOUT => {}
            // The channel still works.
            QUEUE_OVERRUN | MESSAGE_LOST => return Ok(Reading::Lost(messages_lost())),
            code if code < 0 => return Err(operation("can't receive", code)),
            _ => {
                let stamp = stamp(&m);
                let clock = receiving
                    .clock
                    .get_or_insert_with(|| Clock::new(wall_clock(), stamp));
                return Ok(match received(&m) {
                    Ok(frame) => Reading::Message(Message::new(frame, clock.timestamp(stamp))),
                    Err(e) => {
                        log::debug!("kvaser_mac: {e}");
                        Reading::Skip
                    }
                });
            }
        }
        // The driver says that this channel is in use, by this bus. If not, the adapter is
        // gone, or was plugged in again, which doesn't bring this channel back.
        if check && test(self.handle.api, self.channel).is_ok_and(|found| found != OCCUPIED) {
            let message = format!("Kvaser adapter {} was unplugged", self.channel);
            return Err(Error::new(ErrorKind::Closed, message));
        }
        Ok(Reading::Empty)
    }

    fn state(&self) -> Result<BusState> {
        let mut status = 0;
        // SAFETY: the channel is open, and there is room for the status.
        let code = unsafe { (self.handle.api.can_status)(self.handle.number, &raw mut status) };
        if code < 0 {
            return Err(operation("can't read the state", code));
        }
        Ok(if status & STATUS_BUS_OFF != 0 {
            BusState::BusOff
        } else if status & STATUS_WARNING != 0 {
            BusState::Warning
        } else {
            BusState::Active
        })
    }
}

/// The adapters the driver sees.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let api = load(None)?;
    let _guard = lock(&CHANNEL_LIST);
    let mut detected = Vec::new();
    for channel in CHANNELS {
        let description = match test(api, channel) {
            Ok(PRESENT) => format!("Kvaser adapter {channel}"),
            Ok(OCCUPIED) => format!("Kvaser adapter {channel} (in use)"),
            Ok(_) => continue,
            // The others won't do better.
            Err(code @ (NOT_INITIALIZED | NO_LIBRARY | FATAL)) => {
                let doing = "can't look for adapters";
                return Err(failed(ErrorKind::Operation, doing, code));
            }
            Err(code) => {
                let doing = format!("can't look for adapter {channel}");
                log::debug!("kvaser_mac: {}", operation(&doing, code));
                continue;
            }
        };
        let config = BusConfig::new("kvaser_mac", channel.to_string());
        detected.push(Detected::new(config, description));
    }
    Ok(detected)
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(load(None)?.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;

    /// As `CANAPI_Types.h` declares them.
    #[test]
    fn layout() {
        assert_eq!(size_of::<Bitrate>(), 24);
        assert_eq!(offset_of!(Bitrate, nominal), 4);
        assert_eq!(offset_of!(Nominal, samples), 8);
        assert_eq!(offset_of!(Bitrate, data), 14);
        assert_eq!(offset_of!(RawMessage, flags), 4);
        assert_eq!(offset_of!(RawMessage, dlc), 5);
        assert_eq!(offset_of!(RawMessage, data), 6);
        assert_eq!(offset_of!(RawMessage, seconds), 72);
        assert_eq!(size_of::<RawMessage>(), 72 + 2 * size_of::<c_long>());
    }

    #[test]
    fn slow_bitrates() {
        for clock in [16_000_000, 24_000_000, 40_000_000, 80_000_000] {
            for bitrate in [10_000, 33_333, 83_333, 95_238, 500_000] {
                let t = slow_timing(clock, bitrate).unwrap();
                let quanta = u32::from(1 + t.tseg1 + t.tseg2);
                let actual = clock / (u32::from(t.brp) * quanta);
                assert!(actual.abs_diff(bitrate) <= bitrate / 256, "{actual}");
                assert!(t.tseg1 <= 16 && t.tseg2 <= 8 && t.sjw <= t.tseg2);
                let sampled = u32::from(1 + t.tseg1) * 100 / quanta;
                assert!((70..=88).contains(&sampled), "{sampled} %");
            }
        }
        assert!(slow_timing(80_000_000, 100).is_none());
    }

    #[test]
    fn codes_above_eight() {
        let mut m = RawMessage {
            id: 0x123,
            flags: 0,
            dlc: 12,
            data: [7; 64],
            seconds: 0,
            nanoseconds: 0,
        };
        assert_eq!(received(&m).unwrap().data().len(), 8);
        m.flags = FD;
        assert_eq!(received(&m).unwrap().data().len(), 24);
        m.flags = STATUS;
        assert!(matches!(received(&m).unwrap(), Frame::Error(_)));
        // One that can't be is an error, not a panic.
        m.flags = FD;
        m.dlc = 200;
        assert_eq!(received(&m).unwrap().data().len(), 64);
    }
}
