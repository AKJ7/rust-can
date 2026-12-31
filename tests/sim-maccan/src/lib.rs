//! A simulated `libUVCANKVL`, written from `can_api.h` and `CANAPI_Types.h` of `MacCAN` and
//! from what `CANExplorer` found out about it: four adapters on one cable, of the eight there
//! can be.
//!
//! Functions that start with `sim_` are for tests; the real library has nothing like them.
//! Structs are read and written as bytes at their documented offsets, so that a wrong
//! declaration in the backend can't be repeated here.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]
// A simulator may give up when a test misuses it.
#![allow(clippy::missing_panics_doc)]

use std::collections::BTreeMap;
use std::ffi::{c_long, c_void};
use std::sync::atomic::{AtomicI32, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use canbus_core::{Frame, Protocol};
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig};

sim_core::controls!();

const OK: i32 = 0;
const OFFLINE: i32 = -9;
const TX_BUSY: i32 = -20;
const RX_EMPTY: i32 = -30;
const RESOURCE: i32 = -90;
const BITRATE: i32 = -91;
const HANDLE: i32 = -92;
const PARAMETER: i32 = -93;
const NOT_INITIALIZED: i32 = -95;
const IN_USE: i32 = -96;
const NOT_SUPPORTED: i32 = -98;

/// How many messages the driver keeps for a channel.
pub const QUEUE_SIZE: usize = 512;
const CLOCK: i32 = 80_000_000;
const PRESETS: [i64; 9] = [
    1_000_000, 800_000, 500_000, 250_000, 125_000, 100_000, 50_000, 20_000, 10_000,
];

const LONG: usize = size_of::<c_long>();
/// How large a message is.
const MESSAGE: usize = 72 + 2 * LONG;

struct Channel {
    mode: u8,
    port: Option<Port>,
    lost: AtomicU64,
    status: AtomicU8,
}

static CHANNELS: Mutex<BTreeMap<i32, Arc<Channel>>> = Mutex::new(BTreeMap::new());
/// What `can_test` returns instead, for all channels and for channel 1.
static TEST_FAILURES: [AtomicI32; 2] = [const { AtomicI32::new(0) }; 2];
static START: Mutex<Option<Instant>> = Mutex::new(None);

fn channels() -> MutexGuard<'static, BTreeMap<i32, Arc<Channel>>> {
    CHANNELS.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Calls `f` with a channel, without keeping others waiting.
fn with(handle: i32, f: impl FnOnce(&Channel) -> i32) -> i32 {
    let channel = channels().get(&handle).cloned();
    channel.map_or(HANDLE, |c| f(&c))
}

/// Calls `f` with a channel that is on the bus.
fn started(handle: i32, f: impl FnOnce(&Channel, &Port) -> i32) -> i32 {
    with(handle, |c| c.port.as_ref().map_or(OFFLINE, |p| f(c, p)))
}

/// Whether there is an adapter: 0, or 1 if it is in use, and less if there is none.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn can_test(
    channel: i32,
    _mode: u8,
    param: *const c_void,
    result: *mut i32,
) -> i32 {
    assert!(param.is_null());
    let failure = match channel {
        1 => TEST_FAILURES[1].load(Ordering::SeqCst),
        _ => 0,
    };
    let failure = failure.min(TEST_FAILURES[0].load(Ordering::SeqCst));
    if failure != 0 {
        return failure;
    }
    let found = if !(0..4).contains(&channel) || CONTROLS.unplugged() {
        -1
    } else {
        channels().contains_key(&(channel + 100)).into()
    };
    // SAFETY: the caller has room for it.
    unsafe { result.write(found) };
    OK
}

/// Opens a channel, and returns its handle.
#[unsafe(no_mangle)]
pub extern "system" fn can_init(channel: i32, mode: u8, param: *const c_void) -> i32 {
    assert!(param.is_null());
    // Only monitoring, error frames, CAN FD and its faster data.
    if !(0..8).contains(&channel) || mode & 0x3C != 0 {
        return PARAMETER;
    }
    if channel >= 4 || CONTROLS.unplugged() {
        return NOT_INITIALIZED;
    }
    let mut channels = channels();
    let handle = channel + 100;
    if channels.contains_key(&handle) {
        return IN_USE;
    }
    CONTROLS.set("listen_only", mode & 1);
    CONTROLS.set("mode", mode);
    CONTROLS.add("open", 1);
    let channel = Channel {
        mode,
        port: None,
        lost: AtomicU64::new(0),
        status: AtomicU8::new(0),
    };
    channels.insert(handle, Arc::new(channel));
    handle
}

/// Sets the bitrates and goes on the bus.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn can_start(handle: i32, bitrate: *const i32) -> i32 {
    // SAFETY: the union has an index or a clock first.
    let first = unsafe { bitrate.read_unaligned() };
    let mut channels = channels();
    let Some(channel) = channels.get(&handle) else {
        return HANDLE;
    };
    let fd = channel.mode & 0x80 != 0;
    let mode = channel.mode;
    if first <= 0 {
        let preset = PRESETS.get(usize::try_from(-first).unwrap());
        let Some(preset) = preset.filter(|_| !fd) else {
            return BITRATE;
        };
        CONTROLS.set("bitrate", *preset);
        CONTROLS.set("preset", 1);
    } else {
        // SAFETY: without an index, there are the timings.
        let bytes = unsafe { bitrate.cast::<[u8; 24]>().read_unaligned() };
        let field = |at: usize| i64::from(u16::from_ne_bytes([bytes[at], bytes[at + 1]]));
        let speed = |at: usize| {
            let bit = field(at) * (1 + field(at + 2) + field(at + 4));
            (bit != 0).then(|| i64::from(first) / bit)
        };
        let Some(nominal) = speed(4).filter(|_| first == CLOCK) else {
            return BITRATE;
        };
        CONTROLS.set("preset", 0);
        CONTROLS.set("bitrate", nominal);
        CONTROLS.set("brp", field(4));
        CONTROLS.set("tseg1", field(6));
        CONTROLS.set("tseg2", field(8));
        CONTROLS.set("sjw", field(10));
        if fd {
            let Some(data) = speed(14) else {
                return BITRATE;
            };
            CONTROLS.set("data_bitrate", data);
        }
    }
    let config = PortConfig {
        protocol: if fd { Protocol::Fd } else { Protocol::Classic },
        queue_size: QUEUE_SIZE,
        echo: false,
        node: None,
    };
    let channel = Channel {
        mode,
        port: Some(Port::open("cable", config).unwrap()),
        lost: AtomicU64::new(0),
        status: AtomicU8::new(0),
    };
    channels.insert(handle, Arc::new(channel));
    OK
}

/// Leaves the bus and closes the channel.
#[unsafe(no_mangle)]
pub extern "system" fn can_exit(handle: i32) -> i32 {
    if channels().remove(&handle).is_none() {
        return HANDLE;
    }
    CONTROLS.add("open", -1);
    if CONTROLS.unplugged() { RESOURCE } else { OK }
}

/// The next message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn can_read(
    handle: i32,
    message: *mut [u8; MESSAGE],
    millis: u16,
) -> i32 {
    // Longer would hold up those that close the channel.
    assert!(millis <= 10, "{millis} ms");
    started(handle, |channel, port| {
        if millis > 0 {
            port.wait(Duration::from_millis(millis.into()));
        }
        // Reading doesn't tell, only the property.
        if port.take_overrun() {
            channel.lost.fetch_add(1, Ordering::SeqCst);
        }
        let Some(received) = port.read() else {
            return RX_EMPTY;
        };
        let mut m = [0; MESSAGE];
        if let Some(raw) = Raw::new(&received.frame) {
            m[..4].copy_from_slice(&raw.id.to_ne_bytes());
            m[4] = u8::from(raw.extended)
                | u8::from(raw.remote) << 1
                | u8::from(raw.fd) << 2
                | u8::from(raw.brs) << 3
                | u8::from(raw.esi) << 4;
            m[5] = raw.dlc;
            let data = received.frame.data();
            m[6..6 + data.len()].copy_from_slice(data);
        } else {
            m[4] = 0x80;
        }
        // The adapter's own clock.
        let mut start = START.lock().unwrap();
        let time = start.get_or_insert_with(Instant::now).elapsed();
        let seconds = c_long::try_from(time.as_secs()).unwrap();
        #[allow(clippy::unnecessary_fallible_conversions)] // `c_long` can have 32 bits
        let nanoseconds = c_long::try_from(time.subsec_nanos()).unwrap();
        m[72..72 + LONG].copy_from_slice(&seconds.to_ne_bytes());
        m[72 + LONG..].copy_from_slice(&nanoseconds.to_ne_bytes());
        // SAFETY: the caller has room for it.
        unsafe { message.write_unaligned(m) };
        OK
    })
}

/// Sends a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn can_write(
    handle: i32,
    message: *const [u8; MESSAGE],
    millis: u16,
) -> i32 {
    // It would wait for the acknowledgement.
    assert_eq!(millis, 0);
    // SAFETY: the caller passes a message.
    let m = unsafe { message.read_unaligned() };
    started(handle, |channel, port| {
        if channel.mode & 1 != 0 {
            return NOT_SUPPORTED;
        }
        if CONTROLS.tx_full() {
            return TX_BUSY;
        }
        let raw = Raw {
            id: u32::from_ne_bytes(m[..4].try_into().unwrap()),
            extended: m[4] & 1 != 0,
            remote: m[4] & 2 != 0,
            fd: m[4] & 4 != 0,
            brs: m[4] & 8 != 0,
            esi: m[4] & 16 != 0,
            dlc: m[5],
        };
        match raw.frame(&m[6..70]) {
            Some(frame) if port.send(&frame).is_ok() => OK,
            _ => PARAMETER,
        }
    })
}

/// The controller's state.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn can_status(handle: i32, status: *mut u8) -> i32 {
    started(handle, |channel, _| {
        // SAFETY: the caller has room for it.
        unsafe { status.write(channel.status.load(Ordering::SeqCst)) };
        OK
    })
}

/// The clock of the controller (23), or how many messages were lost (29).
#[unsafe(no_mangle)]
pub unsafe extern "system" fn can_property(
    handle: i32,
    item: u16,
    value: *mut c_void,
    size: u32,
) -> i32 {
    with(handle, |channel| match (item, size) {
        (23, 4) => {
            // SAFETY: the caller has that much room.
            unsafe { value.cast::<i32>().write_unaligned(CLOCK) };
            OK
        }
        (29, 8) => {
            if channel.port.as_ref().is_some_and(Port::take_overrun) {
                channel.lost.fetch_add(1, Ordering::SeqCst);
            }
            let lost = channel.lost.load(Ordering::SeqCst);
            // SAFETY: as above.
            unsafe { value.cast::<u64>().write_unaligned(lost) };
            OK
        }
        _ => NOT_SUPPORTED,
    })
}

/// Has looking for adapters fail: for channel 1 only, or for all.
#[unsafe(no_mangle)]
pub extern "system" fn sim_test_failure(only_one: bool, code: i32) {
    TEST_FAILURES[usize::from(only_one)].store(code, Ordering::SeqCst);
}

/// Changes the state of a channel's controller.
#[unsafe(no_mangle)]
pub extern "system" fn sim_status(channel: i32, status: u8) {
    channels()[&(channel + 100)]
        .status
        .store(status, Ordering::SeqCst);
}

/// Has a channel receive an error.
#[unsafe(no_mangle)]
pub extern "system" fn sim_error(channel: i32) {
    use canbus_core::{ErrorClass, ErrorFrame};
    let channel = Arc::clone(&channels()[&(channel + 100)]);
    let error: Frame = ErrorFrame::new(ErrorClass::BUS_ERROR).into();
    channel.port.as_ref().unwrap().inject(error);
}
