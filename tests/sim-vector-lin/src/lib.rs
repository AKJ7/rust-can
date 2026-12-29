//! A simulated Vector XL Driver Library with LIN channels only, written from `CANExplorer`'s
//! declarations of `vxlapi.h`.
//!
//! It has eight channels on one cable. The odd ones have no LIN. Functions that start with
//! `sim_` are for tests; the real library has nothing like them.
//!
//! Structs are read and written as bytes at their documented offsets, so that a wrong
//! declaration in the backend can't be repeated here.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]
// A simulator may give up when a test misuses it.
#![allow(clippy::missing_panics_doc)]
// The library's own names.
#![allow(non_snake_case)]

use std::collections::BTreeMap;
use std::ffi::{c_char, c_void};
use std::sync::{LazyLock, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, SystemTime};

use canbus_core::lin::{Checksum, LinError, LinErrorKind, LinEvent, LinFrame, LinId};
use sim_core::lin::{LinNode, LinReceived};

const OK: i16 = 0;
const QUEUE_IS_EMPTY: i16 = 10;
const WRONG_PARAMETER: i16 = 101;
const INVALID_PORT: i16 = 118;
const HW_NOT_PRESENT: i16 = 129;
const ERROR: i16 = 255;

const CHANNELS: u8 = 8;

struct Port {
    channel: u8,
    node: LinNode,
    init_access: bool,
    /// 1 for a master, 2 for a slave.
    mode: u32,
    lengths: bool,
    active: bool,
}

#[derive(Default)]
struct Driver {
    opened: u32,
    next: i32,
    ports: BTreeMap<i32, Port>,
    unplugged: bool,
}

static DRIVER: LazyLock<Mutex<Driver>> = LazyLock::new(Mutex::default);
static START: LazyLock<SystemTime> =
    LazyLock::new(|| SystemTime::now() - Duration::from_secs(1000));

fn driver() -> MutexGuard<'static, Driver> {
    DRIVER.lock().unwrap_or_else(PoisonError::into_inner)
}

fn with(port: i32, mask: Option<u64>, f: impl FnOnce(&mut Port) -> i16) -> i16 {
    let mut driver = driver();
    if driver.unplugged {
        return HW_NOT_PRESENT;
    }
    match driver.ports.get_mut(&port) {
        None => INVALID_PORT,
        Some(p) if mask.is_some_and(|m| m != 1 << p.channel) => WRONG_PARAMETER,
        Some(p) => f(p),
    }
}

/// Opens the driver, which counts.
#[unsafe(no_mangle)]
pub extern "system" fn xlOpenDriver() -> i16 {
    LazyLock::force(&START);
    driver().opened += 1;
    OK
}

/// Closes the driver.
#[unsafe(no_mangle)]
pub extern "system" fn xlCloseDriver() -> i16 {
    driver().opened -= 1;
    OK
}

/// The text of an error.
#[unsafe(no_mangle)]
pub extern "system" fn xlGetErrorString(_status: i16) -> *const c_char {
    c"XL_ERROR".as_ptr()
}

/// Every channel: an `XLdriverConfig`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlGetDriverConfig(config: *mut c_void) -> i16 {
    const HEADER: usize = 48;
    const SIZE: usize = 227;
    let mut all = vec![0; HEADER + 64 * SIZE];
    all[4] = CHANNELS;
    for (index, c) in (0..CHANNELS).zip(all[HEADER..].chunks_mut(SIZE)) {
        c[..6].copy_from_slice(b"VN1611");
        c[41] = index;
        c[42..50].copy_from_slice(&(1u64 << index).to_ne_bytes());
        // CAN everywhere, and LIN on the even ones.
        c[54] = if index % 2 == 0 { 3 } else { 1 };
        c[147] = 7;
    }
    // SAFETY: the caller passes room for it.
    unsafe { std::ptr::copy_nonoverlapping(all.as_ptr(), config.cast(), all.len()) };
    OK
}

/// Opens a port for LIN (bus type 2).
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlOpenPort(
    port: *mut i32,
    _app: *const c_char,
    mask: u64,
    permission: *mut u64,
    queue_size: u32,
    version: u32,
    bus_type: u32,
) -> i16 {
    if !mask.is_power_of_two()
        || mask >= 1 << CHANNELS
        || !queue_size.is_power_of_two()
        || version != 3
        || bus_type != 2
    {
        return WRONG_PARAMETER;
    }
    let Ok(node) = LinNode::open("cable", queue_size as usize) else {
        return ERROR;
    };
    node.set_online(false);
    let mut driver = driver();
    #[allow(clippy::cast_possible_truncation)] // fewer than 64
    let channel = mask.trailing_zeros() as u8;
    let free = driver.ports.values().all(|p| p.channel != channel);
    let handle = driver.next;
    driver.next += 1;
    // SAFETY: the caller passes room for both, and the channels that it wants to set up.
    unsafe {
        let init_access = permission.read() == mask && free;
        permission.write(if init_access { mask } else { 0 });
        port.write(handle);
        driver.ports.insert(
            handle,
            Port {
                channel,
                node,
                init_access,
                mode: 0,
                lengths: false,
                active: false,
            },
        );
    }
    OK
}

/// Closes a port.
#[unsafe(no_mangle)]
pub extern "system" fn xlClosePort(port: i32) -> i16 {
    let removed = driver().ports.remove(&port);
    removed.map_or(INVALID_PORT, |_| OK)
}

/// The port's receive event.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlSetNotification(
    port: i32,
    event: *mut *mut c_void,
    _level: i32,
) -> i16 {
    with(port, None, |p| {
        let raw = p.node.event().raw();
        #[cfg(unix)]
        let raw = raw as isize as *mut c_void;
        // SAFETY: the caller passes room for it.
        unsafe { event.write(raw) };
        OK
    })
}

/// Goes on the bus, once everything is set up.
#[unsafe(no_mangle)]
pub extern "system" fn xlActivateChannel(port: i32, mask: u64, bus_type: u32, _flags: u32) -> i16 {
    with(port, Some(mask), |p| {
        if bus_type != 2 || p.mode == 0 || !p.lengths {
            return ERROR;
        }
        p.active = true;
        p.node.set_online(true);
        OK
    })
}

/// Goes off the bus.
#[unsafe(no_mangle)]
pub extern "system" fn xlDeactivateChannel(port: i32, mask: u64) -> i16 {
    with(port, Some(mask), |p| {
        p.active = false;
        p.node.set_online(false);
        OK
    })
}

fn nanoseconds(time: SystemTime) -> u64 {
    let since = time.duration_since(*START).unwrap_or_default();
    u64::try_from(since.as_nanos()).unwrap()
}

/// The adapter's clock, in nanoseconds.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlGetSyncTime(_port: i32, time: *mut u64) -> i16 {
    // SAFETY: the caller passes room for it.
    unsafe { time.write(nanoseconds(SystemTime::now())) };
    OK
}

/// Four numbers: an `XLlinStatPar`, which C passes by value.
#[repr(C)]
pub struct StatPar([u32; 4]);

/// Sets the mode, the baud rate and the version of LIN.
#[unsafe(no_mangle)]
pub extern "system" fn xlLinSetChannelParams(port: i32, mask: u64, params: StatPar) -> i16 {
    let [mode, baudrate, version, _] = params.0;
    if !(1..=2).contains(&mode)
        || !(1000..=20000).contains(&baudrate)
        || !(1..=2).contains(&version)
    {
        return WRONG_PARAMETER;
    }
    with(port, Some(mask), |p| {
        if !p.init_access || p.active {
            return ERROR;
        }
        p.mode = mode;
        OK
    })
}

/// Sets the length of each identifier's response.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlLinSetDLC(port: i32, mask: u64, lengths: *const [u8; 64]) -> i16 {
    // SAFETY: the caller passes one for each identifier.
    let lengths = unsafe { lengths.read_unaligned() };
    if lengths.iter().any(|n| !matches!(n, 0..=8 | 0xFF)) {
        return WRONG_PARAMETER;
    }
    with(port, Some(mask), |p| {
        p.lengths = true;
        OK
    })
}

/// Sets the response that a node gives, also a master.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlLinSetSlave(
    port: i32,
    mask: u64,
    id: u8,
    data: *const [u8; 8],
    len: u8,
    checksum: u16,
) -> i16 {
    // SAFETY: the caller passes that many bytes.
    let data = unsafe { data.read_unaligned() };
    let checksum = match checksum {
        0x100 => Checksum::Classic,
        0x200 => Checksum::Enhanced,
        _ => return WRONG_PARAMETER,
    };
    let (Ok(id), 1..=8) = (LinId::new(id), len) else {
        return WRONG_PARAMETER;
    };
    let frame = LinFrame::new(id, &data[..len.into()]).unwrap();
    with(port, Some(mask), |p| {
        p.node.set_response(frame.with_checksum(checksum));
        OK
    })
}

/// Sends a header. Only for a master.
#[unsafe(no_mangle)]
pub extern "system" fn xlLinSendRequest(port: i32, mask: u64, id: u8, flags: u32) -> i16 {
    let (Ok(id), 0) = (LinId::new(id), flags) else {
        return WRONG_PARAMETER;
    };
    with(port, Some(mask), |p| {
        if p.mode != 1 || !p.active {
            return ERROR;
        }
        p.node.header(id);
        OK
    })
}

/// The next event, an `XLevent`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlReceive(port: i32, count: *mut u32, events: *mut [u8; 48]) -> i16 {
    with(port, None, |p| {
        // SAFETY: the caller passes a number.
        if unsafe { count.read() } != 1 {
            return WRONG_PARAMETER;
        }
        let Some(received) = p.node.read() else {
            return QUEUE_IS_EMPTY;
        };
        let mut event = event(&received);
        event[6] = p.node.take_overrun().into();
        // SAFETY: the caller passes room for one, as `count` says.
        unsafe { events.write_unaligned(event) };
        OK
    })
}

fn event(received: &LinReceived) -> [u8; 48] {
    let mut e = [0; 48];
    e[8..16].copy_from_slice(&nanoseconds(received.time).to_ne_bytes());
    if let Some(id) = received.event.id() {
        e[16] = id.as_raw();
    }
    if let LinEvent::Frame(f) = &received.event {
        e[28] = f.checksum();
    }
    let mut msg = |data: &[u8], flags: u16| {
        e[17] = u8::try_from(data.len()).unwrap();
        e[18..20].copy_from_slice(&flags.to_ne_bytes());
        e[20..20 + data.len()].copy_from_slice(data);
        20
    };
    e[0] = match &received.event {
        LinEvent::Frame(f) => msg(f.data(), if received.own { 0x40 } else { 0 }),
        LinEvent::NoResponse(_) => 23,
        LinEvent::Error(error) => match error.kind() {
            LinErrorKind::Checksum if !error.data().is_empty() => msg(error.data(), 0x81),
            LinErrorKind::Checksum => 26,
            LinErrorKind::Sync => 22,
            _ => 21,
        },
        LinEvent::WakeUp => 24,
        _ => 25,
    };
    e
}

/// Lets every port see an event with this tag, or for 20, a frame with a wrong checksum.
#[unsafe(no_mangle)]
pub extern "system" fn sim_event(tag: u8) {
    let id = LinId::from_low_bits(0x15);
    let error = |kind| LinError::new(kind).with_id(id);
    let event = match tag {
        20 => error(LinErrorKind::Checksum).with_data(&[1, 2]).into(),
        21 => error(LinErrorKind::Bit).into(),
        22 => error(LinErrorKind::Sync).into(),
        24 => LinEvent::WakeUp,
        25 => LinEvent::Sleep,
        _ => error(LinErrorKind::Checksum).into(),
    };
    for port in driver().ports.values() {
        port.node.inject(event);
    }
}

/// Unplugs the adapter.
#[unsafe(no_mangle)]
pub extern "system" fn sim_unplug() {
    driver().unplugged = true;
}

/// How often the driver and ports are open, together.
#[unsafe(no_mangle)]
pub extern "system" fn sim_open_count() -> u32 {
    let driver = driver();
    driver.opened + u32::try_from(driver.ports.len()).unwrap()
}

macro_rules! can_only {
    ($($name:ident($($arg:ty),*);)*) => {
        $(
            /// Only for CAN.
            #[unsafe(no_mangle)]
            pub extern "system" fn $name($(_: $arg),*) -> i16 {
                ERROR
            }
        )*
    };
}

can_only! {
    xlGetApplConfig(*const c_char, u32, *mut u32, *mut u32, *mut u32, u32);
    xlCanSetChannelMode(i32, u64, i32, i32);
    xlCanSetChannelOutput(i32, u64, i32);
    xlCanSetChannelBitrate(i32, u64, u32);
    xlCanSetChannelParams(i32, u64, *const c_void);
    xlCanRequestChipState(i32, u64);
    xlCanFlushTransmitQueue(i32, u64);
    xlCanTransmit(i32, u64, *mut u32, *const c_void);
}

/// Only for CAN.
#[unsafe(no_mangle)]
pub extern "system" fn xlGetChannelIndex(_: i32, _: i32, _: i32) -> i32 {
    -1
}
