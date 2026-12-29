//! A simulated Kvaser CANlib, written from its documentation.
//!
//! It has four adapters with two channels each, all on one cable. Their serial numbers
//! start at 1000. Functions that start with `sim_` are for tests; the real library has
//! nothing like them.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]
// The library's own names.
#![allow(non_snake_case)]
// `long` has 32 or 64 bits, so conversions of it do nothing on some systems.
#![allow(clippy::useless_conversion)]

use std::collections::BTreeMap;
use std::ffi::{c_char, c_int, c_long, c_uint, c_ulong, c_void};
use std::sync::{Arc, LazyLock, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, SystemTime};

use canbus_core::{DataFrame, FdFrame, Frame, IdExt as _, Protocol, RemoteFrame, id};
use sim_core::{Port, PortConfig, Refused};

const OK: c_int = 0;
const ERR_PARAM: c_int = -1;
const ERR_NOMSG: c_int = -2;
const ERR_NOTFOUND: c_int = -3;
const ERR_INVHANDLE: c_int = -10;
const ERR_TXBUFOFL: c_int = -13;
const ERR_NOT_SUPPORTED: c_int = -19;
const ERR_NO_ACCESS: c_int = -31;

const CHANNELS: c_int = 8;
/// How many received frames the simulated driver keeps.
pub const QUEUE_SIZE: usize = 4096;

/// What belongs to a channel and not to a handle.
#[derive(Default)]
struct Shared {
    bitrate: u32,
    data_bitrate: u32,
    silent: bool,
    exclusive: bool,
}

struct Handle {
    channel: c_int,
    port: Port,
    fd: bool,
    init_access: bool,
    /// Microseconds for each step of the timestamps.
    scale: Mutex<u32>,
    marks_own: Mutex<bool>,
    on_bus: Mutex<bool>,
}

#[derive(Default)]
struct Driver {
    initialized: bool,
    next: c_int,
    open: BTreeMap<c_int, Arc<Handle>>,
    channels: BTreeMap<c_int, Shared>,
    /// How often writing will say that the queue is full.
    full: u32,
}

static DRIVER: LazyLock<Mutex<Driver>> = LazyLock::new(Mutex::default);
/// When the adapters' clocks were 0. They count microseconds in 32 bits, and start again
/// 0.3 s after the library was loaded.
static START: LazyLock<SystemTime> =
    LazyLock::new(|| SystemTime::now() - Duration::from_micros((1 << 32) - 300_000));

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

fn with(handle: c_int, f: impl FnOnce(&Handle) -> c_int) -> c_int {
    let handle = lock(&DRIVER).open.get(&handle).cloned();
    handle.map_or(ERR_INVHANDLE, |h| f(&h))
}

/// Has to be called before the others.
#[unsafe(no_mangle)]
pub extern "system" fn canInitializeLibrary() {
    LazyLock::force(&START);
    lock(&DRIVER).initialized = true;
}

/// The text of an error.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canGetErrorText(
    status: c_int,
    buffer: *mut c_char,
    size: c_uint,
) -> c_int {
    let text = match status {
        OK => c"No error",
        ERR_PARAM => c"Error in parameter",
        ERR_NOMSG => c"No messages available",
        ERR_NOTFOUND => c"Specified device not found",
        ERR_INVHANDLE => c"Handle is invalid",
        ERR_TXBUFOFL => c"Transmit buffer overflow",
        ERR_NO_ACCESS => c"Access denied",
        _ => c"Unknown error",
    };
    let bytes = text.to_bytes_with_nul();
    if buffer.is_null() || bytes.len() > size as usize {
        return ERR_PARAM;
    }
    // SAFETY: there is room for it.
    unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr().cast(), buffer, bytes.len()) };
    OK
}

/// How many channels there are.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canGetNumberOfChannels(count: *mut c_int) -> c_int {
    if count.is_null() {
        return ERR_PARAM;
    }
    // SAFETY: not null, so the caller passes room for it.
    unsafe { count.write(CHANNELS) };
    OK
}

/// Something about a channel.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canGetChannelData(
    channel: c_int,
    item: c_int,
    buffer: *mut c_void,
    size: usize,
) -> c_int {
    if !(0..CHANNELS).contains(&channel) {
        return ERR_NOTFOUND;
    }
    let data = match item {
        6 => (channel % 2).to_ne_bytes().to_vec(),
        7 => i64::from(1000 + channel / 2).to_ne_bytes().to_vec(),
        // Version 4.26, build 1.535
        9 => (4_u64 << 48 | 26 << 32 | 1 << 16 | 0x217)
            .to_ne_bytes()
            .to_vec(),
        26 => b"Kvaser Simulator Pro 2xHS\0".to_vec(),
        _ => return ERR_PARAM,
    };
    if buffer.is_null() || data.len() > size {
        return ERR_PARAM;
    }
    // SAFETY: there is room for it.
    unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), buffer.cast(), data.len()) };
    OK
}

/// Opens a channel. Returns a handle, or a negative error.
#[unsafe(no_mangle)]
pub extern "system" fn canOpenChannel(channel: c_int, flags: c_int) -> c_int {
    const EXCLUSIVE: c_int = 0x08;
    const OVERRIDE_EXCLUSIVE: c_int = 0x40;
    const NO_INIT_ACCESS: c_int = 0x100;
    const FD: c_int = 0x400 | 0x800;

    let mut driver = lock(&DRIVER);
    if !driver.initialized {
        return -8;
    }
    if !(0..CHANNELS).contains(&channel) {
        return ERR_NOTFOUND;
    }
    let in_use = driver.open.values().any(|h| h.channel == channel);
    let shared = driver.channels.entry(channel).or_default();
    if !in_use {
        shared.exclusive = false;
    }
    let exclusive = flags & EXCLUSIVE != 0;
    if in_use && (shared.exclusive || exclusive) && flags & OVERRIDE_EXCLUSIVE == 0 {
        return ERR_NOTFOUND;
    }
    shared.exclusive |= exclusive;
    let fd = flags & FD != 0;
    let config = PortConfig {
        protocol: if fd { Protocol::Fd } else { Protocol::Classic },
        queue_size: QUEUE_SIZE,
        echo: false,
        node: Some(channel.unsigned_abs()),
    };
    let Ok(port) = Port::open("cable", config) else {
        return ERR_PARAM;
    };
    port.set_online(false);
    port.set_local_echo(true);
    let handle = driver.next;
    driver.next += 1;
    let new = Handle {
        channel,
        port,
        fd,
        init_access: flags & NO_INIT_ACCESS == 0,
        scale: Mutex::new(1000),
        marks_own: Mutex::new(false),
        on_bus: Mutex::new(false),
    };
    driver.open.insert(handle, Arc::new(new));
    handle
}

/// Closes a handle.
#[unsafe(no_mangle)]
pub extern "system" fn canClose(handle: c_int) -> c_int {
    let removed = lock(&DRIVER).open.remove(&handle);
    removed.map_or(ERR_INVHANDLE, |_| OK)
}

/// Goes on the bus.
#[unsafe(no_mangle)]
pub extern "system" fn canBusOn(handle: c_int) -> c_int {
    with(handle, |h| {
        let ready = {
            let driver = lock(&DRIVER);
            let shared = &driver.channels[&h.channel];
            shared.bitrate != 0 && (!h.fd || shared.data_bitrate != 0)
        };
        if !ready {
            return ERR_PARAM;
        }
        *lock(&h.on_bus) = true;
        h.port.set_online(true);
        OK
    })
}

/// Goes off the bus. Once every handle did, the controller is reset.
#[unsafe(no_mangle)]
pub extern "system" fn canBusOff(handle: c_int) -> c_int {
    with(handle, |h| {
        *lock(&h.on_bus) = false;
        h.port.set_online(false);
        let driver = lock(&DRIVER);
        let handles = || driver.open.values().filter(|o| o.channel == h.channel);
        if handles().all(|o| !*lock(&o.on_bus)) {
            handles().for_each(|o| o.port.set_bus_off(false));
        }
        OK
    })
}

fn set_bitrate(
    handle: c_int,
    constants: &[(c_long, u32)],
    bitrate: c_long,
    segments: [c_uint; 3],
    set: impl FnOnce(&mut Shared, u32),
) -> c_int {
    let known = constants.iter().find(|(c, _)| *c == bitrate);
    let bitrate = match known {
        Some((_, bitrate)) => *bitrate,
        // Without a constant, the segments are needed.
        None if segments.contains(&0) => return ERR_PARAM,
        None => match u32::try_from(bitrate) {
            Ok(bitrate) if bitrate > 0 => bitrate,
            _ => return ERR_PARAM,
        },
    };
    with(handle, |h| {
        if !h.init_access {
            return ERR_NO_ACCESS;
        }
        set(
            lock(&DRIVER).channels.entry(h.channel).or_default(),
            bitrate,
        );
        OK
    })
}

const FD_CONSTANTS: &[(c_long, u32)] = &[
    (-1000, 500_000),
    (-1001, 1_000_000),
    (-1002, 2_000_000),
    (-1003, 4_000_000),
    (-1004, 8_000_000),
];

/// Sets the nominal bitrate.
#[unsafe(no_mangle)]
pub extern "system" fn canSetBusParams(
    handle: c_int,
    bitrate: c_long,
    tseg1: c_uint,
    tseg2: c_uint,
    sjw: c_uint,
    _samples: c_uint,
    _sync_mode: c_uint,
) -> c_int {
    let mut constants = vec![
        (-1, 1_000_000),
        (-2, 500_000),
        (-3, 250_000),
        (-4, 125_000),
        (-5, 100_000),
        (-6, 62_500),
        (-7, 50_000),
        (-8, 83_333),
        (-9, 10_000),
    ];
    constants.extend(FD_CONSTANTS);
    set_bitrate(handle, &constants, bitrate, [tseg1, tseg2, sjw], |s, b| {
        s.bitrate = b;
    })
}

/// Sets the data phase bitrate, for handles opened for CAN FD.
#[unsafe(no_mangle)]
pub extern "system" fn canSetBusParamsFd(
    handle: c_int,
    bitrate: c_long,
    tseg1: c_uint,
    tseg2: c_uint,
    sjw: c_uint,
) -> c_int {
    let fd = with(handle, |h| if h.fd { OK } else { ERR_PARAM });
    if fd != OK {
        return fd;
    }
    set_bitrate(
        handle,
        FD_CONSTANTS,
        bitrate,
        [tseg1, tseg2, sjw],
        |s, b| s.data_bitrate = b,
    )
}

/// Chooses normal (4) or silent (1) mode.
#[unsafe(no_mangle)]
pub extern "system" fn canSetBusOutputControl(handle: c_int, mode: c_uint) -> c_int {
    with(handle, |h| {
        if !h.init_access {
            return ERR_NO_ACCESS;
        }
        if mode != 1 && mode != 4 {
            return ERR_PARAM;
        }
        lock(&DRIVER).channels.entry(h.channel).or_default().silent = mode == 1;
        OK
    })
}

/// The state of the controller.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canReadStatus(handle: c_int, flags: *mut c_ulong) -> c_int {
    with(handle, |h| {
        if flags.is_null() {
            return ERR_PARAM;
        }
        // SAFETY: not null, so the caller passes room for it.
        unsafe { flags.write(if h.port.is_bus_off() { 2 } else { 8 }) };
        OK
    })
}

#[allow(clippy::cast_possible_truncation)] // the counter has 32 bits
fn ticks(h: &Handle, time: SystemTime) -> u32 {
    let since = time.duration_since(*START).unwrap_or_default();
    since.as_micros() as u32 / *lock(&h.scale)
}

/// Waits for a message. The timeout is in milliseconds.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canReadWait(
    handle: c_int,
    id: *mut c_long,
    data: *mut c_void,
    dlc: *mut c_uint,
    flags: *mut c_uint,
    time: *mut c_ulong,
    timeout: c_ulong,
) -> c_int {
    with(handle, |h| {
        if !h.port.wait(Duration::from_millis(timeout.into())) {
            return ERR_NOMSG;
        }
        let Some(received) = h.port.read() else {
            return ERR_NOMSG;
        };
        let frame = &received.frame;
        let (mut msg_flags, mut len) = (0, frame.len());
        match frame {
            Frame::Remote(f) => {
                msg_flags |= 0x01;
                len = f.dlc().into();
            }
            Frame::Fd(f) => {
                msg_flags |= 0x1_0000;
                msg_flags |= if f.brs() { 0x2_0000 } else { 0 };
                msg_flags |= if f.esi() { 0x4_0000 } else { 0 };
            }
            // A form error.
            Frame::Error(_) => msg_flags |= 0x20 | 0x1000,
            _ => {}
        }
        if let Some(id) = frame.id() {
            msg_flags |= if id.is_extended() { 0x04 } else { 0x02 };
        }
        if received.local && *lock(&h.marks_own) {
            msg_flags |= 0x1000_0000;
        }
        if h.port.take_overrun() {
            msg_flags |= 0x0400;
        }
        #[allow(clippy::cast_possible_wrap, clippy::cast_possible_truncation)]
        // SAFETY: the caller passes room for each of these, and for the longest message.
        unsafe {
            id.write(frame.id().map_or(0, |i| i.as_raw() as i32).into());
            std::ptr::copy_nonoverlapping(frame.data().as_ptr(), data.cast(), frame.len());
            dlc.write(len as c_uint);
            flags.write(msg_flags);
            time.write(ticks(h, received.time).into());
        }
        OK
    })
}

/// Sends a message. The length is in bytes, also for CAN FD.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canWrite(
    handle: c_int,
    id: c_long,
    data: *const c_void,
    dlc: c_uint,
    flags: c_uint,
) -> c_int {
    let len = dlc as usize;
    if len > 64 || (data.is_null() && len > 0) {
        return ERR_PARAM;
    }
    let mut bytes = [0u8; 64];
    // SAFETY: the caller passes that many bytes.
    unsafe { std::ptr::copy_nonoverlapping(data.cast(), bytes.as_mut_ptr(), len) };
    let Some(frame) = frame(id, &bytes[..len], flags) else {
        return ERR_PARAM;
    };
    with(handle, |h| {
        {
            let mut driver = lock(&DRIVER);
            if driver.full > 0 {
                driver.full -= 1;
                return ERR_TXBUFOFL;
            }
            if driver.channels[&h.channel].silent {
                // It stays in the queue and is never sent.
                return OK;
            }
        }
        match h.port.send(&frame) {
            Ok(()) => OK,
            Err(Refused::BusOff) => ERR_TXBUFOFL,
            Err(Refused::Protocol | Refused::Offline) => ERR_PARAM,
        }
    })
}

fn frame(id: c_long, data: &[u8], flags: c_uint) -> Option<Frame> {
    let id = if flags & 0x04 != 0 {
        id::extended(u32::try_from(id).ok()?)
    } else {
        id::standard(u16::try_from(id).ok()?)
    }
    .ok()?;
    if flags & 0x01 != 0 {
        let dlc = u8::try_from(data.len()).ok()?;
        return Some(RemoteFrame::new(id, dlc).ok()?.into());
    }
    if flags & 0x1_0000 != 0 {
        let frame = FdFrame::new(id, data).ok()?;
        return (frame.len() == data.len()).then(|| frame.with_brs(flags & 0x2_0000 != 0).into());
    }
    Some(DataFrame::new(id, data).ok()?.into())
}

/// Waits until everything was sent, which it always was.
#[unsafe(no_mangle)]
pub extern "system" fn canWriteSync(handle: c_int, _timeout: c_ulong) -> c_int {
    with(handle, |_| OK)
}

/// Several settings.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canIoCtl(
    handle: c_int,
    function: c_uint,
    buffer: *mut c_void,
    size: c_uint,
) -> c_int {
    with(handle, |h| match (function, size) {
        // SAFETY: the buffer has the size that is given.
        (6, 4) => match unsafe { buffer.cast::<u32>().read_unaligned() } {
            0 => ERR_PARAM,
            scale => {
                *lock(&h.scale) = scale;
                OK
            }
        },
        (11, 0) => OK,
        (32 | 46, 1) => {
            // SAFETY: the buffer has the size that is given.
            let on = unsafe { buffer.cast::<u8>().read() } != 0;
            if function == 32 {
                h.port.set_local_echo(on);
            } else {
                *lock(&h.marks_own) = on;
            }
            OK
        }
        (6 | 11 | 32 | 46, _) => ERR_PARAM,
        _ => ERR_NOT_SUPPORTED,
    })
}

/// The adapter's clock.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn kvReadTimer(handle: c_int, time: *mut c_uint) -> c_int {
    with(handle, |h| {
        if time.is_null() {
            return ERR_PARAM;
        }
        // SAFETY: not null, so the caller passes room for it.
        unsafe { time.write(ticks(h, SystemTime::now())) };
        OK
    })
}

/// Puts a channel's controller in bus-off.
#[unsafe(no_mangle)]
pub extern "system" fn sim_bus_off(channel: c_int) {
    let driver = lock(&DRIVER);
    let handles = driver.open.values().filter(|h| h.channel == channel);
    handles.for_each(|h| h.port.set_bus_off(true));
}

/// Makes the next `count` writes find the transmit queue full.
#[unsafe(no_mangle)]
pub extern "system" fn sim_tx_full(count: u32) {
    lock(&DRIVER).full = count;
}

/// Unplugs every adapter.
#[unsafe(no_mangle)]
pub extern "system" fn sim_unplug() {
    lock(&DRIVER).open.clear();
}

/// The nominal bitrate of a channel in the upper half, and the data bitrate in the lower.
#[unsafe(no_mangle)]
pub extern "system" fn sim_bitrates(channel: c_int) -> u64 {
    let driver = lock(&DRIVER);
    let shared = driver.channels.get(&channel);
    shared.map_or(0, |s| {
        (u64::from(s.bitrate) << 32) | u64::from(s.data_bitrate)
    })
}

/// Whether a channel is in silent mode.
#[unsafe(no_mangle)]
pub extern "system" fn sim_silent(channel: c_int) -> bool {
    let driver = lock(&DRIVER);
    driver.channels.get(&channel).is_some_and(|s| s.silent)
}
