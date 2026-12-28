//! A simulated Vector XL Driver Library, written from python-can's declarations of it.
//!
//! It has four adapters with two channels each, all on one cable. Their serial numbers
//! start at 1000. The application `CANalyzer` has them in order, and `Reversed` from the
//! last. Functions that start with `sim_` are for tests; the real library has nothing like
//! them.
//!
//! Structs are written and read as bytes at their documented offsets, so that a wrong
//! declaration in the backend can't be repeated here.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]
// The library's own names.
#![allow(non_snake_case)]

use std::collections::BTreeMap;
use std::ffi::{CStr, c_char, c_void};
use std::sync::{Arc, LazyLock, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, SystemTime};

use canbus_core::frame::{dlc_to_len, len_to_dlc};
use canbus_core::{
    ControllerState, DataFrame, ErrorClass, ErrorFrame, FdFrame, Frame, IdExt as _, Protocol,
    ProtocolViolation, RemoteFrame, id,
};
use sim_core::{Port, PortConfig, Received, Refused};

const OK: i16 = 0;
const QUEUE_IS_EMPTY: i16 = 10;
const QUEUE_IS_FULL: i16 = 11;
const WRONG_PARAMETER: i16 = 101;
const INVALID_PORT: i16 = 118;
const HW_NOT_PRESENT: i16 = 129;
const INIT_ACCESS_MISSING: i16 = 158;
const ERROR: i16 = 255;

const CHANNELS: u8 = 8;
const HW_TYPE: u8 = 57;
const EXTENDED: u32 = 0x8000_0000;

/// What belongs to a channel and not to a port.
#[derive(Clone, Copy, Default)]
struct Shared {
    /// SJW, TSEG1 and TSEG2 follow each bitrate.
    nominal: (u32, [u8; 3]),
    data: (u32, [u8; 3]),
    fd: bool,
    silent: bool,
}

struct Handle {
    channel: u8,
    port: Port,
    fd: bool,
    init_access: bool,
    on_bus: Mutex<bool>,
}

#[derive(Default)]
struct Driver {
    /// How often the driver was opened and not closed.
    opened: u32,
    next: i32,
    open: BTreeMap<i32, Arc<Handle>>,
    channels: [Shared; CHANNELS as usize],
    unplugged: bool,
    /// How often sending will say that the queue is full.
    full: u32,
}

static DRIVER: LazyLock<Mutex<Driver>> = LazyLock::new(Mutex::default);
/// When the adapters' clocks were 0.
static START: LazyLock<SystemTime> =
    LazyLock::new(|| SystemTime::now() - Duration::from_secs(1000));

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Calls `f` with a port, if it is open and has the channel.
fn with(port: i32, mask: u64, f: impl FnOnce(&Handle) -> i16) -> i16 {
    let handle = {
        let driver = lock(&DRIVER);
        if driver.unplugged {
            return HW_NOT_PRESENT;
        }
        driver.open.get(&port).cloned()
    };
    match handle {
        None => INVALID_PORT,
        Some(h) if mask != 1 << h.channel => WRONG_PARAMETER,
        Some(h) => f(&h),
    }
}

/// The same for functions that don't take a mask.
fn with_port(port: i32, f: impl FnOnce(&Handle) -> i16) -> i16 {
    let channel = lock(&DRIVER).open.get(&port).map(|h| h.channel);
    channel.map_or(INVALID_PORT, |c| with(port, 1 << c, f))
}

fn set_up(port: i32, mask: u64, f: impl FnOnce(&mut Shared)) -> i16 {
    with(port, mask, |h| {
        if !h.init_access {
            return INIT_ACCESS_MISSING;
        }
        f(&mut lock(&DRIVER).channels[usize::from(h.channel)]);
        OK
    })
}

/// Opens the driver, which counts.
#[unsafe(no_mangle)]
pub extern "system" fn xlOpenDriver() -> i16 {
    LazyLock::force(&START);
    lock(&DRIVER).opened += 1;
    OK
}

/// Closes the driver.
#[unsafe(no_mangle)]
pub extern "system" fn xlCloseDriver() -> i16 {
    let mut driver = lock(&DRIVER);
    if driver.opened == 0 {
        return ERROR;
    }
    driver.opened -= 1;
    OK
}

/// The text of an error.
#[unsafe(no_mangle)]
pub extern "system" fn xlGetErrorString(status: i16) -> *const c_char {
    let text = match status {
        OK => c"XL_SUCCESS",
        QUEUE_IS_EMPTY => c"XL_ERR_QUEUE_IS_EMPTY",
        QUEUE_IS_FULL => c"XL_ERR_QUEUE_IS_FULL",
        WRONG_PARAMETER => c"XL_ERR_WRONG_PARAMETER",
        INVALID_PORT => c"XL_ERR_INVALID_PORT",
        HW_NOT_PRESENT => c"XL_ERR_HW_NOT_PRESENT",
        INIT_ACCESS_MISSING => c"XL_ERR_INIT_ACCESS_MISSING",
        _ => c"XL_ERROR",
    };
    text.as_ptr()
}

fn put(buffer: &mut [u8], at: usize, bytes: &[u8]) {
    buffer[at..at + bytes.len()].copy_from_slice(bytes);
}

/// Every channel and how it is set up: an `XLdriverConfig`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlGetDriverConfig(config: *mut c_void) -> i16 {
    const HEADER: usize = 48;
    const SIZE: usize = 227;
    let driver = lock(&DRIVER);
    if config.is_null() || driver.opened == 0 {
        return ERROR;
    }
    let mut all = vec![0; HEADER + 64 * SIZE];
    let count = if driver.unplugged { 0 } else { CHANNELS };
    put(&mut all, 4, &u32::from(count).to_ne_bytes());
    for (index, (shared, c)) in
        (0..count).zip(driver.channels.iter().zip(all[HEADER..].chunks_mut(SIZE)))
    {
        put(
            c,
            0,
            format!("VN1630A Channel {}", index % 2 + 1).as_bytes(),
        );
        put(c, 32, &[HW_TYPE, index / 2, index % 2]);
        put(c, 41, &[index]);
        put(c, 42, &(1u64 << index).to_ne_bytes());
        // The bus parameters.
        put(c, 63, &1u32.to_ne_bytes());
        put(c, 67, &shared.nominal.0.to_ne_bytes());
        put(c, 71, &shared.nominal.1);
        if shared.fd {
            put(c, 76, &shared.data.1);
            put(c, 79, &shared.data.0.to_ne_bytes());
        }
        let mode = match (shared.nominal.0, shared.fd) {
            (0, _) => 0,
            (_, false) => 1,
            (_, true) => 2,
        };
        put(c, 83, &[mode]);
        put(c, 147, &(1000 + u32::from(index / 2)).to_ne_bytes());
    }
    // SAFETY: the caller passes room for it.
    unsafe { std::ptr::copy_nonoverlapping(all.as_ptr(), config.cast(), all.len()) };
    OK
}

/// The adapter channel that is assigned to one of an application.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlGetApplConfig(
    app: *const c_char,
    channel: u32,
    hw_type: *mut u32,
    hw_index: *mut u32,
    hw_channel: *mut u32,
    bus_type: u32,
) -> i16 {
    if app.is_null() || bus_type != 1 {
        return WRONG_PARAMETER;
    }
    // One more than there are, as an assigned adapter may be missing.
    let last = u32::from(CHANNELS);
    // SAFETY: not null, so the caller passes a C string.
    let index = match unsafe { CStr::from_ptr(app) }.to_bytes() {
        b"CANalyzer" if channel <= last => channel,
        b"Reversed" if channel < last => last - 1 - channel,
        _ => return ERROR,
    };
    // SAFETY: the caller passes room for each.
    unsafe {
        hw_type.write(HW_TYPE.into());
        hw_index.write(index / 2);
        hw_channel.write(index % 2);
    }
    OK
}

/// The index of an adapter's channel among all, or -1.
#[unsafe(no_mangle)]
pub extern "system" fn xlGetChannelIndex(hw_type: i32, hw_index: i32, hw_channel: i32) -> i32 {
    let index = hw_index * 2 + hw_channel;
    if hw_type == HW_TYPE.into() && index < CHANNELS.into() {
        index
    } else {
        -1
    }
}

/// Opens a port. `permission` is the channels to set up, and becomes those it may.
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
    let mut driver = lock(&DRIVER);
    if driver.opened == 0 {
        return ERROR;
    }
    let fd = version == 4;
    let sizes = if fd { 8192..=524_288 } else { 16..=32768 };
    // One channel is all this one can do.
    if port.is_null()
        || permission.is_null()
        || !mask.is_power_of_two()
        || mask >= 1 << CHANNELS
        || !(3..=4).contains(&version)
        || bus_type != 1
        || !queue_size.is_power_of_two()
        || !sizes.contains(&queue_size)
    {
        return WRONG_PARAMETER;
    }
    #[allow(clippy::cast_possible_truncation)] // fewer than 64
    let channel = mask.trailing_zeros() as u8;
    // SAFETY: not null, so the caller passes a number.
    let wanted = unsafe { permission.read() } & mask != 0;
    let mut others = driver.open.values().filter(|h| h.channel == channel);
    let init_access = wanted && others.all(|h| !h.init_access);
    let config = PortConfig {
        protocol: if fd { Protocol::Fd } else { Protocol::Classic },
        queue_size: queue_size as usize,
        echo: false,
        node: Some(channel.into()),
    };
    let Ok(new) = Port::open("cable", config) else {
        return ERROR;
    };
    new.set_online(false);
    new.set_local_echo(true);
    let handle = driver.next;
    driver.next += 1;
    let new = Handle {
        channel,
        port: new,
        fd,
        init_access,
        on_bus: Mutex::new(false),
    };
    driver.open.insert(handle, Arc::new(new));
    // SAFETY: neither is null, so the caller passes room for them.
    unsafe {
        port.write(handle);
        permission.write(if init_access { mask } else { 0 });
    }
    OK
}

/// Closes a port.
#[unsafe(no_mangle)]
pub extern "system" fn xlClosePort(port: i32) -> i16 {
    let removed = lock(&DRIVER).open.remove(&port);
    removed.map_or(INVALID_PORT, |_| OK)
}

/// The port's receive event. It stays the library's.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlSetNotification(
    port: i32,
    event: *mut *mut c_void,
    level: i32,
) -> i16 {
    with_port(port, |h| {
        if event.is_null() || level != 1 {
            return WRONG_PARAMETER;
        }
        let raw = h.port.event().raw();
        #[cfg(unix)]
        let raw = raw as isize as *mut c_void;
        // SAFETY: not null, so the caller passes room for it.
        unsafe { event.write(raw) };
        OK
    })
}

/// Goes on the bus.
#[unsafe(no_mangle)]
pub extern "system" fn xlActivateChannel(port: i32, mask: u64, bus_type: u32, _flags: u32) -> i16 {
    with(port, mask, |h| {
        if bus_type != 1 {
            return WRONG_PARAMETER;
        }
        *lock(&h.on_bus) = true;
        h.port.set_online(true);
        OK
    })
}

/// Goes off the bus. Once every port did, the controller is reset.
#[unsafe(no_mangle)]
pub extern "system" fn xlDeactivateChannel(port: i32, mask: u64) -> i16 {
    with(port, mask, |h| {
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

fn nanoseconds(time: SystemTime) -> u64 {
    let since = time.duration_since(*START).unwrap_or_default();
    u64::try_from(since.as_nanos()).unwrap_or(u64::MAX)
}

/// The adapter's clock, in nanoseconds.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlGetSyncTime(port: i32, time: *mut u64) -> i16 {
    with_port(port, |_| {
        if time.is_null() {
            return WRONG_PARAMETER;
        }
        // SAFETY: not null, so the caller passes room for it.
        unsafe { time.write(nanoseconds(SystemTime::now())) };
        OK
    })
}

/// Whether to receive a receipt for each sent message, and for each that will be.
#[unsafe(no_mangle)]
pub extern "system" fn xlCanSetChannelMode(port: i32, mask: u64, tx: i32, request: i32) -> i16 {
    with(port, mask, |h| {
        if request != 0 {
            return WRONG_PARAMETER;
        }
        h.port.set_echo(tx != 0);
        OK
    })
}

/// Chooses normal (1) or silent (0) mode.
#[unsafe(no_mangle)]
pub extern "system" fn xlCanSetChannelOutput(port: i32, mask: u64, mode: i32) -> i16 {
    if !(0..=1).contains(&mode) {
        return WRONG_PARAMETER;
    }
    set_up(port, mask, |s| s.silent = mode == 0)
}

/// Sets the bitrate, with segments of the library's choice.
#[unsafe(no_mangle)]
pub extern "system" fn xlCanSetChannelBitrate(port: i32, mask: u64, bitrate: u32) -> i16 {
    if !(1..=1_000_000).contains(&bitrate) {
        return WRONG_PARAMETER;
    }
    set_up(port, mask, |s| {
        s.nominal = (bitrate, [1, 5, 2]);
        s.fd = false;
    })
}

/// Sets the bitrate and segments, with an `XLchipParams`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlCanSetChannelParams(
    port: i32,
    mask: u64,
    params: *const [u8; 8],
) -> i16 {
    if params.is_null() {
        return WRONG_PARAMETER;
    }
    // SAFETY: not null, so the caller passes that many bytes.
    let p = unsafe { params.read() };
    let bitrate = number(&p, 0);
    if bitrate == 0 || p[4..7].contains(&0) || ![1, 3].contains(&p[7]) {
        return WRONG_PARAMETER;
    }
    set_up(port, mask, |s| {
        s.nominal = (bitrate, [p[4], p[5], p[6]]);
        s.fd = false;
    })
}

/// Sets both bitrates, with an `XLcanFdConf`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlCanFdSetConfiguration(
    port: i32,
    mask: u64,
    config: *const [u8; 40],
) -> i16 {
    if config.is_null() {
        return WRONG_PARAMETER;
    }
    // SAFETY: not null, so the caller passes that many bytes.
    let c = unsafe { config.read() };
    let half = |at: usize| {
        let segments = [4, 8, 12].map(|i| u8::try_from(number(&c, at + i)).unwrap_or(0));
        (number(&c, at), segments)
    };
    let (nominal, data) = (half(0), half(16));
    let wrong = |(bitrate, segments): (u32, [u8; 3])| bitrate == 0 || segments.contains(&0);
    if wrong(nominal) || wrong(data) || c[32..] != [0; 8] {
        return WRONG_PARAMETER;
    }
    let fd = with(port, mask, |h| if h.fd { OK } else { WRONG_PARAMETER });
    if fd != OK {
        return fd;
    }
    set_up(port, mask, |s| {
        (s.nominal, s.data, s.fd) = (nominal, data, true);
    })
}

/// The number at an offset.
fn number(bytes: &[u8], at: usize) -> u32 {
    u32::from_ne_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

/// In the queue, the chip state is an error frame with a controller state.
fn report_state(port: &Port) {
    let (state, count) = if port.is_bus_off() {
        (ControllerState::BusOff, 255)
    } else {
        (ControllerState::Active, 0)
    };
    let frame = ErrorFrame::new(ErrorClass::CONTROLLER)
        .with_controller_state(state)
        .with_error_counts(count, 0);
    port.inject(frame);
}

/// Has the chip state put in the receive queue.
#[unsafe(no_mangle)]
pub extern "system" fn xlCanRequestChipState(port: i32, mask: u64) -> i16 {
    with(port, mask, |h| {
        report_state(&h.port);
        OK
    })
}

/// Empties the transmit queue, which always is.
#[unsafe(no_mangle)]
pub extern "system" fn xlCanFlushTransmitQueue(port: i32, mask: u64) -> i16 {
    with(port, mask, |_| OK)
}

fn state_bytes(e: &ErrorFrame) -> Option<[u8; 3]> {
    let state = match e.controller_state? {
        ControllerState::BusOff => 1,
        ControllerState::Passive => 2,
        ControllerState::Warning => 4,
        ControllerState::Active => 8,
    };
    Some([
        state,
        e.tx_error_count.unwrap_or(0),
        e.rx_error_count.unwrap_or(0),
    ])
}

fn raw_id(frame: &Frame) -> u32 {
    frame.id().map_or(0, |id| {
        id.as_raw() | if id.is_extended() { EXTENDED } else { 0 }
    })
}

/// The next event, as an `XLevent`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlReceive(port: i32, count: *mut u32, events: *mut [u8; 48]) -> i16 {
    with_port(port, |h| {
        // SAFETY: if not null, the caller passes a number.
        if count.is_null() || events.is_null() || h.fd || unsafe { count.read() } == 0 {
            return WRONG_PARAMETER;
        }
        let Some(received) = h.port.read() else {
            return QUEUE_IS_EMPTY;
        };
        let mut event = classic_event(&received);
        event[1] = h.channel;
        event[6] = h.port.take_overrun().into();
        // SAFETY: the caller passes room for at least one, as `count` says.
        unsafe {
            events.write_unaligned(event);
            count.write(1);
        }
        OK
    })
}

fn classic_event(received: &Received) -> [u8; 48] {
    let mut event = [0; 48];
    put(&mut event, 8, &nanoseconds(received.time).to_ne_bytes());
    let frame = &received.frame;
    let (mut flags, mut len) = (0u16, frame.len());
    match frame {
        Frame::Error(e) => {
            if let Some(state) = state_bytes(e) {
                event[0] = 4;
                put(&mut event, 16, &state);
                return event;
            }
            flags |= 0x01;
        }
        Frame::Remote(f) => {
            flags |= 0x10;
            len = f.dlc().into();
        }
        _ => {}
    }
    flags |= if received.own { 0x40 } else { 0 };
    event[0] = 1;
    put(&mut event, 16, &raw_id(frame).to_ne_bytes());
    put(&mut event, 20, &flags.to_ne_bytes());
    #[allow(clippy::cast_possible_truncation)] // at most 8
    put(&mut event, 22, &(len as u16).to_ne_bytes());
    put(&mut event, 32, frame.data());
    event
}

/// The next event of a port for CAN FD, as an `XLcanRxEvent`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlCanReceive(port: i32, event: *mut [u8; 128]) -> i16 {
    with_port(port, |h| {
        if event.is_null() || !h.fd {
            return WRONG_PARAMETER;
        }
        let Some(received) = h.port.read() else {
            return QUEUE_IS_EMPTY;
        };
        let mut bytes = fd_event(&received);
        bytes[6] = h.channel;
        let lost = if h.port.take_overrun() { 0x0100u16 } else { 0 };
        put(&mut bytes, 12, &lost.to_ne_bytes());
        // SAFETY: not null, so the caller passes room for it.
        unsafe { event.write_unaligned(bytes) };
        OK
    })
}

fn fd_event(received: &Received) -> [u8; 128] {
    let mut event = [0; 128];
    put(&mut event, 0, &128u32.to_ne_bytes());
    put(&mut event, 24, &nanoseconds(received.time).to_ne_bytes());
    let frame = &received.frame;
    let mut flags = 0u32;
    let mut dlc = len_to_dlc(frame.len()).unwrap_or(0);
    let mut tag = if received.own { 0x0404u16 } else { 0x0400 };
    match frame {
        Frame::Error(e) => {
            if let Some(state) = state_bytes(e) {
                tag = 0x0409;
                put(&mut event, 32, &state);
            } else {
                tag = 0x0401;
                event[32] = match e.protocol_violation {
                    Some(ProtocolViolation::Form) => 2,
                    Some(ProtocolViolation::Ack) => 7,
                    _ => 4,
                };
            }
            put(&mut event, 4, &tag.to_ne_bytes());
            return event;
        }
        Frame::Remote(f) => {
            flags |= 0x10;
            dlc = f.dlc();
        }
        Frame::Fd(f) => {
            flags |= 0x01;
            flags |= if f.brs() { 0x02 } else { 0 };
            flags |= if f.esi() { 0x04 } else { 0 };
        }
        _ => {}
    }
    put(&mut event, 4, &tag.to_ne_bytes());
    put(&mut event, 32, &raw_id(frame).to_ne_bytes());
    put(&mut event, 36, &flags.to_ne_bytes());
    event[58] = dlc;
    put(&mut event, 64, frame.data());
    event
}

/// Sends an `XLevent`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlCanTransmit(
    port: i32,
    mask: u64,
    count: *mut u32,
    events: *const [u8; 48],
) -> i16 {
    // SAFETY: if not null, the caller passes a number.
    if count.is_null() || events.is_null() || unsafe { count.read() } != 1 {
        return WRONG_PARAMETER;
    }
    // SAFETY: not null, so the caller passes an event, as `count` says.
    let event = unsafe { events.read_unaligned() };
    let len = usize::from(u16::from_ne_bytes([event[22], event[23]]));
    let flags = u16::from_ne_bytes([event[20], event[21]]);
    if event[0] != 10 || len > 8 {
        return WRONG_PARAMETER;
    }
    let remote = flags & 0x10 != 0;
    let frame = frame(number(&event, 16), &event[32..32 + len], remote, None);
    with(port, mask, |h| {
        if h.fd {
            WRONG_PARAMETER
        } else {
            send(h, frame)
        }
    })
}

/// Sends an `XLcanTxEvent`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn xlCanTransmitEx(
    port: i32,
    mask: u64,
    count: u32,
    sent: *mut u32,
    events: *const [u8; 88],
) -> i16 {
    if count != 1 || sent.is_null() || events.is_null() {
        return WRONG_PARAMETER;
    }
    // SAFETY: not null, so the caller passes an event, as `count` says.
    let event = unsafe { events.read_unaligned() };
    let flags = number(&event, 12);
    let Some(len) = dlc_to_len(event[16]) else {
        return WRONG_PARAMETER;
    };
    let fd = (flags & 0x01 != 0).then_some(flags & 0x02 != 0);
    if event[..4] != [0x40, 0x04, 0xFF, 0xFF] || (fd.is_none() && len > 8) {
        return WRONG_PARAMETER;
    }
    let remote = flags & 0x10 != 0;
    let frame = frame(number(&event, 8), &event[24..24 + len], remote, fd);
    let status = with(port, mask, |h| {
        if h.fd {
            send(h, frame)
        } else {
            WRONG_PARAMETER
        }
    });
    // SAFETY: not null, so the caller passes room for it.
    unsafe { sent.write((status == OK).into()) };
    status
}

/// `fd` is `None` for classic CAN, and else whether to switch the bitrate.
fn frame(raw: u32, data: &[u8], remote: bool, fd: Option<bool>) -> Option<Frame> {
    let id = if raw & EXTENDED != 0 {
        id::extended(raw & !EXTENDED)
    } else {
        id::standard(u16::try_from(raw).ok()?)
    }
    .ok()?;
    if remote {
        let dlc = u8::try_from(data.len()).ok()?;
        return Some(RemoteFrame::new(id, dlc).ok()?.into());
    }
    Some(match fd {
        Some(brs) => FdFrame::new(id, data).ok()?.with_brs(brs).into(),
        None => DataFrame::new(id, data).ok()?.into(),
    })
}

fn send(h: &Handle, frame: Option<Frame>) -> i16 {
    let Some(frame) = frame else {
        return WRONG_PARAMETER;
    };
    {
        let mut driver = lock(&DRIVER);
        if driver.full > 0 {
            driver.full -= 1;
            return QUEUE_IS_FULL;
        }
        if driver.channels[usize::from(h.channel)].silent {
            // It stays in the queue and is never sent.
            return OK;
        }
    }
    match h.port.send(&frame) {
        Ok(()) => OK,
        Err(Refused::BusOff) => QUEUE_IS_FULL,
        Err(Refused::Protocol | Refused::Offline) => WRONG_PARAMETER,
    }
}

/// Puts a channel's controller in bus-off, which every port is told.
#[unsafe(no_mangle)]
pub extern "system" fn sim_bus_off(channel: u8) {
    let driver = lock(&DRIVER);
    for h in driver.open.values().filter(|h| h.channel == channel) {
        h.port.set_bus_off(true);
        report_state(&h.port);
    }
}

/// Lets a channel's ports see a frame that nobody acknowledged.
#[unsafe(no_mangle)]
pub extern "system" fn sim_ack_error(channel: u8) {
    let driver = lock(&DRIVER);
    for h in driver.open.values().filter(|h| h.channel == channel) {
        let error = ErrorFrame::new(ErrorClass::PROTOCOL);
        h.port
            .inject(error.with_protocol_violation(ProtocolViolation::Ack));
    }
}

/// Makes the next `count` transmissions find the queue full.
#[unsafe(no_mangle)]
pub extern "system" fn sim_tx_full(count: u32) {
    lock(&DRIVER).full = count;
}

/// Unplugs every adapter. Ports stay open until they are closed.
#[unsafe(no_mangle)]
pub extern "system" fn sim_unplug() {
    lock(&DRIVER).unplugged = true;
}

/// The nominal bitrate of a channel in the upper half, and the data bitrate in the lower.
#[unsafe(no_mangle)]
pub extern "system" fn sim_bitrates(channel: u8) -> u64 {
    let shared = lock(&DRIVER).channels[usize::from(channel)];
    (u64::from(shared.nominal.0) << 32) | u64::from(shared.data.0)
}

/// Whether a channel is in silent mode.
#[unsafe(no_mangle)]
pub extern "system" fn sim_silent(channel: u8) -> bool {
    lock(&DRIVER).channels[usize::from(channel)].silent
}

/// How many ports are open, and how often the driver is.
#[unsafe(no_mangle)]
pub extern "system" fn sim_open_count() -> u32 {
    let driver = lock(&DRIVER);
    u32::try_from(driver.open.len()).unwrap_or(u32::MAX) + driver.opened
}
