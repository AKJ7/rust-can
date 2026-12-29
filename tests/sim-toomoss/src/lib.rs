//! A simulated USB2XXX library, written from Toomoss's headers as `CANExplorer` read them.
//!
//! It has three adapters with two channels each, all on one cable. Functions that start with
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

use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::UNIX_EPOCH;

use canbus_core::Protocol;
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig, Received};

sim_core::controls!();

const OK: i32 = 0;
const NOT_SUPPORTED: i32 = -1;
const READ_FAILED: i32 = -3;
const COMMAND_FAILED: i32 = -4;

struct Channel {
    port: Port,
    fd: bool,
    started: bool,
}

struct Driver {
    open: BTreeSet<i32>,
    channels: BTreeMap<(i32, u8), Channel>,
}

static DRIVER: Mutex<Driver> = Mutex::new(Driver {
    open: BTreeSet::new(),
    channels: BTreeMap::new(),
});

fn driver() -> MutexGuard<'static, Driver> {
    DRIVER.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Writes the handles of the adapters.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn USB_ScanDevice(handles: *mut i32) -> i32 {
    if CONTROLS.unplugged() {
        return 0;
    }
    for i in 0..3 {
        // SAFETY: the caller passes room for 20.
        unsafe { handles.add(i).write(1000 + i32::try_from(i).unwrap()) };
    }
    3
}

/// Opens an adapter, once.
#[unsafe(no_mangle)]
pub extern "system" fn USB_OpenDevice(handle: i32) -> u8 {
    let opened = (1000..1003).contains(&handle) && driver().open.insert(handle);
    CONTROLS.add("open", opened.into());
    opened.into()
}

/// Closes an adapter and its channels.
#[unsafe(no_mangle)]
pub extern "system" fn USB_CloseDevice(handle: i32) -> u8 {
    let mut driver = driver();
    driver.channels.retain(|(device, _), _| *device != handle);
    let closed = driver.open.remove(&handle);
    CONTROLS.add("open", -i64::from(closed));
    closed.into()
}

fn init(handle: i32, channel: u8, fd: bool) -> i32 {
    let mut driver = driver();
    if !driver.open.contains(&handle) || channel > 1 {
        return COMMAND_FAILED;
    }
    let config = PortConfig {
        protocol: if fd { Protocol::Fd } else { Protocol::Classic },
        queue_size: 1024,
        echo: true,
        node: None,
    };
    let channel_ = Channel {
        port: Port::open("cable", config).unwrap(),
        fd,
        started: false,
    };
    driver.channels.insert((handle, channel), channel_);
    OK
}

fn start(handle: i32, channel: u8, fd: bool, on: bool) -> i32 {
    match driver().channels.get_mut(&(handle, channel)) {
        Some(c) if c.fd == fd => {
            c.started = on;
            OK
        }
        _ => COMMAND_FAILED,
    }
}

/// Sets up a channel with a `CANFD_INIT_CONFIG`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CANFD_Init(handle: i32, channel: u8, config: *const [u8; 20]) -> i32 {
    // SAFETY: the caller passes that many bytes.
    let c = unsafe { config.read_unaligned() };
    let bitrate = |t: &[u8]| {
        let quanta = 1 + u32::from(t[1]) + u32::from(t[2]);
        40_000_000_u32.checked_div(u32::from(t[0]) * quanta)
    };
    let (Some(nominal), Some(data)) = (bitrate(&c[4..8]), bitrate(&c[8..12])) else {
        return COMMAND_FAILED;
    };
    for (name, value) in [
        ("mode", c[0].into()),
        ("iso", c[1].into()),
        ("retry", c[2].into()),
        ("termination", c[3].into()),
        ("bitrate", nominal),
        ("data_bitrate", data),
    ] {
        CONTROLS.set(name, value);
    }
    init(handle, channel, true)
}

/// Starts to receive.
#[unsafe(no_mangle)]
pub extern "system" fn CANFD_StartGetMsg(handle: i32, channel: u8) -> i32 {
    start(handle, channel, true, true)
}

/// Stops.
#[unsafe(no_mangle)]
pub extern "system" fn CANFD_StopGetMsg(handle: i32, channel: u8) -> i32 {
    start(handle, channel, true, false)
}

/// Sends the frame of a `CANFD_MSG` or `CAN_MSG`.
fn send(handle: i32, channel: u8, fd: bool, raw: Option<Raw>, data: &[u8]) -> i32 {
    if CONTROLS.tx_full() {
        return 0;
    }
    let driver = driver();
    let channel = driver.channels.get(&(handle, channel));
    let channel = channel.filter(|c| c.started && c.fd == fd);
    match (channel, raw.and_then(|raw| raw.frame(data))) {
        (Some(c), Some(frame)) if c.port.send(&frame).is_ok() => 1,
        _ => COMMAND_FAILED,
    }
}

/// Sends a `CANFD_MSG`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CANFD_SendMsg(
    handle: i32,
    channel: u8,
    messages: *const [u8; 76],
    count: u32,
) -> i32 {
    assert_eq!(count, 1);
    // SAFETY: the caller passes that many bytes.
    let m = unsafe { messages.read_unaligned() };
    let id = u32::from_ne_bytes(m[..4].try_into().unwrap());
    let raw = Raw::dlc_of(m[4].into()).map(|dlc| Raw {
        id: id & 0x1FFF_FFFF,
        extended: id >> 31 != 0,
        remote: id >> 30 & 1 != 0,
        fd: m[5] & 4 != 0,
        brs: m[5] & 1 != 0,
        esi: m[5] & 2 != 0,
        dlc,
    });
    send(handle, channel, true, raw, &m[12..])
}

/// Hands out up to `count` messages.
unsafe fn receive<const N: usize>(
    (handle, channel, fd): (i32, u8, bool),
    messages: *mut [u8; N],
    count: i32,
    convert: fn(&Received) -> [u8; N],
) -> i32 {
    if CONTROLS.unplugged() {
        return READ_FAILED;
    }
    let driver = driver();
    let Some(c) = driver.channels.get(&(handle, channel)) else {
        return COMMAND_FAILED;
    };
    if !c.started || c.fd != fd {
        return COMMAND_FAILED;
    }
    let mut n = 0;
    while n < count {
        let Some(received) = c.port.read() else { break };
        // SAFETY: the caller passes room for more than `n`.
        unsafe {
            let message = messages.add(usize::try_from(n).unwrap());
            message.write_unaligned(convert(&received));
        }
        n += 1;
    }
    n
}

/// Ticks of so many microseconds: the lower 32 bits and the next 8.
fn ticks(received: &Received, micros: u128) -> (u32, u8) {
    let time = received.time.duration_since(UNIX_EPOCH).unwrap();
    let ticks = u64::try_from(time.as_micros() / micros).unwrap();
    #[allow(clippy::cast_possible_truncation)] // as the adapter does
    (ticks as u32, (ticks >> 32) as u8)
}

/// Receives `CANFD_MSG`s.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CANFD_GetMsg(
    handle: i32,
    channel: u8,
    messages: *mut [u8; 76],
    count: i32,
) -> i32 {
    let convert = |received: &Received| {
        let mut m = [0; 76];
        let raw = Raw::new(&received.frame).expect("nothing injects errors");
        let id = raw.id | u32::from(raw.extended) << 31 | u32::from(raw.remote) << 30;
        let (low, high) = ticks(received, 10);
        m[..4].copy_from_slice(&id.to_ne_bytes());
        m[4] = u8::try_from(raw.len()).unwrap();
        m[5] = u8::from(raw.brs)
            | u8::from(raw.esi) << 1
            | u8::from(raw.fd) << 2
            | u8::from(received.own) << 7;
        m[7] = high;
        m[8..12].copy_from_slice(&low.to_ne_bytes());
        let data = received.frame.data();
        m[12..12 + data.len()].copy_from_slice(data);
        m
    };
    // SAFETY: as the caller promises.
    unsafe { receive((handle, channel, true), messages, count, convert) }
}

/// Writes the timing for a bitrate to a `CAN_INIT_CONFIG`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_GetCANSpeedArg(
    _handle: i32,
    config: *mut [u8; 12],
    bitrate: u32,
) -> i32 {
    // 42 MHz, and 14 quanta.
    if bitrate == 0 || 3_000_000 % bitrate != 0 {
        return NOT_SUPPORTED;
    }
    let mut c = [0; 12];
    c[..4].copy_from_slice(&(3_000_000 / bitrate).to_ne_bytes());
    c[4..7].copy_from_slice(&[1, 11, 2]);
    // SAFETY: the caller passes room for it.
    unsafe { config.write_unaligned(c) };
    OK
}

/// Sets up a channel with a `CAN_INIT_CONFIG`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_Init(handle: i32, channel: u8, config: *const [u8; 12]) -> i32 {
    // SAFETY: the caller passes that many bytes.
    let c = unsafe { config.read_unaligned() };
    let brp = u32::from_ne_bytes(c[..4].try_into().unwrap());
    let Some(bitrate) = 3_000_000_u32.checked_div(brp) else {
        return COMMAND_FAILED;
    };
    CONTROLS.set("bitrate", bitrate);
    CONTROLS.set("termination", c[7] >> 7);
    CONTROLS.set("listen_only", c[7] >> 1 & 1);
    init(handle, channel, false)
}

/// Starts to receive.
#[unsafe(no_mangle)]
pub extern "system" fn CAN_StartGetMsg(handle: i32, channel: u8) -> i32 {
    start(handle, channel, false, true)
}

/// Stops.
#[unsafe(no_mangle)]
pub extern "system" fn CAN_StopGetMsg(handle: i32, channel: u8) -> i32 {
    start(handle, channel, false, false)
}

/// Sends a `CAN_MSG`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_SendMsg(
    handle: i32,
    channel: u8,
    messages: *const [u8; 20],
    count: u32,
) -> i32 {
    assert_eq!(count, 1);
    // SAFETY: the caller passes that many bytes.
    let m = unsafe { messages.read_unaligned() };
    let raw = Raw {
        id: u32::from_ne_bytes(m[..4].try_into().unwrap()),
        extended: m[9] == 1,
        remote: m[8] == 1,
        dlc: m[10],
        ..Raw::default()
    };
    send(handle, channel, false, Some(raw), &m[11..19])
}

/// Receives `CAN_MSG`s.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_GetMsgWithSize(
    handle: i32,
    channel: u8,
    messages: *mut [u8; 20],
    count: i32,
) -> i32 {
    let convert = |received: &Received| {
        let mut m = [0; 20];
        let raw = Raw::new(&received.frame).expect("nothing injects errors");
        let (low, high) = ticks(received, 100);
        m[..4].copy_from_slice(&raw.id.to_ne_bytes());
        m[4..8].copy_from_slice(&low.to_ne_bytes());
        m[8] = u8::from(raw.remote) | u8::from(received.own) << 7;
        m[9] = raw.extended.into();
        m[10] = raw.dlc;
        let data = received.frame.data();
        m[11..11 + data.len()].copy_from_slice(data);
        m[19] = high;
        m
    };
    // SAFETY: as the caller promises.
    unsafe { receive((handle, channel, false), messages, count, convert) }
}
