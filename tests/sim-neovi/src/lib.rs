//! A simulated `icsneo40`, written from the structs of Intrepid's Python package and what
//! python-can does with it: four adapters, whose networks of one name are on one cable.
//!
//! Functions that start with `sim_` are for tests; the real library has nothing like them.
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
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant, UNIX_EPOCH};

use canbus_core::{ErrorClass, ErrorFrame, Protocol};
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig, Received};

sim_core::controls!();

/// The serial numbers count up from here, which is `A00000`.
const SERIAL: i32 = 604_661_760;
/// From 1970 to 2007, in seconds.
const EPOCH: f64 = 1_167_609_600.0;
const NETWORKS: [u16; 3] = [1, 2, 534];

struct Adapter {
    ports: BTreeMap<u16, Port>,
    /// The data of the messages that were handed out last.
    data: Mutex<Vec<Box<[u8]>>>,
}

static ADAPTERS: Mutex<BTreeMap<usize, Arc<Adapter>>> = Mutex::new(BTreeMap::new());

fn adapters() -> MutexGuard<'static, BTreeMap<usize, Arc<Adapter>>> {
    ADAPTERS.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Lists the adapters.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn icsneoFindDevices(
    devices: *mut [u8; 96],
    count: *mut i32,
    types: *const u32,
    type_count: u32,
    options: *const c_void,
    _reserved: *mut u32,
) -> i32 {
    assert!(options.is_null());
    // SAFETY: the caller passes room for as many as it says, and the types.
    unsafe {
        assert!(count.read() >= 4);
        // They are of the type 7.
        if type_count > 0 && types.read() != 7 {
            count.write(0);
            return 1;
        }
        for i in 0..4 {
            let mut device = [0; 96];
            device[..4].copy_from_slice(&7_u32.to_ne_bytes());
            device[12..16].copy_from_slice(&(SERIAL + i).to_ne_bytes());
            let place = devices.add(usize::try_from(i).unwrap());
            place.write_unaligned(device);
        }
        count.write(4);
    }
    1
}

/// Opens an adapter, once.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn icsneoOpenDevice(
    device: *mut [u8; 96],
    handle: *mut usize,
    _networks: *mut u8,
    _read_config: i32,
    _flags: i32,
    _options: *const c_void,
    _reserved: std::ffi::c_ulong,
) -> i32 {
    // SAFETY: the caller passes a device from the list.
    let device = unsafe { device.read_unaligned() };
    let serial = i32::from_ne_bytes(device[12..16].try_into().unwrap());
    let new = usize::try_from(serial - SERIAL).unwrap() + 1;
    let mut adapters = adapters();
    if adapters.contains_key(&new) {
        return 0;
    }
    let config = PortConfig {
        protocol: Protocol::Fd,
        queue_size: 1024,
        echo: true,
        node: None,
    };
    let ports = NETWORKS.map(|n| (n, Port::open(&n.to_string(), config).unwrap()));
    let adapter = Adapter {
        ports: ports.into(),
        data: Mutex::default(),
    };
    adapters.insert(new, Arc::new(adapter));
    CONTROLS.add("open", 1);
    // SAFETY: the caller passes room for it.
    unsafe { handle.write(new) };
    1
}

/// Closes an adapter.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn icsneoClosePort(handle: usize, errors: *mut i32) -> i32 {
    // SAFETY: the caller passes room for it.
    unsafe { errors.write(0) };
    let closed = adapters().remove(&handle).is_some();
    CONTROLS.add("open", -i64::from(closed));
    closed.into()
}

/// Forgets a handle.
#[unsafe(no_mangle)]
pub extern "system" fn icsneoFreeObject(handle: usize) {
    assert!(!adapters().contains_key(&handle));
}

/// Waits for any message.
#[unsafe(no_mangle)]
pub extern "system" fn icsneoWaitForRxMessagesWithTimeOut(handle: usize, millis: u32) -> i32 {
    let adapter = adapters()[&handle].clone();
    let end = Instant::now() + Duration::from_millis(millis.into());
    loop {
        if CONTROLS.unplugged() || adapter.ports.values().any(|p| !p.is_empty()) {
            return 1;
        }
        if Instant::now() >= end {
            return 0;
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Hands out all messages, up to 20 000.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn icsneoGetMessages(
    handle: usize,
    messages: *mut [u8; 72],
    count: *mut i32,
    errors: *mut i32,
) -> i32 {
    if CONTROLS.unplugged() {
        return 0;
    }
    let adapter = adapters()[&handle].clone();
    let mut kept = adapter.data.lock().unwrap();
    // What was handed out before is no longer valid.
    kept.clear();
    let mut n = 0;
    for (network, port) in &adapter.ports {
        while let Some(received) = port.read() {
            let (message, data) = message(*network, &received);
            kept.extend(data);
            // SAFETY: the caller passes room for 20 000.
            unsafe { messages.add(n).write_unaligned(message) };
            n += 1;
        }
    }
    // SAFETY: the caller passes room for both.
    unsafe {
        count.write(i32::try_from(n).unwrap());
        errors.write(0);
    }
    1
}

fn message(network: u16, received: &Received) -> ([u8; 72], Option<Box<[u8]>>) {
    let mut m = [0; 72];
    let mut long = None;
    let time = received.time.duration_since(UNIX_EPOCH).unwrap();
    let seconds = time.as_secs_f64() - EPOCH;
    m[8..16].copy_from_slice(&seconds.to_ne_bytes());
    let [low, high] = network.to_le_bytes();
    (m[26], m[33]) = (low, high);
    m[0] = u8::from(received.own) << 1;
    if let Some(raw) = Raw::new(&received.frame) {
        m[0] |= u8::from(raw.extended) << 2 | u8::from(raw.remote) << 3;
        m[28] = if raw.fd { 30 } else { 1 };
        m[32] = u8::try_from(raw.len()).unwrap();
        m[36..40].copy_from_slice(&raw.id.to_ne_bytes());
        let data = received.frame.data();
        let first = data.len().min(8);
        m[40..40 + first].copy_from_slice(&data[..first]);
        m[48] = u8::from(raw.esi) | u8::from(raw.brs) << 4;
        if data.len() > 8 {
            let data: Box<[u8]> = data.into();
            m[30] = 1;
            m[56..64].copy_from_slice(&(data.as_ptr() as usize).to_ne_bytes());
            long = Some(data);
        }
    } else {
        m[4..8].copy_from_slice(&0x0002_0000_u32.to_ne_bytes());
    }
    (m, long)
}

/// The time of a message, in seconds since 2007.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn icsneoGetTimeStampForMsg(
    _handle: usize,
    message: *const [u8; 72],
    seconds: *mut f64,
) -> i32 {
    // SAFETY: the caller passes a message, and room for the time.
    unsafe {
        let m = message.read_unaligned();
        seconds.write(f64::from_ne_bytes(m[8..16].try_into().unwrap()));
    }
    1
}

/// Sends a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn icsneoTxMessages(
    handle: usize,
    messages: *mut [u8; 72],
    network: i32,
    count: i32,
) -> i32 {
    assert_eq!(count, 1);
    // SAFETY: the caller passes one message.
    let m = unsafe { messages.read_unaligned() };
    let len = usize::from(m[32]);
    let raw = Raw {
        id: u32::from_ne_bytes(m[36..40].try_into().unwrap()),
        extended: m[0] & 4 != 0,
        remote: m[0] & 8 != 0,
        fd: m[28] == 30,
        brs: m[48] & 0x10 != 0,
        esi: m[48] & 1 != 0,
        dlc: Raw::dlc_of(len).unwrap(),
    };
    let data = if m[30] == 1 {
        let data = usize::from_ne_bytes(m[56..64].try_into().unwrap()) as *const u8;
        // SAFETY: the caller has as many bytes there.
        unsafe { std::slice::from_raw_parts(data, len) }
    } else {
        &m[40..48]
    };
    let adapter = adapters()[&handle].clone();
    let port = u16::try_from(network).ok();
    let port = port.filter(|n| n.to_le_bytes() == [m[26], m[33]]);
    match (port.and_then(|n| adapter.ports.get(&n)), raw.frame(data)) {
        (Some(port), Some(frame)) => port.send(&frame).is_ok().into(),
        _ => 0,
    }
}

fn set(name: &str, handle: usize, bitrate: i32, network: i32) -> i32 {
    let adapters = adapters();
    let known = u16::try_from(network).is_ok_and(|n| adapters[&handle].ports.contains_key(&n));
    if !known || bitrate > 8_000_000 {
        return 0;
    }
    CONTROLS.set(&format!("{name} {network}"), bitrate);
    1
}

/// Sets the bitrate of a network.
#[unsafe(no_mangle)]
pub extern "system" fn icsneoSetBitRate(handle: usize, bitrate: i32, network: i32) -> i32 {
    set("bitrate", handle, bitrate, network)
}

/// Sets the one for data.
#[unsafe(no_mangle)]
pub extern "system" fn icsneoSetFDBitRate(handle: usize, bitrate: i32, network: i32) -> i32 {
    set("data bitrate", handle, bitrate, network)
}

/// The number of the last error.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn icsneoGetLastAPIError(
    _handle: usize,
    error: *mut std::ffi::c_ulong,
) -> i32 {
    // SAFETY: the caller passes room for it.
    unsafe { error.write(75) };
    1
}

/// The texts of an error.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn icsneoGetErrorInfo(
    error: i32,
    short: *mut c_char,
    long: *mut c_char,
    short_size: *mut i32,
    long_size: *mut i32,
    _severity: *mut i32,
    _restart: *mut i32,
) -> i32 {
    assert_eq!(error, 75);
    // SAFETY: the caller passes as much room as it says.
    unsafe {
        assert!(short_size.read() > 32 && long_size.read() > 32);
        short.copy_from_nonoverlapping(c"simulated".as_ptr(), 10);
        long.copy_from_nonoverlapping(c"a simulated error".as_ptr(), 18);
    }
    1
}

/// Lets every network see an error.
#[unsafe(no_mangle)]
pub extern "system" fn sim_error() {
    let adapters = adapters();
    for port in adapters.values().flat_map(|a| a.ports.values()) {
        port.inject(ErrorFrame::new(ErrorClass::BUS_ERROR));
    }
}
