//! A simulated `zlgcan.dll`, written from ZLG's manual as `CANExplorer` read it.
//!
//! There are three devices of each type, with two channels each, all on one cable. Functions
//! that start with `sim_` are for tests; the real library has nothing like them.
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

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::ffi::{CStr, c_char};
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::UNIX_EPOCH;

use canbus_core::{ErrorClass, ErrorFrame, Frame, Protocol};
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig, Received};

sim_core::controls!();

const OK: u32 = 1;
const ERR: u32 = 0;
const CHANNELS: usize = 2;
const FD_DEVICES: [u32; 6] = [41, 42, 43, 59, 76, 85];

struct Channel {
    port: Port,
    started: bool,
    classic: VecDeque<Received>,
    fd: VecDeque<Received>,
}

#[derive(Default)]
struct Driver {
    /// By handle: the type, times 256, and the index, times 16, and 1 for the device.
    devices: BTreeSet<usize>,
    /// What `ZCAN_SetValue` set for a channel, by the handle that it will have.
    values: BTreeMap<(usize, String), String>,
    channels: BTreeMap<usize, Channel>,
}

static DRIVER: Mutex<Option<Driver>> = Mutex::new(None);

struct Locked(MutexGuard<'static, Option<Driver>>);

impl Locked {
    fn get(&mut self) -> &mut Driver {
        self.0.get_or_insert_default()
    }
}

fn driver() -> Locked {
    Locked(DRIVER.lock().unwrap_or_else(PoisonError::into_inner))
}

fn is_fd(handle: usize) -> bool {
    FD_DEVICES.iter().any(|kind| *kind as usize == handle >> 8)
}

/// Opens a device, once.
#[unsafe(no_mangle)]
pub extern "system" fn ZCAN_OpenDevice(kind: u32, index: u32, _reserved: u32) -> usize {
    let handle = (kind as usize) << 8 | (index as usize) << 4 | 1;
    if index > 2 || kind > 100 || !driver().get().devices.insert(handle) {
        return 0;
    }
    CONTROLS.add("open", 1);
    handle
}

/// Closes a device and its channels.
#[unsafe(no_mangle)]
pub extern "system" fn ZCAN_CloseDevice(device: usize) -> u32 {
    let mut driver = driver();
    if !driver.get().devices.remove(&device) {
        return ERR;
    }
    driver.get().channels.retain(|c, _| c >> 4 != device >> 4);
    driver
        .get()
        .values
        .retain(|(c, _), _| c >> 4 != device >> 4);
    CONTROLS.add("open", -1);
    OK
}

/// Sets `CHANNEL/NAME` to a text.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ZCAN_SetValue(
    device: usize,
    path: *const c_char,
    value: *const c_char,
) -> u32 {
    // SAFETY: the caller passes C strings.
    let [path, value] = [path, value].map(|t| unsafe { CStr::from_ptr(t) }.to_str().unwrap());
    let Some((channel, name)) = path.split_once('/') else {
        return ERR;
    };
    let channel: usize = channel.parse().unwrap();
    let known = match name {
        "canfd_standard" => is_fd(device) && device >> 8 != 59,
        "canfd_abit_baud_rate" | "canfd_dbit_baud_rate" | "initenal_resistance" => is_fd(device),
        "baud_rate" => !is_fd(device),
        _ => false,
    };
    let mut driver = driver();
    if !known || channel >= CHANNELS || !driver.get().devices.contains(&device) {
        return ERR;
    }
    CONTROLS.set(name, value.parse::<i64>().unwrap());
    let key = (device + 1 + channel, name.to_owned());
    driver.get().values.insert(key, value.to_owned());
    OK
}

/// Sets up a channel, once its bitrates are set.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ZCAN_InitCAN(
    device: usize,
    channel: u32,
    config: *const [u8; 32],
) -> usize {
    // SAFETY: the caller passes that many bytes.
    let config = unsafe { config.read_unaligned() };
    let handle = device + 1 + channel as usize;
    let fd = is_fd(device);
    let needed = if fd {
        ["canfd_abit_baud_rate", "canfd_dbit_baud_rate"]
    } else {
        ["baud_rate"; 2]
    };
    let mask = u32::from_ne_bytes(config[8..12].try_into().unwrap());
    let good = config[..4] == u32::from(fd).to_ne_bytes()
        && (fd || mask == u32::MAX)
        && channel as usize <= CHANNELS;
    let mut driver = driver();
    let set = |name: &str| {
        driver
            .0
            .as_ref()
            .unwrap()
            .values
            .contains_key(&(handle, name.into()))
    };
    if !good || !needed.into_iter().all(set) || driver.get().channels.contains_key(&handle) {
        return 0;
    }
    CONTROLS.set("listen_only", config[if fd { 25 } else { 19 }]);
    let config = PortConfig {
        protocol: if fd { Protocol::Fd } else { Protocol::Classic },
        queue_size: 1024,
        echo: false,
        node: None,
    };
    let channel = Channel {
        port: Port::open("cable", config).unwrap(),
        started: false,
        classic: VecDeque::new(),
        fd: VecDeque::new(),
    };
    driver.get().channels.insert(handle, channel);
    handle
}

/// Starts a channel.
#[unsafe(no_mangle)]
pub extern "system" fn ZCAN_StartCAN(channel: usize) -> u32 {
    let mut driver = driver();
    let channel = driver.get().channels.get_mut(&channel);
    channel.map_or(ERR, |c| {
        c.started = true;
        OK
    })
}

/// Stops a channel, which must be set up again.
#[unsafe(no_mangle)]
pub extern "system" fn ZCAN_ResetCAN(channel: usize) -> u32 {
    let removed = driver().get().channels.remove(&channel);
    removed.map_or(ERR, |_| OK)
}

/// How many classic (0) or CAN FD (1) frames are waiting.
#[unsafe(no_mangle)]
pub extern "system" fn ZCAN_GetReceiveNum(channel: usize, kind: u8) -> u32 {
    let mut driver = driver();
    let Some(c) = driver.get().channels.get_mut(&channel) else {
        return 0;
    };
    while let Some(received) = c.port.read() {
        let fd = matches!(received.frame, Frame::Fd(_));
        if fd { &mut c.fd } else { &mut c.classic }.push_back(received);
    }
    let queue = if kind == 1 { &c.fd } else { &c.classic };
    u32::try_from(queue.len()).unwrap()
}

/// Sends `f`, which has its data at 8 and then what to do.
fn transmit(channel: usize, fd: bool, f: &[u8], kind: &[u8]) -> u32 {
    if CONTROLS.tx_full() {
        return 0;
    }
    let id = u32::from_ne_bytes(f[..4].try_into().unwrap());
    let raw = Raw {
        id: id & 0x1FFF_FFFF,
        extended: id >> 31 & 1 != 0,
        remote: id >> 30 & 1 != 0,
        fd,
        brs: fd && f[5] & 1 != 0,
        esi: fd && f[5] & 2 != 0,
        dlc: Raw::dlc_of(f[4].into()).unwrap(),
    };
    let mut driver = driver();
    let channel = driver.get().channels.get(&channel).filter(|c| c.started);
    let (Some(c), Some(frame)) = (channel, raw.frame(&f[8..])) else {
        return 0;
    };
    // 2 is to receive it too.
    c.port.set_echo(kind == 2_u32.to_ne_bytes());
    c.port.send(&frame).is_ok().into()
}

/// Sends a `ZCAN_Transmit_Data`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ZCAN_Transmit(
    channel: usize,
    frames: *const [u8; 20],
    count: u32,
) -> u32 {
    assert_eq!(count, 1);
    // SAFETY: the caller passes that many bytes.
    let f = unsafe { frames.read_unaligned() };
    transmit(channel, false, &f[..16], &f[16..])
}

/// Sends a `ZCAN_TransmitFD_Data`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ZCAN_TransmitFD(
    channel: usize,
    frames: *const [u8; 76],
    count: u32,
) -> u32 {
    assert_eq!(count, 1);
    // SAFETY: the caller passes that many bytes.
    let f = unsafe { frames.read_unaligned() };
    transmit(channel, true, &f[..72], &f[72..])
}

fn receive<const N: usize>(channel: usize, fd: bool) -> Option<[u8; N]> {
    let mut driver = driver();
    let c = driver.get().channels.get_mut(&channel)?;
    let received = if fd { &mut c.fd } else { &mut c.classic }.pop_front()?;
    let mut m = [0; N];
    if let Some(raw) = Raw::new(&received.frame) {
        let flags = u32::from(raw.extended) << 31 | u32::from(raw.remote) << 30;
        m[..4].copy_from_slice(&(raw.id | flags).to_ne_bytes());
        m[4] = u8::try_from(raw.len()).unwrap();
        m[5] = u8::from(raw.brs) | u8::from(raw.esi) << 1 | u8::from(received.own) << 5;
        let data = received.frame.data();
        m[8..8 + data.len()].copy_from_slice(data);
    } else {
        m[..4].copy_from_slice(&0x2000_0000_u32.to_ne_bytes());
    }
    let time = received.time.duration_since(UNIX_EPOCH).unwrap();
    let time = u64::try_from(time.as_micros()).unwrap();
    m[N - 8..].copy_from_slice(&time.to_ne_bytes());
    Some(m)
}

/// Takes a `ZCAN_Receive_Data`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ZCAN_Receive(
    channel: usize,
    frames: *mut [u8; 24],
    count: u32,
    _wait: i32,
) -> u32 {
    let mut received = 0;
    while let Some(m) = (received < count)
        .then(|| receive(channel, false))
        .flatten()
    {
        // SAFETY: the caller passes room for `count`.
        unsafe { frames.add(received as usize).write_unaligned(m) };
        received += 1;
    }
    received
}

/// Takes a `ZCAN_ReceiveFD_Data`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ZCAN_ReceiveFD(
    channel: usize,
    frames: *mut [u8; 80],
    count: u32,
    _wait: i32,
) -> u32 {
    let mut received = 0;
    while let Some(m) = (received < count).then(|| receive(channel, true)).flatten() {
        // SAFETY: the caller passes room for `count`.
        unsafe { frames.add(received as usize).write_unaligned(m) };
        received += 1;
    }
    received
}

/// Lets every channel see an error.
#[unsafe(no_mangle)]
pub extern "system" fn sim_error() {
    for channel in driver().get().channels.values() {
        channel.port.inject(ErrorFrame::new(ErrorClass::BUS_ERROR));
    }
}
