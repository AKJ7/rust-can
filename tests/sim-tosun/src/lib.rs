//! A simulated TOSUN `libTSCAN`, written from what `CANExplorer` took from TOSUN's Python
//! binding of it.
//!
//! It has two devices, `SIM0` and `SIM1`, with four CAN FD and four LIN channels each. All
//! CAN channels are on one cable, and all LIN channels on another.
//! Functions that start with `sim_` are for tests; the real library has nothing like them.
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
use std::ffi::{CStr, c_char};
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::UNIX_EPOCH;

use canbus_core::lin::{Checksum, LinError, LinErrorKind, LinEvent, LinFrame, LinId};
use canbus_core::{ErrorClass, ErrorFrame, Frame, Protocol};
use sim_core::lin::{LinNode, LinReceived};
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig, Received};

sim_core::controls!();

const OK: i32 = 0;
const NOT_FOUND: i32 = 2;
const WRONG_PARAMETER: i32 = 3;
const NOT_CONNECTED: i32 = 4;

struct Channel {
    node: LinNode,
    /// 0 for a master, 2 for a monitor.
    kind: u8,
    checksum: Option<Checksum>,
}

#[derive(Default)]
struct Driver {
    initialized: u32,
    /// The channels in use, by the device's handle.
    connected: BTreeMap<usize, BTreeMap<i32, Channel>>,
    /// The CAN channels in use, by the device's handle and their number.
    can: BTreeMap<(usize, i32), Port>,
    /// What answers without being a channel.
    slave: Option<LinNode>,
}

static DRIVER: Mutex<Option<Driver>> = Mutex::new(None);

struct Locked(MutexGuard<'static, Option<Driver>>);

impl Locked {
    fn get(&mut self) -> &mut Driver {
        self.0.as_mut().unwrap()
    }
}

fn driver() -> Locked {
    let mut driver = DRIVER.lock().unwrap_or_else(PoisonError::into_inner);
    driver.get_or_insert_default();
    Locked(driver)
}

/// Calls `f` with a channel that is set up.
fn with(handle: usize, channel: i32, f: impl FnOnce(&mut Channel) -> i32) -> i32 {
    let mut driver = driver();
    let Some(channels) = driver.get().connected.get_mut(&handle) else {
        return NOT_CONNECTED;
    };
    channels.get_mut(&channel).map_or(WRONG_PARAMETER, f)
}

/// Must be called once.
#[unsafe(no_mangle)]
pub extern "system" fn initialize_lib_tscan(_fifo: bool, _errors: bool, _hardware_time: bool) {
    driver().get().initialized += 1;
}

/// The text of an error.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tscan_get_error_description(
    code: i32,
    text: *mut *const c_char,
) -> i32 {
    let known = match code {
        NOT_FOUND => c"device not found",
        NOT_CONNECTED => c"not connected",
        _ => return WRONG_PARAMETER,
    };
    // SAFETY: the caller passes room for it.
    unsafe { text.write(known.as_ptr()) };
    OK
}

/// Connects to the device with a serial number, or to the first.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tscan_connect(serial: *const c_char, handle: *mut usize) -> i32 {
    // SAFETY: the caller passes a C string.
    let new = match unsafe { CStr::from_ptr(serial) }.to_bytes() {
        b"" | b"SIM0" => 100,
        b"SIM1" => 101,
        _ => return NOT_FOUND,
    };
    let mut driver = driver();
    if driver.get().initialized != 1 {
        return WRONG_PARAMETER;
    }
    // SAFETY: the caller passes room for it.
    unsafe { handle.write(new) };
    if driver.get().connected.contains_key(&new) {
        return 5;
    }
    driver.get().connected.insert(new, BTreeMap::new());
    CONTROLS.add("open", 1);
    OK
}

/// Disconnects a device, for everyone.
#[unsafe(no_mangle)]
pub extern "system" fn tscan_disconnect_by_handle(handle: usize) -> i32 {
    let mut driver = driver();
    driver.get().can.retain(|(device, _), _| *device != handle);
    let removed = driver.get().connected.remove(&handle);
    if removed.is_some() {
        CONTROLS.add("open", -1);
    }
    removed.map_or(NOT_CONNECTED, |_| OK)
}

/// How many devices there are.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tscan_scan_devices(count: *mut i32) -> i32 {
    // SAFETY: the caller passes room for it.
    unsafe { count.write(2) };
    OK
}

/// What a device is.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tscan_get_device_info(
    index: usize,
    manufacturer: *mut *const c_char,
    product: *mut *const c_char,
    serial: *mut *const c_char,
) -> i32 {
    let text = match index {
        0 => c"SIM0",
        1 => c"SIM1",
        _ => return NOT_FOUND,
    };
    // SAFETY: the caller passes room for each.
    unsafe {
        manufacturer.write(c"TOSUN".as_ptr());
        product.write(c"TC1026".as_ptr());
        serial.write(text.as_ptr());
    }
    OK
}

/// How many CAN channels a device has, and whether they have CAN FD. `SIM1` doesn't.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tscan_get_can_channel_count(
    handle: usize,
    count: *mut i32,
    fd: *mut bool,
) -> i32 {
    if !driver().get().connected.contains_key(&handle) {
        return NOT_CONNECTED;
    }
    // SAFETY: the caller passes room for both.
    unsafe {
        count.write(4);
        fd.write(handle == 100);
    }
    OK
}

fn open_can(handle: usize, channel: i32, protocol: Protocol) -> i32 {
    let mut driver = driver();
    if !driver.get().connected.contains_key(&handle) {
        return NOT_CONNECTED;
    }
    let config = PortConfig {
        protocol,
        queue_size: 1024,
        echo: true,
        node: None,
    };
    let (0..4, Ok(port)) = (channel, Port::open("can", config)) else {
        return WRONG_PARAMETER;
    };
    driver.get().can.insert((handle, channel), port);
    OK
}

/// Starts a channel with classic CAN.
#[unsafe(no_mangle)]
pub extern "system" fn tscan_config_can_by_baudrate(
    handle: usize,
    channel: i32,
    kbaud: f64,
    termination: bool,
) -> i32 {
    #[allow(clippy::cast_possible_truncation)] // it is a small whole number
    CONTROLS.set("kbaud", kbaud as i64);
    CONTROLS.set("termination", termination);
    open_can(handle, channel, Protocol::Classic)
}

/// Starts a channel with CAN (0), ISO CAN FD (1) or the older CAN FD (2), and in normal mode
/// (0) or without acknowledging (1).
#[unsafe(no_mangle)]
pub extern "system" fn tscan_config_canfd_by_baudrate(
    handle: usize,
    channel: i32,
    kbaud: f64,
    data_kbaud: f64,
    controller: i32,
    mode: i32,
    termination: bool,
) -> i32 {
    #[allow(clippy::cast_possible_truncation)] // they are small whole numbers
    for (name, value) in [("kbaud", kbaud), ("data_kbaud", data_kbaud)] {
        CONTROLS.set(name, value as i64);
    }
    CONTROLS.set("termination", termination);
    CONTROLS.set("controller", controller);
    CONTROLS.set("listen_only", mode);
    match (controller, mode) {
        (0, 0 | 1) => open_can(handle, channel, Protocol::Classic),
        (1 | 2, 0 | 1) if handle == 100 => open_can(handle, channel, Protocol::Fd),
        _ => WRONG_PARAMETER,
    }
}

/// Bytes 0 to 7 are the same in `TLIBCAN` and `TLIBCANFD`.
fn send_can(handle: usize, f: &[u8], fd_properties: u8, data: &[u8]) -> i32 {
    // The first bit says that it is to be sent.
    if f[1] & 1 == 0 || f[2] > 15 {
        return WRONG_PARAMETER;
    }
    let frame = Raw {
        id: u32::from_ne_bytes(f[4..8].try_into().unwrap()),
        extended: f[1] & 4 != 0,
        remote: f[1] & 2 != 0,
        fd: fd_properties & 1 != 0,
        brs: fd_properties & 2 != 0,
        esi: fd_properties & 4 != 0,
        dlc: f[2],
    }
    .frame(data);
    let mut driver = driver();
    match (driver.get().can.get(&(handle, f[0].into())), frame) {
        (Some(port), Some(frame)) if port.send(&frame).is_ok() => OK,
        _ => WRONG_PARAMETER,
    }
}

/// Sends a `TLIBCAN`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tscan_transmit_can_async(
    handle: usize,
    frame: *const [u8; 24],
) -> i32 {
    // SAFETY: the caller passes that many bytes.
    let f = unsafe { frame.read_unaligned() };
    send_can(handle, &f, 0, &f[16..])
}

/// Sends a `TLIBCANFD`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tscan_transmit_canfd_async(
    handle: usize,
    frame: *const [u8; 80],
) -> i32 {
    // SAFETY: the caller passes that many bytes.
    let f = unsafe { frame.read_unaligned() };
    send_can(handle, &f, f[3], &f[16..])
}

/// Takes up to `count` messages from a CAN channel's queue.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tsfifo_receive_canfd_msgs(
    handle: usize,
    buffer: *mut [u8; 80],
    count: *mut i32,
    channel: i32,
    own: i32,
) -> i32 {
    if CONTROLS.unplugged() {
        return NOT_CONNECTED;
    }
    let mut driver = driver();
    let Some(port) = driver.get().can.get(&(handle, channel)) else {
        return WRONG_PARAMETER;
    };
    // SAFETY: the caller passes a number.
    let room = usize::try_from(unsafe { count.read() }).unwrap_or(0);
    let mut n = 0;
    while n < room {
        let Some(received) = port.read() else {
            break;
        };
        if received.own && own == 0 {
            continue;
        }
        // SAFETY: there is room for more than `n`.
        unsafe {
            buffer
                .add(n)
                .write_unaligned(can_message(&received, channel));
        };
        n += 1;
    }
    // SAFETY: as above.
    unsafe { count.write(i32::try_from(n).unwrap()) };
    OK
}

fn can_message(received: &Received, channel: i32) -> [u8; 80] {
    let mut m = [0; 80];
    m[0] = u8::try_from(channel).unwrap();
    m[1] = received.own.into();
    if let Some(raw) = Raw::new(&received.frame) {
        m[1] |= u8::from(raw.remote) << 1 | u8::from(raw.extended) << 2;
        m[2] = raw.dlc;
        m[3] = u8::from(raw.fd) | u8::from(raw.brs) << 1 | u8::from(raw.esi) << 2;
        m[4..8].copy_from_slice(&raw.id.to_ne_bytes());
        let data = received.frame.data();
        m[16..16 + data.len()].copy_from_slice(data);
    } else {
        m[1] |= 0x80;
    }
    let time = received.time.duration_since(UNIX_EPOCH).unwrap();
    let time = u64::try_from(time.as_micros()).unwrap();
    m[8..16].copy_from_slice(&time.to_ne_bytes());
    m
}

/// Lets every CAN channel see an error.
#[unsafe(no_mangle)]
pub extern "system" fn sim_can_error() {
    for port in driver().get().can.values() {
        port.inject(Frame::from(ErrorFrame::new(ErrorClass::BUS_ERROR)));
    }
}

/// How many LIN channels a device has.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tscan_get_lin_channel_count(handle: usize, count: *mut i32) -> i32 {
    if !driver().get().connected.contains_key(&handle) {
        return NOT_CONNECTED;
    }
    // SAFETY: the caller passes room for it.
    unsafe { count.write(4) };
    OK
}

/// Makes a channel a master (0), a slave (1) or a monitor (2).
#[unsafe(no_mangle)]
pub extern "system" fn tslin_set_node_functiontype(handle: usize, channel: i32, kind: u8) -> i32 {
    let mut driver = driver();
    let Some(channels) = driver.get().connected.get_mut(&handle) else {
        return NOT_CONNECTED;
    };
    if !(0..4).contains(&channel) || kind > 2 {
        return WRONG_PARAMETER;
    }
    let Ok(node) = LinNode::open("cable", 1024) else {
        return WRONG_PARAMETER;
    };
    let new = Channel {
        node,
        kind,
        checksum: None,
    };
    channels.insert(channel, new);
    OK
}

/// Sets the baud rate, in kbit/s, and the version of LIN: 1.3 (0), 2.0 (1) or 2.1 (2).
#[unsafe(no_mangle)]
pub extern "system" fn tslin_config_baudrate(
    handle: usize,
    channel: i32,
    kbaud: f64,
    protocol: i32,
) -> i32 {
    if !(1.0..=20.0).contains(&kbaud) {
        return WRONG_PARAMETER;
    }
    with(handle, channel, |c| {
        c.checksum = match protocol {
            0 => Some(Checksum::Classic),
            1 | 2 => Some(Checksum::Enhanced),
            _ => return WRONG_PARAMETER,
        };
        OK
    })
}

/// Sends a `TLIBLIN`. Only for a master.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tslin_transmit_lin_async(
    handle: usize,
    frame: *const [u8; 23],
) -> i32 {
    // SAFETY: the caller passes that many bytes.
    let f = unsafe { frame.read_unaligned() };
    let (Ok(id), 1..=8) = (LinId::new(f[4]), f[3]) else {
        return WRONG_PARAMETER;
    };
    with(handle, f[0].into(), |c| {
        let (0, Some(checksum)) = (c.kind, c.checksum) else {
            return WRONG_PARAMETER;
        };
        if f[2] & 1 != 0 {
            let frame = LinFrame::new(id, &f[15..15 + usize::from(f[3])]).unwrap();
            c.node.publish(frame.with_checksum(checksum));
        } else {
            c.node.header(id);
        }
        OK
    })
}

/// Takes up to `count` messages from a channel's queue.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn tsfifo_receive_lin_msgs(
    handle: usize,
    buffer: *mut [u8; 23],
    count: *mut i32,
    channel: i32,
    own: i32,
) -> i32 {
    with(handle, channel, |c| {
        // SAFETY: the caller passes a number.
        let room = usize::try_from(unsafe { count.read() }).unwrap_or(0);
        let mut n = 0;
        while n < room {
            let Some(received) = c.node.read() else {
                break;
            };
            if received.own && own == 0 {
                continue;
            }
            // SAFETY: there is room for more than `n`.
            unsafe { buffer.add(n).write_unaligned(message(&received, channel)) };
            n += 1;
        }
        // SAFETY: as above.
        unsafe { count.write(i32::try_from(n).unwrap()) };
        OK
    })
}

fn message(received: &LinReceived, channel: i32) -> [u8; 23] {
    let mut m = [0; 23];
    m[0] = u8::try_from(channel).unwrap();
    m[2] = received.own.into();
    m[4] = received.event.id().map_or(0, LinId::as_raw);
    let data = match &received.event {
        LinEvent::Frame(f) => f.data(),
        LinEvent::Error(e) => {
            m[1] = 7;
            e.data()
        }
        _ => &[],
    };
    m[3] = u8::try_from(data.len()).unwrap();
    m[15..15 + data.len()].copy_from_slice(data);
    let time = received.time.duration_since(UNIX_EPOCH).unwrap();
    let time = i64::try_from(time.as_micros()).unwrap();
    m[7..15].copy_from_slice(&time.to_ne_bytes());
    m
}

/// Has something on the cable answer an identifier.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn sim_answer(id: u8, data: *const u8, len: usize) {
    // SAFETY: the caller passes as many bytes as it says.
    let data = unsafe { std::slice::from_raw_parts(data, len) };
    let mut driver = driver();
    let slave = &mut driver.get().slave;
    let node = slave.get_or_insert_with(|| LinNode::open("cable", 0).unwrap());
    node.set_response(LinFrame::new(LinId::from_low_bits(id), data).unwrap());
}

/// Lets every channel see an error, with the code 7.
#[unsafe(no_mangle)]
pub extern "system" fn sim_error() {
    let error = LinError::new(LinErrorKind::Checksum).with_id(LinId::from_low_bits(0x15));
    for channel in driver().get().connected.values().flat_map(BTreeMap::values) {
        channel.node.inject(error.into());
    }
}

/// How many devices are connected.
#[unsafe(no_mangle)]
pub extern "system" fn sim_connected() -> u32 {
    u32::try_from(driver().get().connected.len()).unwrap()
}
