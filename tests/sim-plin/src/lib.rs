//! A simulated PLIN-API, written from PEAK's documentation of it.
//!
//! Its channels have the handles 1 to 4 and are on one cable. Functions that start with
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
use std::ffi::{CStr, c_char, c_void};
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::UNIX_EPOCH;

use canbus_core::lin::{Checksum, LinErrorKind, LinEvent, LinFrame, LinId};
use sim_core::lin::{LinNode, LinReceived};

const OK: u32 = 0;
const RCV_QUEUE_EMPTY: u32 = 3;
const ILLEGAL_HARDWARE: u32 = 5;
const ILLEGAL_CLIENT: u32 = 6;
const WRONG_PARAMETER: u32 = 8;
const ILLEGAL_LENGTH: u32 = 10;
const ILLEGAL_FRAME_ID: u32 = 12;
const ILLEGAL_HARDWARE_MODE: u32 = 23;
const OUT_OF_RESOURCE: u32 = 1001;

const CHANNELS: u16 = 4;

struct Client {
    /// Its channel, once it is connected.
    connection: Option<(u16, LinNode)>,
    filter: u64,
}

#[derive(Default)]
struct Driver {
    next: u8,
    clients: BTreeMap<u8, Client>,
    /// Mode and baud rate of each channel, and how often it was set up.
    channels: [(u8, u16, u32); CHANNELS as usize],
    unplugged: bool,
}

static DRIVER: Mutex<Option<Driver>> = Mutex::new(None);

struct Locked(MutexGuard<'static, Option<Driver>>);

impl std::ops::Deref for Locked {
    type Target = Driver;
    fn deref(&self) -> &Driver {
        self.0.as_ref().unwrap()
    }
}

impl std::ops::DerefMut for Locked {
    fn deref_mut(&mut self) -> &mut Driver {
        self.0.as_mut().unwrap()
    }
}

fn driver() -> Locked {
    let mut driver = DRIVER.lock().unwrap_or_else(PoisonError::into_inner);
    driver.get_or_insert_default();
    Locked(driver)
}

/// Calls `f` with a client's channel, if it is connected to this one.
fn with(client: u8, hardware: u16, f: impl FnOnce(&LinNode, u8) -> u32) -> u32 {
    let driver = driver();
    if driver.unplugged {
        return ILLEGAL_HARDWARE;
    }
    match driver.clients.get(&client).map(|c| &c.connection) {
        None => ILLEGAL_CLIENT,
        Some(Some((number, node))) if *number == hardware => {
            f(node, driver.channels[usize::from(hardware) - 1].0)
        }
        Some(_) => ILLEGAL_HARDWARE,
    }
}

/// Registers a client.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn LIN_RegisterClient(
    name: *const c_char,
    _window: u32,
    client: *mut u8,
) -> u32 {
    if name.is_null() || client.is_null() {
        return WRONG_PARAMETER;
    }
    let mut driver = driver();
    driver.next += 1;
    let number = driver.next;
    driver.clients.insert(
        number,
        Client {
            connection: None,
            filter: 0,
        },
    );
    // SAFETY: not null, so the caller passes room for it.
    unsafe { client.write(number) };
    OK
}

/// Removes a client.
#[unsafe(no_mangle)]
pub extern "system" fn LIN_RemoveClient(client: u8) -> u32 {
    let removed = driver().clients.remove(&client);
    removed.map_or(ILLEGAL_CLIENT, |_| OK)
}

/// Connects a client to a channel.
#[unsafe(no_mangle)]
pub extern "system" fn LIN_ConnectClient(client: u8, hardware: u16) -> u32 {
    if !(1..=CHANNELS).contains(&hardware) {
        return ILLEGAL_HARDWARE;
    }
    let Ok(node) = LinNode::open("cable", 1024) else {
        return OUT_OF_RESOURCE;
    };
    match driver().clients.get_mut(&client) {
        Some(c) => {
            c.connection = Some((hardware, node));
            OK
        }
        None => ILLEGAL_CLIENT,
    }
}

/// Disconnects it.
#[unsafe(no_mangle)]
pub extern "system" fn LIN_DisconnectClient(client: u8, _hardware: u16) -> u32 {
    match driver().clients.get_mut(&client) {
        Some(c) => {
            c.connection = None;
            OK
        }
        None => ILLEGAL_CLIENT,
    }
}

/// Chooses the identifiers that a client receives: a bit for each.
#[unsafe(no_mangle)]
pub extern "system" fn LIN_SetClientFilter(client: u8, hardware: u16, mask: u64) -> u32 {
    let status = with(client, hardware, |_, _| OK);
    if status == OK {
        driver().clients.get_mut(&client).unwrap().filter = mask;
    }
    status
}

/// Sets a channel up.
#[unsafe(no_mangle)]
pub extern "system" fn LIN_InitializeHardware(
    client: u8,
    hardware: u16,
    mode: u8,
    baudrate: u16,
) -> u32 {
    if !(1..=2).contains(&mode) || !(1000..=20000).contains(&baudrate) {
        return WRONG_PARAMETER;
    }
    let status = with(client, hardware, |_, _| OK);
    if status == OK {
        let channel = &mut driver().channels[usize::from(hardware) - 1];
        *channel = (mode, baudrate, channel.2 + 1);
    }
    status
}

/// The handles of the channels.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn LIN_GetAvailableHardware(
    buffer: *mut u16,
    size: u16,
    count: *mut i32,
) -> u32 {
    if buffer.is_null() || count.is_null() || size < 2 * CHANNELS {
        return WRONG_PARAMETER;
    }
    // SAFETY: neither is null, and the buffer is large enough.
    unsafe {
        for n in 0..CHANNELS {
            buffer.add(n.into()).write_unaligned(n + 1);
        }
        count.write(CHANNELS.into());
    }
    OK
}

/// A channel's name (1), number (3) or baud rate (6).
#[unsafe(no_mangle)]
pub unsafe extern "system" fn LIN_GetHardwareParam(
    hardware: u16,
    param: u16,
    buffer: *mut c_void,
    size: u16,
) -> u32 {
    if !(1..=CHANNELS).contains(&hardware) {
        return ILLEGAL_HARDWARE;
    }
    let number = |n: u16| i32::from(n).to_ne_bytes().to_vec();
    let value = match param {
        1 => b"PLIN-USB\0".to_vec(),
        3 => number(hardware - 1),
        6 => number(driver().channels[usize::from(hardware) - 1].1),
        _ => return WRONG_PARAMETER,
    };
    if buffer.is_null() || usize::from(size) < value.len() {
        return WRONG_PARAMETER;
    }
    // SAFETY: not null and large enough.
    unsafe { std::ptr::copy_nonoverlapping(value.as_ptr(), buffer.cast(), value.len()) };
    OK
}

/// A channel's state: a `TLINHardwareStatus`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn LIN_GetStatus(hardware: u16, status: *mut [u8; 8]) -> u32 {
    if !(1..=CHANNELS).contains(&hardware) || status.is_null() {
        return ILLEGAL_HARDWARE;
    }
    let mode = driver().channels[usize::from(hardware) - 1].0;
    // SAFETY: not null, so the caller passes room for it.
    unsafe { status.write_unaligned([mode, 0, 0, 0, 0, 0, 0, 0]) };
    OK
}

/// The text of an error, in English (9).
#[unsafe(no_mangle)]
pub unsafe extern "system" fn LIN_GetErrorText(
    error: u32,
    language: u8,
    text: *mut c_char,
    size: u16,
) -> u32 {
    let known: &CStr = match error {
        ILLEGAL_HARDWARE => c"The hardware handle is invalid.",
        ILLEGAL_LENGTH => c"The length is invalid.",
        _ => return WRONG_PARAMETER,
    };
    let bytes = known.to_bytes_with_nul();
    if text.is_null() || language != 9 || usize::from(size) < bytes.len() {
        return WRONG_PARAMETER;
    }
    // SAFETY: not null and large enough.
    unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), text.cast(), bytes.len()) };
    OK
}

fn checksum(kind: u8) -> Option<Checksum> {
    match kind {
        1 => Some(Checksum::Classic),
        2 => Some(Checksum::Enhanced),
        _ => None,
    }
}

/// Sends a `TLINMsg`. Only for a master.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn LIN_Write(client: u8, hardware: u16, msg: *const [u8; 13]) -> u32 {
    if msg.is_null() {
        return WRONG_PARAMETER;
    }
    // SAFETY: not null, so the caller passes that many bytes.
    let m = unsafe { msg.read_unaligned() };
    let id = LinId::from_low_bits(m[0]);
    if id.protected() != m[0] {
        return ILLEGAL_FRAME_ID;
    }
    if !(1..=8).contains(&m[1]) {
        return ILLEGAL_LENGTH;
    }
    let Some(checksum) = checksum(m[3]) else {
        return WRONG_PARAMETER;
    };
    with(client, hardware, |node, mode| {
        if mode != 2 {
            return ILLEGAL_HARDWARE_MODE;
        }
        match m[2] {
            1 => {
                let frame = LinFrame::new(id, &m[4..4 + usize::from(m[1])]).unwrap();
                node.publish(frame.with_checksum(checksum));
            }
            2 | 3 => node.header(id),
            _ => return WRONG_PARAMETER,
        }
        OK
    })
}

/// Sets what a slave does with an identifier: a `TLINFrameEntry`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn LIN_SetFrameEntry(
    client: u8,
    hardware: u16,
    entry: *const [u8; 14],
) -> u32 {
    if entry.is_null() {
        return WRONG_PARAMETER;
    }
    // SAFETY: not null, so the caller passes that many bytes.
    let e = unsafe { entry.read_unaligned() };
    let Ok(id) = LinId::new(e[0]) else {
        return ILLEGAL_FRAME_ID;
    };
    if !(1..=8).contains(&e[1]) {
        return ILLEGAL_LENGTH;
    }
    let enabled = u16::from_ne_bytes([e[4], e[5]]) & 1 != 0;
    with(client, hardware, |node, mode| {
        if mode != 1 {
            return ILLEGAL_HARDWARE_MODE;
        }
        match (e[2], checksum(e[3])) {
            (1, Some(checksum)) if enabled => {
                let frame = LinFrame::new(id, &e[6..6 + usize::from(e[1])]).unwrap();
                node.set_response(frame.with_checksum(checksum));
                OK
            }
            (3, _) => OK,
            _ => WRONG_PARAMETER,
        }
    })
}

/// The next message, a `TLINRcvMsg`. Doesn't wait.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn LIN_Read(client: u8, msg: *mut [u8; 40]) -> u32 {
    if msg.is_null() {
        return WRONG_PARAMETER;
    }
    let driver = driver();
    if driver.unplugged {
        return ILLEGAL_HARDWARE;
    }
    let Some(c) = driver.clients.get(&client) else {
        return ILLEGAL_CLIENT;
    };
    let Some((hardware, node)) = &c.connection else {
        return ILLEGAL_HARDWARE;
    };
    loop {
        let bytes = if node.take_overrun() {
            let mut bytes = [0; 40];
            bytes[0] = 7;
            bytes
        } else if let Some(received) = node.read() {
            let id = received.event.id();
            if id.is_some_and(|id| c.filter & (1 << id.as_raw()) == 0) {
                continue;
            }
            message(&received, *hardware)
        } else {
            return RCV_QUEUE_EMPTY;
        };
        // SAFETY: not null, so the caller passes room for it.
        unsafe { msg.write_unaligned(bytes) };
        return OK;
    }
}

fn message(received: &LinReceived, hardware: u16) -> [u8; 40] {
    let mut m = [0; 40];
    let (mut errors, mut data) = (0i32, Vec::new());
    m[3] = if received.own { 1 } else { 3 };
    if let Some(id) = received.event.id() {
        m[1] = id.protected();
    }
    match &received.event {
        LinEvent::Frame(f) => {
            data = f.data().to_vec();
            m[4] = match f.checksum_type() {
                Checksum::Classic => 1,
                Checksum::Enhanced => 2,
            };
            m[13] = f.checksum();
        }
        // With a timeout, as the documentation says.
        LinEvent::NoResponse(_) => errors = 0x08 | 0x10,
        LinEvent::Error(e) => {
            data = e.data().to_vec();
            errors = match e.kind() {
                LinErrorKind::Checksum => 0x20,
                LinErrorKind::Parity => 0x02,
                LinErrorKind::Sync => 0x01,
                LinErrorKind::Short => 0x40,
                _ => 0x10,
            };
        }
        LinEvent::WakeUp => m[0] = 2,
        _ => m[0] = 1,
    }
    m[2] = u8::try_from(data.len()).unwrap();
    m[5..5 + data.len()].copy_from_slice(&data);
    m[16..20].copy_from_slice(&errors.to_ne_bytes());
    let time = received.time.duration_since(UNIX_EPOCH).unwrap();
    let time = u64::try_from(time.as_micros()).unwrap();
    m[24..32].copy_from_slice(&time.to_ne_bytes());
    m[32..34].copy_from_slice(&hardware.to_ne_bytes());
    m
}

/// Lets every client see an error (1 checksum, 2 parity, 3 sync, 4 a short circuit), a
/// wake-up (5) or sleep (6).
#[unsafe(no_mangle)]
pub extern "system" fn sim_event(kind: u8) {
    use canbus_core::lin::LinError;
    let error = |kind| {
        let error = LinError::new(kind).with_id(LinId::from_low_bits(0x15));
        error.with_data(&[1, 2]).into()
    };
    let event = match kind {
        1 => error(LinErrorKind::Checksum),
        2 => error(LinErrorKind::Parity),
        3 => error(LinErrorKind::Sync),
        4 => error(LinErrorKind::Short),
        5 => LinEvent::WakeUp,
        _ => LinEvent::Sleep,
    };
    for client in driver().clients.values() {
        if let Some((_, node)) = &client.connection {
            node.inject(event);
        }
    }
}

/// Unplugs the adapter.
#[unsafe(no_mangle)]
pub extern "system" fn sim_unplug() {
    driver().unplugged = true;
}

/// How many clients are registered.
#[unsafe(no_mangle)]
pub extern "system" fn sim_client_count() -> u32 {
    u32::try_from(driver().clients.len()).unwrap()
}

/// How often a channel was set up.
#[unsafe(no_mangle)]
pub extern "system" fn sim_setups(hardware: u16) -> u32 {
    driver().channels[usize::from(hardware) - 1].2
}
