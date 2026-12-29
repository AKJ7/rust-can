//! A simulated BOA, ETAS's Basic Open API, written from python-can's binding: an adapter with
//! the controllers `CAN:1` to `CAN:4` on one cable, and one whose name looks like a controller.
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

use std::collections::{BTreeMap, BTreeSet};
use std::ffi::{CStr, c_char, c_void};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant, UNIX_EPOCH};

use canbus_core::Protocol;
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig};

sim_core::controls!();

const OK: u32 = 0;
const ADAPTED: u32 = 0x4000_4000;
const INVALID: u32 = 0x8000_1000;
const INVALID_HANDLE: u32 = 0x8000_1002;
const NO_CONFIG: u32 = 0x8000_3001;
const QUEUE_FULL: u32 = 0x8000_3002;
const IN_USE: u32 = 0x8000_3003;
const NOT_THERE: u32 = 0x8000_2005;
const DISCONNECTED: u32 = 0x8000_5001;

/// Ticks of the clock in a second.
const FREQUENCY: u32 = 3_000_000;
/// How many frames a receive queue keeps.
pub const QUEUE_SIZE: usize = 512;

/// How much a node of the tree has, before its three last fields.
const ITEM: usize = 628;
const POINTERS: usize = ITEM.next_multiple_of(size_of::<usize>());

enum Object {
    Controller {
        uri: String,
        port: Option<Arc<Port>>,
    },
    /// A queue for receiving, with whether it has a filter, and lets own frames through.
    Receive {
        controller: i32,
        filter: Option<bool>,
    },
    Transmit {
        controller: i32,
    },
}

#[derive(Default)]
struct Driver {
    last: i32,
    objects: BTreeMap<i32, Object>,
    trees: BTreeSet<usize>,
}

static DRIVER: Mutex<Driver> = Mutex::new(Driver {
    last: 0,
    objects: BTreeMap::new(),
    trees: BTreeSet::new(),
});

fn driver() -> MutexGuard<'static, Driver> {
    DRIVER.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Driver {
    fn add(&mut self, object: Object) -> i32 {
        self.last += 1;
        self.objects.insert(self.last, object);
        CONTROLS.add("open", 1);
        self.last
    }

    fn port(&self, controller: i32) -> Option<Arc<Port>> {
        match self.objects.get(&controller) {
            Some(Object::Controller { port, .. }) => port.clone(),
            _ => None,
        }
    }

    /// Removes an object if it is of the right kind.
    fn remove(&mut self, handle: i32, right: impl FnOnce(&Object) -> bool) -> u32 {
        if !self.objects.get(&handle).is_some_and(right) {
            return INVALID_HANDLE;
        }
        self.objects.remove(&handle);
        CONTROLS.add("open", -1);
        OK
    }
}

/// A node of the tree. It is never freed, like some memory of real drivers.
fn node(name: &str, sibling: usize, child: usize) -> usize {
    let mut bytes = vec![0_u8; POINTERS];
    bytes[176..176 + name.len()].copy_from_slice(name.as_bytes());
    bytes.extend(sibling.to_ne_bytes());
    bytes.extend(child.to_ne_bytes());
    bytes.extend(1_u64.to_ne_bytes());
    // As aligned as pointers have to be.
    let words = bytes.chunks_exact(size_of::<usize>());
    let words: Vec<usize> = words
        .map(|w| usize::from_ne_bytes(w.try_into().unwrap()))
        .collect();
    Vec::leak(words).as_ptr() as usize
}

/// The start of the names of the four controllers on the cable.
const DEVICE: &str = "ES582.1:12345";

/// Which types of nodes to list.
#[repr(C)]
pub struct NodeRange {
    /// The first.
    pub min: u32,
    /// The last.
    pub max: u32,
}

/// What is connected.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CSI_CreateProtocolTree(
    start: *const c_char,
    range: NodeRange,
    tree: *mut usize,
) -> u32 {
    // SAFETY: the caller passes a C string.
    if !unsafe { CStr::from_ptr(start) }.is_empty() || (range.min, range.max) != (0, 0x7FFF) {
        return INVALID;
    }
    let mut controllers = node("LIN:1", 0, 0);
    for number in (1..=4).rev() {
        controllers = node(&format!("CAN:{number}"), controllers, 0);
    }
    let other = node("SuperCAN:3c04469d", 0, node("CAN:0", 0, 0));
    let device = node(DEVICE, other, controllers);
    let root = node("USB", 0, device);
    driver().trees.insert(root);
    CONTROLS.add("open", 1);
    // SAFETY: the caller passes room for the pointer.
    unsafe { tree.write(root) };
    OK
}

/// Ends the use of a tree.
#[unsafe(no_mangle)]
pub extern "system" fn CSI_DestroyProtocolTree(tree: usize) -> u32 {
    if !driver().trees.remove(&tree) {
        return INVALID;
    }
    CONTROLS.add("open", -1);
    OK
}

/// Reserves a controller.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_CreateCANControllerNoSearch(
    uri: *const c_char,
    version: *const [u8; 4],
    tree: usize,
    controller: *mut i32,
) -> u32 {
    // SAFETY: the caller passes a C string, and a version.
    let (uri, version) = unsafe { (CStr::from_ptr(uri), version.read()) };
    let uri = uri.to_str().unwrap().to_owned();
    let mut driver = driver();
    if version != [1, 4, 0, 0] || !driver.trees.contains(&tree) {
        return INVALID;
    }
    let number = uri.strip_prefix(&format!("ETAS://USB/{DEVICE}/CAN:"));
    let other = uri == "ETAS://USB/SuperCAN:3c04469d/CAN:0";
    if !other && !matches!(number, Some("1" | "2" | "3" | "4")) {
        return NOT_THERE;
    }
    let same = |o: &Object| matches!(o, Object::Controller { uri: u, .. } if *u == uri);
    if driver.objects.values().any(same) {
        return IN_USE;
    }
    let new = driver.add(Object::Controller { uri, port: None });
    // SAFETY: the caller passes room for it.
    unsafe { controller.write(new) };
    OK
}

/// What a controller can do. `CAN:4` has no CAN FD, and the others sample once.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_GetCANControllerCapabilities(
    controller: i32,
    capabilities: *mut [u32; 16],
) -> u32 {
    let driver = driver();
    let Some(Object::Controller { uri, .. }) = driver.objects.get(&controller) else {
        return INVALID_HANDLE;
    };
    let known = if uri.ends_with('4') {
        [3, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 1]
    } else {
        [
            1, 1, 1, 0, 0, 0, 0, 1, 64, 5_000_000, 8_000_000, 3, 7, 7, 3, 1,
        ]
    };
    // SAFETY: the caller passes room for them.
    unsafe { capabilities.write(known) };
    OK
}

/// Goes on the bus.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_OpenCANController(
    controller: i32,
    configuration: *mut [u32; 21],
    mode: *mut u32,
) -> u32 {
    // SAFETY: the caller passes both.
    let (c, mode) = unsafe { (configuration.read(), mode.read()) };
    let mut driver = driver();
    let Some(Object::Controller { uri, port }) = driver.objects.get_mut(&controller) else {
        return INVALID_HANDLE;
    };
    let fd = c[9] == 1;
    let samples = if uri.ends_with('4') { 2 } else { 1 };
    let fd_modes = if fd { [2, 4, 4] } else { [0; 3] };
    if mode != 0 || c[2] != samples || c[5..7] != [1, 1] || c[16..19] != fd_modes {
        return INVALID;
    }
    for (name, value) in [
        ("bitrate", c[0]),
        ("sample_point", c[1]),
        ("samples", c[2]),
        ("cycles", c[3]),
        ("sjw", c[4]),
        ("listen_only", u32::from(c[8] == 1)),
        ("data_bitrate", c[10]),
        ("data_sample_point", c[11]),
        ("data_cycles", c[12]),
        ("data_sjw", c[13]),
    ] {
        CONTROLS.set(name, value);
    }
    let config = PortConfig {
        protocol: if fd { Protocol::Fd } else { Protocol::Classic },
        queue_size: QUEUE_SIZE,
        echo: c[7] == 1,
        node: None,
    };
    *port = Some(Arc::new(Port::open("cable", config).unwrap()));
    // As for a jump width that isn't possible.
    if c[4] > 4 { ADAPTED } else { OK }
}

/// The state: 1 is active, and 8 bus-off.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_GetCANControllerStatus(
    controller: i32,
    status: *mut [u32; 2],
) -> u32 {
    let Some(port) = driver().port(controller) else {
        return INVALID_HANDLE;
    };
    // SAFETY: the caller passes room for it.
    unsafe { status.write([0, if port.is_bus_off() { 8 } else { 1 }]) };
    OK
}

/// Goes off the bus.
#[unsafe(no_mangle)]
pub extern "system" fn OCI_CloseCANController(controller: i32) -> u32 {
    match driver().objects.get_mut(&controller) {
        Some(Object::Controller { port, .. }) if port.is_some() => {
            *port = None;
            OK
        }
        Some(Object::Controller { .. }) => NO_CONFIG,
        _ => INVALID_HANDLE,
    }
}

/// Lets others have a controller.
#[unsafe(no_mangle)]
pub extern "system" fn OCI_DestroyCANController(controller: i32) -> u32 {
    let is_closed = |o: &Object| matches!(o, Object::Controller { port: None, .. });
    driver().remove(controller, is_closed)
}

/// What the clock is like.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_GetTimerCapabilities(controller: i32, timer: *mut u32) -> u32 {
    if driver().port(controller).is_none() {
        return NO_CONFIG;
    }
    let mut numbers = [0; 27];
    numbers[11] = FREQUENCY;
    // SAFETY: the caller passes room for it.
    unsafe { timer.copy_from_nonoverlapping(numbers.as_ptr(), numbers.len()) };
    OK
}

/// The time as the adapter has it, which started some time ago.
fn ticks(since_1970: Duration) -> i64 {
    let since = since_1970
        .checked_sub(Duration::from_secs(1_700_000_000))
        .unwrap();
    i64::try_from(since.as_nanos() * u128::from(FREQUENCY) / 1_000_000_000).unwrap()
}

/// The time now.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_GetTimerValue(controller: i32, time: *mut i64) -> u32 {
    if driver().port(controller).is_none() {
        return NO_CONFIG;
    }
    // SAFETY: the caller passes room for it.
    unsafe { time.write(ticks(UNIX_EPOCH.elapsed().unwrap())) };
    OK
}

/// Makes a queue for receiving.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_CreateCANRxQueue(
    controller: i32,
    configuration: *const usize,
    queue: *mut i32,
) -> u32 {
    // SAFETY: the caller passes two functions with an argument each, and a number.
    let (functions, own) = unsafe {
        (
            configuration.cast::<[usize; 4]>().read(),
            configuration.add(4).cast::<u32>().read(),
        )
    };
    let mut driver = driver();
    if driver.port(controller).is_none() {
        return NO_CONFIG;
    }
    if functions != [0; 4] || own > 1 {
        return INVALID;
    }
    let filter = None;
    let new = driver.add(Object::Receive { controller, filter });
    // SAFETY: the caller passes room for it.
    unsafe { queue.write(new) };
    OK
}

/// Lets frames into a queue. Only a filter for all is known here.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_AddCANFrameFilterEx(
    queue: i32,
    filters: *const *const [u32; 4],
    count: u32,
) -> u32 {
    assert_eq!(count, 1);
    // SAFETY: the caller passes one filter.
    let [id, mask, _, flags] = unsafe { filters.read().read() };
    let [value, _, ignore_own, _] = flags.to_ne_bytes();
    match driver().objects.get_mut(&queue) {
        Some(Object::Receive { filter, .. }) if (id, mask, value) == (0, 0, 0) => {
            *filter = Some(ignore_own & 4 == 0);
            OK
        }
        _ => INVALID,
    }
}

/// Ends a queue for receiving.
#[unsafe(no_mangle)]
pub extern "system" fn OCI_DestroyCANRxQueue(queue: i32) -> u32 {
    driver().remove(queue, |o| matches!(o, Object::Receive { .. }))
}

/// Reads one message, or waits for it.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_ReadCANDataEx(
    queue: i32,
    timeout: i64,
    messages: *const *mut u8,
    size: u32,
    count: *mut u32,
    _remaining: *mut c_void,
) -> u32 {
    assert_eq!(size, 1);
    let (port, own) = {
        let driver = driver();
        let Some(Object::Receive { controller, filter }) = driver.objects.get(&queue) else {
            return INVALID_HANDLE;
        };
        (driver.port(*controller), *filter)
    };
    let Some(port) = port else {
        return NO_CONFIG;
    };
    let wait = Duration::from_secs(u64::try_from(timeout).unwrap()) / FREQUENCY;
    let end = Instant::now() + wait;
    // SAFETY: the caller passes room for it.
    unsafe { count.write(0) };
    loop {
        if CONTROLS.unplugged() {
            return DISCONNECTED;
        }
        let Some(received) = port.read() else {
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return OK;
            }
            port.wait(left.min(Duration::from_millis(10)));
            continue;
        };
        let raw = Raw::new(&received.frame);
        let (Some(own), Some(raw)) = (own, raw) else {
            continue;
        };
        if received.own && !own {
            continue;
        }
        let flags = u16::from(raw.extended)
            | u16::from(raw.remote) << 1
            | u16::from(received.own) << 2
            | u16::from(raw.brs) << 3
            | u16::from(raw.esi) << 5
            | u16::from(raw.fd) << 6;
        let (kind, len) = if raw.fd {
            (8_u32, u8::try_from(raw.len()).unwrap())
        } else {
            (1, raw.dlc)
        };
        let time = received.time.duration_since(UNIX_EPOCH).unwrap();
        let mut bytes = u64::from(kind.to_le()).to_le_bytes().to_vec();
        bytes.extend(ticks(time).to_ne_bytes());
        bytes.extend(0_u32.to_ne_bytes());
        bytes.extend(raw.id.to_ne_bytes());
        bytes.extend(flags.to_ne_bytes());
        bytes.extend([0, len, 0, 0, 0, 0]);
        bytes.extend(received.frame.data());
        // SAFETY: the caller passes room for a message, and the number.
        unsafe {
            messages
                .read()
                .copy_from_nonoverlapping(bytes.as_ptr(), bytes.len());
            count.write(1);
        }
        return OK;
    }
}

/// Makes a queue for sending.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_CreateCANTxQueue(
    controller: i32,
    configuration: *const u32,
    queue: *mut i32,
) -> u32 {
    let mut driver = driver();
    if driver.port(controller).is_none() {
        return NO_CONFIG;
    }
    // SAFETY: the caller passes a number, and room for one.
    unsafe {
        if configuration.read() != 0 {
            return INVALID;
        }
        queue.write(driver.add(Object::Transmit { controller }));
    }
    OK
}

/// Ends a queue for sending.
#[unsafe(no_mangle)]
pub extern "system" fn OCI_DestroyCANTxQueue(queue: i32) -> u32 {
    driver().remove(queue, |o| matches!(o, Object::Transmit { .. }))
}

fn transmit(queue: i32) -> Option<Arc<Port>> {
    let driver = driver();
    match driver.objects.get(&queue) {
        Some(Object::Transmit { controller }) => driver.port(*controller),
        _ => None,
    }
}

/// Sends one message, without waiting for room.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_WriteCANDataEx(
    queue: i32,
    timeout: i64,
    messages: *const *const u8,
    size: u32,
    _remaining: *mut c_void,
) -> u32 {
    assert_eq!((timeout, size), (0, 1));
    let Some(port) = transmit(queue) else {
        return INVALID_HANDLE;
    };
    if CONTROLS.tx_full() {
        return QUEUE_FULL;
    }
    let mut bytes = [0; 80];
    // SAFETY: the caller passes a message.
    unsafe {
        bytes
            .as_mut_ptr()
            .copy_from_nonoverlapping(messages.read(), 80);
    }
    let number = |at: usize| u32::from_ne_bytes(bytes[at..at + 4].try_into().unwrap());
    let flags = u16::from_ne_bytes([bytes[12], bytes[13]]);
    let has = |bit| flags & bit != 0;
    let fd = match number(0) {
        2 => false,
        9 => true,
        _ => return INVALID,
    };
    let len = bytes[15];
    let dlc = if fd {
        Raw::dlc_of(len.into())
    } else {
        Some(len)
    };
    let raw = dlc.map(|dlc| Raw {
        id: number(8),
        extended: has(1),
        remote: has(2),
        fd,
        brs: has(8),
        esi: has(0x20),
        dlc,
    });
    let frame = raw.and_then(|raw| raw.frame(&bytes[16..]));
    match frame {
        Some(frame) if has(0x40) == fd && port.send(&frame).is_ok() => OK,
        _ => INVALID,
    }
}

/// Empties a queue.
#[unsafe(no_mangle)]
pub extern "system" fn OCI_ResetQueue(queue: i32) -> u32 {
    if transmit(queue).is_none() {
        return INVALID_HANDLE;
    }
    CONTROLS.add("flushed", 1);
    OK
}

/// The text of a code.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn OCI_GetError(
    _handle: i32,
    code: u32,
    text: *mut c_char,
    size: u32,
) -> u32 {
    let known = match code {
        ADAPTED => c"A parameter was adapted.",
        DISCONNECTED => c"The hardware is gone.",
        _ => c"Something is wrong.",
    };
    let bytes = known.to_bytes_with_nul();
    assert!(size as usize >= bytes.len());
    // SAFETY: the caller passes as much room as it says.
    unsafe { text.copy_from_nonoverlapping(bytes.as_ptr().cast(), bytes.len()) };
    OK
}

/// Makes every open controller bus-off.
#[unsafe(no_mangle)]
pub extern "system" fn sim_bus_off() {
    for object in driver().objects.values() {
        if let Object::Controller {
            port: Some(port), ..
        } = object
        {
            port.set_bus_off(true);
        }
    }
}
