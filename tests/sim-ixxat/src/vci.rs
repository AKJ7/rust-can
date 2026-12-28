//! What both simulated VCIs have, written from python-can's binding: two adapters with four
//! channels each, all on one cable.
//!
//! Functions that start with `sim_` are for tests; the real library has nothing like them.
//! Structs are read and written as bytes at their documented offsets, so that a wrong
//! declaration in the backend can't be repeated here.
// A simulator may give up when a test misuses it.
#![allow(clippy::missing_panics_doc)]

use std::collections::BTreeMap;
use std::ffi::c_char;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant, UNIX_EPOCH};

use canbus_core::{ControllerState, ErrorClass, ErrorFrame, Frame, Protocol, ProtocolViolation};
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig, Received};

use super::FD;

sim_core::controls!();

const OK: u32 = 0;
/// For everything that a real one has a code of its own for.
pub const INVALID: u32 = 0xE001_0005;
const INVALID_HANDLE: u32 = 0xE001_0007;
const ACCESS_DENIED: u32 = 0xE001_000A;
const TIMEOUT: u32 = 0xE001_000B;
const NO_MORE_ITEMS: u32 = 0xE001_000F;
const RX_EMPTY: u32 = 0xE001_0012;
const TX_FULL: u32 = 0xE001_0013;
const DISCONNECTED: u32 = 0xE001_0019;

/// Where the data of a message starts, and how much there is.
const HEADER: usize = if FD { 16 } else { 12 };
const DATA: usize = if FD { 64 } else { 8 };

/// Half a millisecond.
const TICK: Duration = Duration::from_micros(500);

/// Adapter and number of a CAN connection.
type Connection = (i64, u32);

/// What a handle stands for.
enum Object {
    List(i64),
    Device(i64),
    Channel {
        connection: Connection,
        port: Option<Arc<Port>>,
        /// The controller started since the last message.
        news: Arc<AtomicBool>,
    },
    Control(Connection),
    Scheduler(Connection, BTreeMap<u32, Cyclic>),
}

struct Cyclic {
    ticks: u16,
    frame: Frame,
    running: Arc<AtomicBool>,
}

#[derive(Default)]
struct Controller {
    /// The handle that may change it.
    owner: Option<usize>,
    mode: u8,
    online: bool,
    bus_off: bool,
}

#[derive(Default)]
struct Driver {
    initialized: bool,
    last: usize,
    objects: BTreeMap<usize, Object>,
    controllers: BTreeMap<Connection, Controller>,
}

static DRIVER: Mutex<Option<Driver>> = Mutex::new(None);

fn with<T>(f: impl FnOnce(&mut Driver) -> T) -> T {
    let mut driver: MutexGuard<'_, _> = DRIVER.lock().unwrap_or_else(PoisonError::into_inner);
    f(driver.get_or_insert_default())
}

impl Driver {
    fn add(&mut self, object: Object) -> usize {
        self.last += 1;
        self.objects.insert(self.last, object);
        CONTROLS.add("open", 1);
        self.last
    }

    /// Tells the channels of a connection what became of its controller.
    fn apply(&mut self, connection: Connection, started: bool) {
        let controller = self.controllers.entry(connection).or_default();
        for object in self.objects.values() {
            if let Object::Channel {
                connection: c,
                port: Some(port),
                news,
            } = object
            {
                if *c == connection {
                    port.set_online(controller.online);
                    port.set_bus_off(controller.bus_off);
                    if started {
                        news.store(true, Ordering::SeqCst);
                    }
                }
            }
        }
    }
}

/// Closes a handle if it is of the right kind.
fn close(handle: usize, right: impl FnOnce(&Object) -> bool) -> u32 {
    with(|driver| {
        if !driver.objects.get(&handle).is_some_and(right) {
            return INVALID_HANDLE;
        }
        driver.objects.remove(&handle);
        for controller in driver.controllers.values_mut() {
            if controller.owner == Some(handle) {
                controller.owner = None;
            }
        }
        CONTROLS.add("open", -1);
        OK
    })
}

/// Has to come first.
#[unsafe(no_mangle)]
pub extern "system" fn vciInitialize() -> u32 {
    with(|driver| driver.initialized = true);
    OK
}

/// The text of a code.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vciFormatErrorA(code: u32, text: *mut c_char, size: u32) {
    let known = match code {
        INVALID_HANDLE => c"The handle is invalid.\r\n",
        DISCONNECTED => c"The device is not connected.\r\n",
        _ => c"The parameter is incorrect.\r\n",
    };
    let bytes = known.to_bytes_with_nul();
    assert!(size as usize >= bytes.len());
    // SAFETY: the caller passes as much room as it says.
    unsafe { text.copy_from_nonoverlapping(bytes.as_ptr().cast(), bytes.len()) };
}

/// Starts a list of the adapters.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vciEnumDeviceOpen(list: *mut usize) -> u32 {
    with(|driver| {
        if !driver.initialized {
            return INVALID;
        }
        // SAFETY: the caller passes room for it.
        unsafe { list.write(driver.add(Object::List(0))) };
        OK
    })
}

/// The next adapter.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vciEnumDeviceNext(list: usize, info: *mut u8) -> u32 {
    with(|driver| {
        let Some(Object::List(position)) = driver.objects.get_mut(&list) else {
            return INVALID_HANDLE;
        };
        if *position == 2 {
            return NO_MORE_ITEMS;
        }
        *position += 1;
        let mut bytes = [0; 304];
        bytes[..8].copy_from_slice(&position.to_ne_bytes());
        bytes[32..40].copy_from_slice(format!("HW10000{position}").as_bytes());
        bytes[48..67].copy_from_slice(b"USB-to-CAN FD (sim)");
        // SAFETY: the caller passes room for it.
        unsafe { info.copy_from_nonoverlapping(bytes.as_ptr(), bytes.len()) };
        OK
    })
}

/// Ends a list.
#[unsafe(no_mangle)]
pub extern "system" fn vciEnumDeviceClose(list: usize) -> u32 {
    close(list, |o| matches!(o, Object::List(_)))
}

/// Opens an adapter.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vciDeviceOpen(id: *const i64, device: *mut usize) -> u32 {
    // SAFETY: the caller passes the number, and room for the handle.
    let id = unsafe { id.read() };
    if !matches!(id, 1 | 2) {
        return INVALID;
    }
    // SAFETY: as above.
    unsafe { device.write(with(|driver| driver.add(Object::Device(id)))) };
    OK
}

/// Closes an adapter.
#[unsafe(no_mangle)]
pub extern "system" fn vciDeviceClose(device: usize) -> u32 {
    close(device, |o| matches!(o, Object::Device(_)))
}

/// Opens something of an adapter's CAN connection.
unsafe fn open(
    device: usize,
    number: u32,
    handle: *mut usize,
    make: impl FnOnce(Connection) -> Object,
) -> u32 {
    with(|driver| {
        let Some(Object::Device(id)) = driver.objects.get(&device) else {
            return INVALID_HANDLE;
        };
        if number >= 4 {
            return INVALID;
        }
        let object = make((*id, number));
        // SAFETY: the caller passes room for it.
        unsafe { handle.write(driver.add(object)) };
        OK
    })
}

/// Opens a channel to a CAN connection. Several can share one.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canChannelOpen(
    device: usize,
    number: u32,
    exclusive: i32,
    channel: *mut usize,
) -> u32 {
    assert_eq!(exclusive, 0);
    let make = |connection| Object::Channel {
        connection,
        port: None,
        news: Arc::default(),
    };
    // SAFETY: passed on to the caller.
    unsafe { open(device, number, channel, make) }
}

/// Closes a channel.
#[unsafe(no_mangle)]
pub extern "system" fn canChannelClose(channel: usize) -> u32 {
    close(channel, |o| matches!(o, Object::Channel { .. }))
}

fn node((device, number): Connection) -> Option<u32> {
    u32::try_from(device * 4).ok().map(|n| n + number)
}

/// Sets the sizes of a channel's queues.
pub fn initialize_channel(channel: usize, rx: u16, rx_at: u16, tx: u16, tx_at: u16) -> u32 {
    if rx == 0 || tx == 0 || (rx_at, tx_at) != (1, 1) {
        return INVALID;
    }
    CONTROLS.set("rx_size", rx);
    CONTROLS.set("tx_size", tx);
    with(|driver| match driver.objects.get_mut(&channel) {
        Some(Object::Channel {
            connection, port, ..
        }) => {
            let config = PortConfig {
                protocol: if FD { Protocol::Fd } else { Protocol::Classic },
                queue_size: rx.into(),
                echo: true,
                node: node(*connection),
            };
            let new = Port::open("cable", config).unwrap();
            new.set_online(false);
            *port = Some(Arc::new(new));
            OK
        }
        _ => INVALID_HANDLE,
    })
}

/// Connects a channel's queues with the controller.
#[unsafe(no_mangle)]
pub extern "system" fn canChannelActivate(channel: usize, on: i32) -> u32 {
    with(|driver| match driver.objects.get(&channel) {
        Some(Object::Channel {
            connection,
            port: Some(_),
            ..
        }) if on == 1 => {
            let connection = *connection;
            driver.apply(connection, false);
            OK
        }
        _ => INVALID_HANDLE,
    })
}

fn port(channel: usize) -> Result<(Arc<Port>, Arc<AtomicBool>), u32> {
    if CONTROLS.unplugged() {
        return Err(DISCONNECTED);
    }
    with(|driver| match driver.objects.get(&channel) {
        Some(Object::Channel {
            port: Some(port),
            news,
            ..
        }) => Ok((Arc::clone(port), Arc::clone(news))),
        _ => Err(INVALID_HANDLE),
    })
}

/// Reads a message if there is one.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canChannelPeekMessage(channel: usize, message: *mut u8) -> u32 {
    let (port, news) = match port(channel) {
        Ok(port) => port,
        Err(code) => return code,
    };
    let write = |info: [u8; 4], id: u32, time: u32, data: &[u8]| {
        let mut bytes = [0; HEADER + DATA];
        bytes[..4].copy_from_slice(&time.to_ne_bytes());
        bytes[HEADER - 8..HEADER - 4].copy_from_slice(&id.to_ne_bytes());
        bytes[HEADER - 4..HEADER].copy_from_slice(&info);
        bytes[HEADER..HEADER + data.len()].copy_from_slice(data);
        // SAFETY: the caller passes room for a message.
        unsafe { message.copy_from_nonoverlapping(bytes.as_ptr(), bytes.len()) };
        OK
    };
    if news.swap(false, Ordering::SeqCst) {
        return write([1, 0, 1, 0], 0, 0, &[1]);
    }
    loop {
        let lost = port.take_overrun();
        let Some(received) = port.read() else {
            return RX_EMPTY;
        };
        let Received { frame, own, .. } = &received;
        let time = received.time.duration_since(UNIX_EPOCH).unwrap();
        #[allow(clippy::cast_possible_truncation)] // the counter starts again
        let time = time.as_micros() as u32;
        let Some(raw) = Raw::new(frame) else {
            let Frame::Error(error) = frame else {
                unreachable!()
            };
            let (kind, value) = match (error.controller_state, error.protocol_violation) {
                (Some(ControllerState::BusOff), _) => (3, 8),
                (Some(ControllerState::Warning), _) => (3, 4),
                (Some(_), _) => (3, 0),
                (_, Some(ProtocolViolation::Stuff)) => (2, 1),
                _ => (2, 7),
            };
            return write([kind, 0, 1, 0], 0, time, &[value]);
        };
        // Those that didn't ask for it are not returned.
        if *own && !take_own(channel) {
            continue;
        }
        let kind = u8::from(raw.fd) << 2 | u8::from(raw.brs) << 3 | u8::from(raw.esi) << 4;
        let flags = u8::from(lost) << 4
            | u8::from(*own) << 5
            | u8::from(raw.remote) << 6
            | u8::from(raw.extended) << 7;
        return write([0, kind, raw.dlc | flags, 0], raw.id, time, frame.data());
    }
}

/// Which of the frames that a channel sent it wants back, in their order.
static OWN: Mutex<BTreeMap<usize, Vec<bool>>> = Mutex::new(BTreeMap::new());

fn own() -> MutexGuard<'static, BTreeMap<usize, Vec<bool>>> {
    OWN.lock().unwrap_or_else(PoisonError::into_inner)
}

fn take_own(channel: usize) -> bool {
    own().get_mut(&channel).unwrap().remove(0)
}

/// Reads a message, or waits for one.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canChannelReadMessage(
    channel: usize,
    millis: u32,
    message: *mut u8,
) -> u32 {
    let end = Instant::now() + Duration::from_millis(millis.into());
    loop {
        // SAFETY: passed on to the caller.
        let code = unsafe { canChannelPeekMessage(channel, message) };
        let left = end.saturating_duration_since(Instant::now());
        if code != RX_EMPTY {
            return code;
        }
        if left.is_zero() {
            return TIMEOUT;
        }
        let Ok((port, _)) = port(channel) else {
            continue;
        };
        port.wait(left.min(Duration::from_millis(10)));
    }
}

/// The frame of a message or a cyclic message, and whether to receive it too.
unsafe fn frame(info: *const u8) -> Option<(Frame, bool)> {
    let mut bytes = [0; 8 + DATA];
    // SAFETY: the caller passes a message from its identifier on.
    unsafe {
        bytes.as_mut_ptr().copy_from_nonoverlapping(info, 8 + DATA);
    }
    let id = u32::from_ne_bytes(bytes[..4].try_into().unwrap());
    let [kind, second, third, accept] = bytes[4..8].try_into().unwrap();
    if (kind, accept, third & 0x10) != (0, 0, 0) || (!FD && second != 0) {
        return None;
    }
    let raw = Raw {
        id,
        extended: third & 0x80 != 0,
        remote: third & 0x40 != 0,
        fd: second & 4 != 0,
        brs: second & 8 != 0,
        esi: second & 0x10 != 0,
        dlc: third & 15,
    };
    Some((raw.frame(&bytes[8..])?, third & 0x20 != 0))
}

/// Sends a message, if there is room in the queue.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canChannelPostMessage(channel: usize, message: *const u8) -> u32 {
    let (port, _) = match port(channel) {
        Ok(port) => port,
        Err(code) => return code,
    };
    if CONTROLS.tx_full() {
        return TX_FULL;
    }
    // SAFETY: the caller passes a message.
    let Some((frame, echo)) = (unsafe { frame(message.add(HEADER - 8)) }) else {
        return INVALID;
    };
    // Together, so that they stay in order.
    let mut own = own();
    if port.send(&frame).is_err() {
        return INVALID;
    }
    own.entry(channel).or_default().push(echo);
    OK
}

/// Opens the controller of a CAN connection.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canControlOpen(
    device: usize,
    number: u32,
    control: *mut usize,
) -> u32 {
    // SAFETY: passed on to the caller.
    unsafe { open(device, number, control, Object::Control) }
}

/// Closes a controller.
#[unsafe(no_mangle)]
pub extern "system" fn canControlClose(control: usize) -> u32 {
    close(control, |o| matches!(o, Object::Control(_)))
}

/// Calls this if nobody else set up the controller.
fn own_control(control: usize, f: impl FnOnce(&mut Controller) -> u32, started: bool) -> u32 {
    with(|driver| {
        let Some(Object::Control(connection)) = driver.objects.get(&control) else {
            return INVALID_HANDLE;
        };
        let connection = *connection;
        let controller = driver.controllers.entry(connection).or_default();
        if *controller.owner.get_or_insert(control) != control {
            return ACCESS_DENIED;
        }
        let code = f(controller);
        driver.apply(connection, started);
        code
    })
}

/// Sets the mode and the bitrate of a controller.
pub fn initialize_control(control: usize, mode: u8, settings: &[(&str, i64)]) -> u32 {
    let set = |controller: &mut Controller| {
        if controller.online || mode.trailing_zeros() >= 2 {
            return INVALID;
        }
        controller.mode = mode;
        CONTROLS.set("mode", mode);
        CONTROLS.set("listen_only", mode >> 3 & 1);
        for (name, value) in settings {
            CONTROLS.set(name, *value);
        }
        OK
    };
    own_control(control, set, false)
}

/// Goes on or off the bus.
#[unsafe(no_mangle)]
pub extern "system" fn canControlStart(control: usize, on: i32) -> u32 {
    let start = |controller: &mut Controller| {
        if controller.mode == 0 {
            return INVALID;
        }
        controller.online = on == 1;
        controller.bus_off = false;
        OK
    };
    own_control(control, start, on == 1)
}

/// Goes back to having no mode.
#[unsafe(no_mangle)]
pub extern "system" fn canControlReset(control: usize) -> u32 {
    let reset = |controller: &mut Controller| {
        *controller = Controller {
            owner: controller.owner,
            ..Controller::default()
        };
        OK
    };
    own_control(control, reset, false)
}

/// What a controller can do.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canControlGetCaps(_control: usize, capabilities: *mut u32) -> u32 {
    let numbers = if FD {
        // The 16 numbers in the middle are limits.
        let clocks = [80_000_000, 80, 80_000_000, 40_000, 60_000, 0, 0, 0];
        [&[0, 0x60CA, 80_000_000][..], &[0; 16], &clocks].concat()
    } else {
        vec![0, 0xCA, 8_000_000, 8, 4000, 60_000, 0, 0]
    };
    // SAFETY: the caller passes room for all.
    unsafe { capabilities.copy_from_nonoverlapping(numbers.as_ptr(), numbers.len()) };
    OK
}

/// The state of a controller.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canControlGetStatus(control: usize, status: *mut u32) -> u32 {
    with(|driver| {
        let Some(Object::Control(connection)) = driver.objects.get(&control) else {
            return INVALID_HANDLE;
        };
        let controller = &driver.controllers[connection];
        let mut numbers = [u32::from(controller.mode); if FD { 10 } else { 2 }];
        *numbers.last_mut().unwrap() = u32::from(controller.bus_off) << 3 | 1;
        // SAFETY: the caller passes room for all.
        unsafe { status.copy_from_nonoverlapping(numbers.as_ptr(), numbers.len()) };
        OK
    })
}

/// Opens the scheduler of a CAN connection.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canSchedulerOpen(
    device: usize,
    number: u32,
    scheduler: *mut usize,
) -> u32 {
    let make = |connection| Object::Scheduler(connection, BTreeMap::new());
    // SAFETY: passed on to the caller.
    unsafe { open(device, number, scheduler, make) }
}

/// Closes a scheduler, which stops its messages.
#[unsafe(no_mangle)]
pub extern "system" fn canSchedulerClose(scheduler: usize) -> u32 {
    with(|driver| {
        if let Some(Object::Scheduler(_, messages)) = driver.objects.get(&scheduler) {
            for message in messages.values() {
                message.running.store(false, Ordering::SeqCst);
            }
        }
    });
    close(scheduler, |o| matches!(o, Object::Scheduler(..)))
}

fn scheduler(handle: usize, f: impl FnOnce(Connection, &mut BTreeMap<u32, Cyclic>) -> u32) -> u32 {
    with(|driver| match driver.objects.get_mut(&handle) {
        Some(Object::Scheduler(connection, messages)) => f(*connection, messages),
        _ => INVALID_HANDLE,
    })
}

/// Lets a scheduler send.
#[unsafe(no_mangle)]
pub extern "system" fn canSchedulerActivate(handle: usize, on: i32) -> u32 {
    scheduler(handle, |_, _| if on == 1 { OK } else { INVALID })
}

/// Adds a message to the list.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canSchedulerAddMessage(
    handle: usize,
    message: *const u8,
    index: *mut u32,
) -> u32 {
    // SAFETY: the caller passes a cyclic message.
    let (ticks, increment) = unsafe {
        let start = message.cast::<[u8; 4]>().read();
        (
            u16::from_ne_bytes([start[0], start[1]]),
            [start[2], start[3]],
        )
    };
    // SAFETY: as above.
    let frame = unsafe { frame(message.add(4)) };
    let Some((frame, false)) = frame else {
        return INVALID;
    };
    if ticks == 0 || increment != [0; 2] {
        return INVALID;
    }
    CONTROLS.set("ticks", ticks);
    CONTROLS.add("scheduled", 1);
    scheduler(handle, |_, messages| {
        let new = messages.keys().last().map_or(0, |last| last + 1);
        messages.insert(
            new,
            Cyclic {
                ticks,
                frame,
                running: Arc::default(),
            },
        );
        // SAFETY: the caller passes room for it.
        unsafe { index.write(new) };
        OK
    })
}

/// Sends a message in the list periodically, so many times; 0 for no end.
#[unsafe(no_mangle)]
pub extern "system" fn canSchedulerStartMessage(handle: usize, index: u32, count: u16) -> u32 {
    CONTROLS.set("count", count);
    scheduler(handle, |connection, messages| {
        let Some(message) = messages.get(&index) else {
            return INVALID;
        };
        message.running.store(true, Ordering::SeqCst);
        let (frame, running) = (message.frame.clone(), Arc::clone(&message.running));
        let period = TICK * message.ticks.into();
        let port = Port::open(
            "cable",
            PortConfig {
                protocol: Protocol::Fd,
                queue_size: 0,
                echo: false,
                node: node(connection),
            },
        )
        .unwrap();
        thread::spawn(move || {
            let mut next = Instant::now();
            let mut sent = 0;
            while running.load(Ordering::SeqCst) && (count == 0 || sent < count) {
                port.send(&frame).unwrap();
                sent = sent.saturating_add(1);
                next += period;
                thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        });
        OK
    })
}

/// Stops a message and takes it off the list.
#[unsafe(no_mangle)]
pub extern "system" fn canSchedulerRemMessage(handle: usize, index: u32) -> u32 {
    scheduler(handle, |_, messages| match messages.remove(&index) {
        Some(message) => {
            message.running.store(false, Ordering::SeqCst);
            OK
        }
        None => INVALID,
    })
}

/// Lets every channel see an error: 0 is a stuff error, 1 the warning limit, 2 bus-off, which
/// the first adapter's first controller then is.
#[unsafe(no_mangle)]
pub extern "system" fn sim_error(kind: u32) {
    let error = match kind {
        0 => {
            ErrorFrame::new(ErrorClass::PROTOCOL).with_protocol_violation(ProtocolViolation::Stuff)
        }
        1 => {
            ErrorFrame::new(ErrorClass::CONTROLLER).with_controller_state(ControllerState::Warning)
        }
        _ => ErrorFrame::new(ErrorClass::BUS_OFF).with_controller_state(ControllerState::BusOff),
    };
    with(|driver| {
        for object in driver.objects.values() {
            if let Object::Channel {
                port: Some(port), ..
            } = object
            {
                port.inject(error);
            }
        }
        if kind == 2 {
            driver.controllers.get_mut(&(1, 0)).unwrap().bus_off = true;
            driver.apply((1, 0), false);
        }
    });
}
