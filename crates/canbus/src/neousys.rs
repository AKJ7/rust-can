//! The CAN ports of Neousys's embedded computers, such as the POC-551VTC, through their
//! `WDT_DIO` library.
//!
//! The library comes with the computer's driver, for Windows and Linux.
//!
//! The interface name is `neousys`, and the channel is the number of the port, `0` by
//! default. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `device` | 0 | only for the description of the bus, as in python-can |
//! | `library` | | the path of the library; else `RUST_CAN_NEOUSYS_LIBRARY` |
//!
//! - **Bitrates** default to 500 kbit/s. An exact timing can't be set.
//! - **Times** are the computer's, of when the library handed the message over.
//! - **Errors** and changes of the controller's state are messages with error frames.
//!
//! Ported from python-can's `neousys`, with these differences:
//!
//! - python-can sends every frame as a standard data frame, as it doesn't tell the library
//!   about extended identifiers and remote frames.
//! - python-can registers its functions for port 0, whichever is opened. The computers it was
//!   tried on have no other. Here, they are registered for the one that is opened.
//! - python-can only logs lost messages and the controller's state.
#![allow(unsafe_code)]

use std::collections::VecDeque;
use std::ffi::c_uint;
use std::sync::{Arc, Condvar, Mutex, PoisonError};
use std::time::Duration;

use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{
    Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, flags, lock, new_state, violation,
};
use crate::{
    Bus, BusConfig, BusState, Capabilities, ControllerState, Error, ErrorKind, Frame, Message,
    Options, ProtocolViolation, Result,
};

const EXTENDED: u16 = 0x04;
const REMOTE: u16 = 0x40;
const DATA_LOST: u16 = 0x100;
const USE_ID_FILTER: u32 = 0x08;

const STATUS_BUS_OFF: u32 = 0x80;
const STATUS_WARNING: u32 = 0x40;
const STATUS_PASSIVE: u32 = 0x20;
const STATUS_LAST_ERROR: u32 = 0x07;

/// How many messages wait for the program.
const QUEUE_SIZE: usize = 65_536;

#[repr(C)]
struct Setup {
    bitrate: u32,
    receive: u32,
    id: u32,
    mask: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct RawMessage {
    id: u32,
    flags: u16,
    extra: u8,
    len: u8,
    data: [u8; 8],
}

type ReceivedFn = unsafe extern "C" fn(*const RawMessage, c_uint);
type StatusFn = extern "C" fn(c_uint);

crate::vendor_library! {
    struct Api("Neousys's WDT_DIO") {
        env: "RUST_CAN_NEOUSYS_LIBRARY",
        names: ["WDT_DIO.dll", "libwdt_dio.so"],
        locations: [],
        abi: "system",
        required {
            fn CAN_RegisterReceived(channel: c_uint, received: ReceivedFn) -> i32;
            fn CAN_RegisterStatus(channel: c_uint, status: StatusFn) -> i32;
            fn CAN_Setup(channel: c_uint, setup: *const Setup, size: c_uint) -> i32;
            fn CAN_Start(channel: c_uint) -> i32;
            fn CAN_Send(channel: c_uint, message: *const RawMessage, size: c_uint) -> i32;
            fn CAN_Stop(channel: c_uint) -> i32;
        }
    }
}

/// What the library's thread leaves for the program.
#[derive(Default)]
struct Inbox {
    state: Mutex<InboxState>,
    arrived: Condvar,
}

#[derive(Default)]
struct InboxState {
    /// With whether others were lost before it.
    messages: VecDeque<(Message, bool)>,
    /// There was no room.
    lost: bool,
    status: u32,
}

impl Inbox {
    fn push(&self, frame: Frame, lost: bool) {
        let mut state = lock(&self.state);
        if state.messages.len() >= QUEUE_SIZE {
            state.lost = true;
            return;
        }
        let lost = std::mem::take(&mut state.lost) || lost;
        state.messages.push_back((Message::now(frame), lost));
        self.arrived.notify_one();
    }

    fn received(&self, m: &RawMessage) {
        let frame = RawFrame {
            id: m.id,
            extended: m.flags & EXTENDED != 0,
            remote: m.flags & REMOTE != 0,
            fd: false,
            brs: false,
            esi: false,
            len: m.len.into(),
            data: &m.data,
        };
        match frame.build() {
            Ok(frame) => self.push(frame, m.flags & DATA_LOST != 0),
            Err(e) => log::debug!("neousys: {e}"),
        }
    }

    fn status(&self, status: u32) {
        let before = std::mem::replace(&mut lock(&self.state).status, status);
        let state = controller_state(status);
        if state != controller_state(before) {
            self.push(new_state(state).into(), false);
        }
        let last = match status & STATUS_LAST_ERROR {
            1 => ProtocolViolation::Stuff,
            2 => ProtocolViolation::Form,
            3 => ProtocolViolation::Ack,
            4 => ProtocolViolation::Bit1,
            5 => ProtocolViolation::Bit0,
            6 => ProtocolViolation::Crc,
            _ => return,
        };
        self.push(violation(last).into(), false);
    }
}

fn controller_state(status: u32) -> ControllerState {
    if status & STATUS_BUS_OFF != 0 {
        ControllerState::BusOff
    } else if status & STATUS_PASSIVE != 0 {
        ControllerState::Passive
    } else if status & STATUS_WARNING != 0 {
        ControllerState::Warning
    } else {
        ControllerState::Active
    }
}

/// How many buses there can be at once.
const PLACES: usize = 64;

/// The library doesn't say which bus it calls a function for, so each has functions of its
/// own, which look here.
static INBOXES: [Mutex<Option<Arc<Inbox>>>; PLACES] = [const { Mutex::new(None) }; PLACES];

unsafe extern "C" fn received<const PLACE: usize>(message: *const RawMessage, _size: c_uint) {
    // SAFETY: the library passes a message, or perhaps null.
    let (Some(message), Some(inbox)) = (unsafe { message.as_ref() }, &*lock(&INBOXES[PLACE]))
    else {
        return;
    };
    inbox.received(message);
}

extern "C" fn status<const PLACE: usize>(status: c_uint) {
    if let Some(inbox) = &*lock(&INBOXES[PLACE]) {
        inbox.status(status);
    }
}

macro_rules! functions {
    ($($tens:literal)*) => {
        [$(
            functions!(@ $tens, 0), functions!(@ $tens, 1), functions!(@ $tens, 2),
            functions!(@ $tens, 3), functions!(@ $tens, 4), functions!(@ $tens, 5),
            functions!(@ $tens, 6), functions!(@ $tens, 7),
        )*]
    };
    (@ $tens:literal, $ones:literal) => {
        (received::<{ $tens * 8 + $ones }>, status::<{ $tens * 8 + $ones }>)
    };
}

const FUNCTIONS: [(ReceivedFn, StatusFn); PLACES] = functions!(0 1 2 3 4 5 6 7);

/// One of [`INBOXES`], for as long as a bus is open.
struct Place(usize);

impl Place {
    fn take(inbox: &Arc<Inbox>) -> Result<Self> {
        for (number, place) in INBOXES.iter().enumerate() {
            let mut place = lock(place);
            if place.is_none() {
                *place = Some(Arc::clone(inbox));
                return Ok(Self(number));
            }
        }
        Err(Error::new(
            ErrorKind::Initialization,
            format!("{PLACES} Neousys buses are open already"),
        ))
    }
}

impl Drop for Place {
    fn drop(&mut self) {
        *lock(&INBOXES[self.0]) = None;
    }
}

/// Stops the port, once it is started.
struct Port {
    api: &'static Api,
    number: u32,
}

impl Drop for Port {
    fn drop(&mut self) {
        // SAFETY: a plain number.
        unsafe { (self.api.CAN_Stop)(self.number) };
    }
}

struct Neousys {
    inbox: Arc<Inbox>,
    /// Stopped before its functions lose their inbox.
    port: Port,
    _place: Place,
}

fn size<T>() -> c_uint {
    c_uint::try_from(size_of::<T>()).unwrap_or(0)
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let basics = Basics::new(config, &mut options)?;
    let device: u32 = options.int("device")?.unwrap_or(0);
    options.finish();
    basics.refuse("Neousys's library", true, true, true)?;
    let channel = match config.channel.trim() {
        "" => "0",
        channel => channel,
    };
    let number: u32 = channel.parse().map_err(|_| {
        let message = format!("`{channel}` is not the number of a CAN port");
        Error::new(ErrorKind::InvalidInput, message)
    })?;
    let api = Api::load(basics.library.as_deref())?;
    let inbox = Arc::<Inbox>::default();
    let place = Place::take(&inbox)?;
    // It returns 0 for a failure, and doesn't say why.
    let checked = |doing: &str, result: i32| {
        if result == 0 {
            let message = format!("can't {doing} Neousys's CAN port {number}");
            return Err(Error::new(ErrorKind::Initialization, message));
        }
        Ok(())
    };
    let (received, status) = FUNCTIONS[place.0];
    // SAFETY: the functions are there forever.
    let result = unsafe { (api.CAN_RegisterReceived)(number, received) };
    checked("receive from", result)?;
    // SAFETY: as above.
    let result = unsafe { (api.CAN_RegisterStatus)(number, status) };
    checked("watch", result)?;
    let setup = Setup {
        bitrate: basics.bitrate,
        // With a mask of zeros, so everything.
        receive: USE_ID_FILTER,
        id: 0,
        mask: 0,
    };
    // SAFETY: the setup is only read, and as large as it says.
    let result = unsafe { (api.CAN_Setup)(number, &raw const setup, size::<Setup>()) };
    checked("set up", result)?;
    // SAFETY: a plain number.
    let result = unsafe { (api.CAN_Start)(number) };
    checked("start", result)?;
    let port = Port { api, number };

    let mut info = basics.info(
        "neousys",
        channel,
        Capabilities::CONFIGURE | Capabilities::ERROR_FRAMES,
    );
    info.device = Some(format!("Neousys device {device}"));
    let driver = Neousys {
        inbox,
        port,
        _place: place,
    };
    Ok(Box::new(DriverBus::new(info, false, driver)))
}

impl Driver for Neousys {
    const TELLS_LOSSES: bool = true;
    const KNOWS_WHY: bool = false;

    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let message = RawMessage {
            id: frame.id,
            flags: flags(&[(frame.extended, EXTENDED), (frame.remote, REMOTE)]),
            extra: 0,
            len: frame.len,
            data: frame.classic_data(),
        };
        let Port { api, number } = self.port;
        // SAFETY: the port is open, and the message is only read, and as large as it says.
        let sent = unsafe { (api.CAN_Send)(number, &raw const message, size::<RawMessage>()) };
        Ok(sent != 0)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let state = lock(&self.inbox.state);
        let (mut state, _) = self
            .inbox
            .arrived
            .wait_timeout_while(state, wait, |s| s.messages.is_empty())
            .unwrap_or_else(PoisonError::into_inner);
        Ok(match state.messages.pop_front() {
            Some((message, false)) => Reading::Message(message),
            Some((message, true)) => Reading::AfterLoss(message),
            None => Reading::Empty,
        })
    }

    fn state(&self) -> Result<BusState> {
        Ok(controller_state(lock(&self.inbox.state).status).into())
    }
}

/// The library doesn't list its ports. Those computers have one.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    Api::load(None)?;
    let config = BusConfig::new("neousys", "0");
    Ok(vec![Detected::new(config, "Neousys CAN port 0")])
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Api::load(None)?.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;

    /// As python-can declares them.
    #[test]
    fn layout() {
        assert_eq!(size::<Setup>(), 16);
        assert_eq!(size::<RawMessage>(), 16);
        assert_eq!(offset_of!(RawMessage, flags), 4);
        assert_eq!(offset_of!(RawMessage, len), 7);
        assert_eq!(offset_of!(RawMessage, data), 8);
    }
}
