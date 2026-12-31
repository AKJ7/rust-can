//! [`TcClient`]: an implement on a task controller.

use alloc::collections::{BTreeMap, VecDeque};
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;

use super::{Ddop, DdopError, Trigger, earliest, filled, is_refusal, working_set_master};
use crate::{J1939Message, Pgn};

const PROCESS_DATA: Pgn = Pgn::known(0xCB00);

// The low half of the first byte. The high half has the part, or says more.
const CAPABILITIES: u8 = 0x0;
const DESCRIPTOR: u8 = 0x1;
const REQUEST_VALUE: u8 = 0x2;
const VALUE: u8 = 0x3;
const TIME_INTERVAL: u8 = 0x4;
const DISTANCE_INTERVAL: u8 = 0x5;
const ABOVE: u8 = 0x6;
const BELOW: u8 = 0x7;
const CHANGE: u8 = 0x8;
const SET_AND_ACKNOWLEDGE: u8 = 0xA;
const ACKNOWLEDGE: u8 = 0xD;
const STATUS: u8 = 0xE;

// Whole first bytes
const REQUEST_VERSION: u8 = 0x00;
const VERSION: u8 = 0x10;
const REQUEST_STRUCTURE_LABEL: u8 = 0x01;
const STRUCTURE_LABEL: u8 = 0x11;
const REQUEST_LOCALIZATION_LABEL: u8 = 0x21;
const LOCALIZATION_LABEL: u8 = 0x31;
const REQUEST_TRANSFER: u8 = 0x41;
const REQUEST_TRANSFER_ANSWER: u8 = 0x51;
const TRANSFER: u8 = 0x61;
const TRANSFER_ANSWER: u8 = 0x71;
const ACTIVATE: u8 = 0x81;
const ACTIVATE_ANSWER: u8 = 0x91;
const DELETE: u8 = 0xA1;
const DELETE_ANSWER: u8 = 0xB1;
const CLIENT_STATUS: u8 = 0xFF;

/// Asks for all values that are there by default.
const DEFAULT_DATA: u16 = 0xDFFF;

// Why a value was not taken over, as bits
const UNKNOWN_ELEMENT: u8 = 0x02;
const UNKNOWN_DDI: u8 = 0x04;
const UNSUPPORTED_TRIGGER: u8 = 0x08;
const NOT_SETTABLE: u8 = 0x10;

/// The version of the standard that the client follows.
const OUR_VERSION: u8 = 4;
/// How long to wait after the start, and without a status until the task controller is gone.
const LONG: Duration = Duration::from_secs(6);
/// Between two of the implement's status messages, and how long to wait for answers.
const SHORT: Duration = Duration::from_secs(2);
/// When to try again after the task controller refused the pool.
const RETRY: Duration = Duration::from_secs(60);

/// What a task controller can do, or what the implement can.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Capabilities {
    /// The version of the standard: 3 for the first complete edition, 4 for the second.
    pub version: u8,
    /// What is supported, as bits: 0 documentation, 1 and 2 control by position (without and
    /// with values for it), 3 control by another implement, 4 section control.
    pub options: u8,
    /// How many booms section control can have.
    pub booms: u8,
    /// How many sections it can have.
    pub sections: u8,
    /// How many channels control by position can have.
    pub channels: u8,
}

impl Default for Capabilities {
    fn default() -> Self {
        Self::DOCUMENTATION
    }
}

impl Capabilities {
    /// Of an implement whose values are only recorded.
    pub const DOCUMENTATION: Self = Self {
        version: OUR_VERSION,
        options: 1,
        booms: 0,
        sections: 0,
        channels: 0,
    };

    /// Also with section control.
    #[must_use]
    pub const fn with_section_control(mut self, booms: u8, sections: u8) -> Self {
        self.options |= 0x10;
        self.booms = booms;
        self.sections = sections;
        self
    }

    /// Also with control by position.
    #[must_use]
    pub const fn with_position_control(mut self, channels: u8) -> Self {
        self.options |= 0x04;
        self.channels = channels;
        self
    }
}

/// Why there is no connection to the task controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum TcError {
    /// It didn't send its status, or didn't answer.
    Timeout,
    /// It doesn't have enough memory for the pool.
    OutOfMemory,
    /// The pool didn't arrive.
    TransferFailed,
    /// It doesn't want the messages of this node.
    Refused,
    /// It doesn't accept the pool.
    InvalidPool {
        /// What is wrong, as bits: 0 errors in the pool, 1 out of memory, 2 something else, 3 it
        /// has another pool with the same structure label.
        error: u8,
        /// What is wrong with an object, as bits: 0 something in it isn't supported, 1 an object
        /// is missing, 2 something else, 3 the pool was deleted.
        object_error: u8,
        /// The object with the error, or 65535.
        object: u16,
        /// The one that it is in, or 65535.
        parent: u16,
    },
}

impl fmt::Display for TcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout => f.write_str("the task controller didn't answer in time"),
            Self::OutOfMemory => f.write_str("the task controller has not enough memory"),
            Self::TransferFailed => f.write_str("the device description didn't arrive"),
            Self::Refused => f.write_str("the task controller refuses the messages"),
            Self::InvalidPool {
                error,
                object_error,
                object,
                parent,
            } => write!(
                f,
                "the task controller refuses the device description: object {object} in \
                 {parent}, errors {error:#04X} and {object_error:#04X}"
            ),
        }
    }
}

impl core::error::Error for TcError {}

/// What a [`TcClient`] has to say.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum TcEvent {
    /// The task controller knows the implement, and can do this.
    Connected(Capabilities),
    /// There is no connection any more, or it didn't come about. The client tries again.
    Disconnected(TcError),
    /// A task was started or stopped.
    Task {
        /// Whether one is active.
        active: bool,
    },
    /// The task controller sets a value that can be set. Call [`TcClient::set_value`] once it is
    /// so.
    ValueSet {
        /// The number of the part.
        element: u16,
        /// Which value: a number of ISO's data dictionary.
        ddi: u16,
        /// The value.
        value: i32,
    },
    /// The task controller wants a value that [`TcClient::set_value`] wasn't called for yet. It
    /// is sent with the next call.
    ValueMissing {
        /// The number of the part.
        element: u16,
        /// Which value.
        ddi: u16,
    },
    /// The task controller wants the values that are there by default. The client has sent those
    /// it has. [`TcClient::measure`] can say when to send them again.
    DefaultsRequested,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Before the first call, so without a time.
    New,
    Off(Duration),
    AwaitStatus,
    AwaitVersion(Duration),
    /// The task controller may ask for the implement's version too, or not.
    AwaitVersionRequest(Duration),
    AwaitStructureLabel(Duration),
    AwaitLocalizationLabel(Duration),
    AwaitDelete(Duration),
    AwaitTransferRequest(Duration),
    /// The pool is on its way. That takes as long as it takes.
    Upload,
    AwaitTransfer(Duration),
    AwaitActivation(Duration),
    Connected,
}

impl State {
    const fn deadline(self) -> Option<Duration> {
        match self {
            Self::Off(until)
            | Self::AwaitVersion(until)
            | Self::AwaitVersionRequest(until)
            | Self::AwaitStructureLabel(until)
            | Self::AwaitLocalizationLabel(until)
            | Self::AwaitDelete(until)
            | Self::AwaitTransferRequest(until)
            | Self::AwaitTransfer(until)
            | Self::AwaitActivation(until) => Some(until),
            Self::New | Self::AwaitStatus | Self::Upload | Self::Connected => None,
        }
    }
}

/// The part, and which of its values.
type Key = (u16, u16);

/// When to send a value.
#[derive(Debug, Clone, Copy)]
enum Measurement {
    Every {
        interval: Duration,
        next: Duration,
    },
    /// Once each time that it gets above this.
    Above {
        limit: i32,
        passed: bool,
    },
    /// Once each time that it gets below this.
    Below {
        limit: i32,
        passed: bool,
    },
    /// When it is this far from the last one sent.
    Change {
        by: u32,
        last: Option<i32>,
    },
}

impl Measurement {
    /// Of the same kind, there is only one for a value.
    const fn kind(self) -> u8 {
        match self {
            Self::Every { .. } => TIME_INTERVAL,
            Self::Above { .. } => ABOVE,
            Self::Below { .. } => BELOW,
            Self::Change { .. } => CHANGE,
        }
    }

    /// Whether to send a value that has changed to this.
    fn is_due(&mut self, value: i32) -> bool {
        let (is_past, is_back, passed) = match self {
            Self::Every { .. } => return false,
            Self::Change { by, last } => {
                let due = last.is_none_or(|last| last != value && last.abs_diff(value) >= *by);
                if due {
                    *last = Some(value);
                }
                return due;
            }
            Self::Above { limit, passed } => (value > *limit, value < *limit, passed),
            Self::Below { limit, passed } => (value < *limit, value > *limit, passed),
        };
        let due = is_past && !*passed;
        *passed = is_past || *passed && !is_back;
        due
    }
}

/// Connects an implement to a task controller, which plans and records the work on a field.
///
/// It looks for a task controller, uploads a [`Ddop`] unless it is there already, and keeps the
/// connection alive. It has the newest value of all process data, from [`TcClient::set_value`],
/// and sends one when the task controller asks for it, or when it is due as the task controller
/// wants it: at an interval, after a change, or when it crosses a limit.
///
/// It does nothing by itself, see [`Node`](crate::Node). [`Implement`](super::Implement) runs it.
#[derive(Debug)]
pub struct TcClient {
    pool: Vec<u8>,
    description: Ddop,
    ours: Capabilities,
    theirs: Option<Capabilities>,
    state: State,
    tc: Option<u8>,
    last_status: Duration,
    active: bool,
    /// When to send the status.
    next_status: Option<Duration>,
    uploads: u32,
    values: BTreeMap<Key, i32>,
    /// Those to send as soon as they are there.
    missing: Vec<Key>,
    measurements: BTreeMap<(Key, u8), Measurement>,
    outbox: VecDeque<J1939Message>,
    events: VecDeque<TcEvent>,
}

impl TcClient {
    /// With a device description in its binary form, from [`Ddop::encode`] or a file.
    ///
    /// # Errors
    ///
    /// What [`Ddop::decode`] or [`Ddop::check`] finds.
    pub fn new(pool: impl Into<Vec<u8>>) -> Result<Self, DdopError> {
        let pool = pool.into();
        let description = Ddop::decode(&pool)?;
        description.check()?;
        Ok(Self {
            pool,
            description,
            ours: Capabilities::DOCUMENTATION,
            theirs: None,
            state: State::New,
            tc: None,
            last_status: Duration::ZERO,
            active: false,
            next_status: None,
            uploads: 0,
            values: BTreeMap::new(),
            missing: Vec::new(),
            measurements: BTreeMap::new(),
            outbox: VecDeque::new(),
            events: VecDeque::new(),
        })
    }

    /// Says what the implement can do. By default, it is [`Capabilities::DOCUMENTATION`].
    #[must_use]
    pub const fn with_capabilities(mut self, capabilities: Capabilities) -> Self {
        self.ours = capabilities;
        self
    }

    /// The device description.
    pub const fn description(&self) -> &Ddop {
        &self.description
    }

    /// Whether the task controller knows the implement.
    pub fn is_connected(&self) -> bool {
        self.state == State::Connected
    }

    /// The address of the task controller.
    pub const fn task_controller(&self) -> Option<u8> {
        self.tc
    }

    /// The newest value of some process data. It is sent if that is due.
    pub fn set_value(&mut self, element: u16, ddi: u16, value: i32) {
        let key = (element, ddi);
        self.values.insert(key, value);
        if !self.is_connected() {
            return;
        }
        let before = self.missing.len();
        self.missing.retain(|other| *other != key);
        let mut due = self.missing.len() < before;
        for kind in [ABOVE, BELOW, CHANGE] {
            if let Some(measurement) = self.measurements.get_mut(&(key, kind)) {
                due |= measurement.is_due(value);
            }
        }
        if due {
            self.send_value(key, value);
        }
    }

    /// Says when to send a value, as the task controller can too: with [`Trigger::Time`] each so
    /// many milliseconds, with [`Trigger::Change`] after a change by so much. This is meant for
    /// [`TcEvent::DefaultsRequested`]. Others do nothing. It ends with the connection.
    pub fn measure(&mut self, element: u16, ddi: u16, trigger: Trigger, by: u32, now: Duration) {
        let kind = match trigger {
            Trigger::Time => TIME_INTERVAL,
            Trigger::Change => CHANGE,
            Trigger::Distance | Trigger::Threshold | Trigger::Total => return,
        };
        let by = i32::try_from(by).unwrap_or(i32::MAX);
        self.start_measurement((element, ddi), kind, by, now);
    }

    fn start_measurement(&mut self, key: Key, kind: u8, number: i32, now: Duration) {
        if !self.is_connected() {
            return;
        }
        let by = u32::try_from(number).unwrap_or(0);
        let mut measurement = match kind {
            // Without an interval, there is nothing to do.
            TIME_INTERVAL if by == 0 => {
                self.measurements.remove(&(key, kind));
                return;
            }
            TIME_INTERVAL => Measurement::Every {
                interval: Duration::from_millis(by.into()),
                next: now,
            },
            ABOVE => Measurement::Above {
                limit: number,
                passed: false,
            },
            BELOW => Measurement::Below {
                limit: number,
                passed: false,
            },
            _ => Measurement::Change { by, last: None },
        };
        if let Some(&value) = self.values.get(&key) {
            if measurement.is_due(value) {
                self.send_value(key, value);
            }
        }
        self.measurements
            .insert((key, measurement.kind()), measurement);
    }

    /// The next message to send, if there is one. Call [`TcClient::on_sent`] when it was sent.
    pub fn poll_transmit(&mut self) -> Option<J1939Message> {
        self.outbox.pop_front()
    }

    /// Says that a message arrived, or didn't. Only that with the device description matters,
    /// which is long, but others do no harm.
    pub fn on_sent(&mut self, message: &J1939Message, arrived: bool, now: Duration) {
        if message.pgn != PROCESS_DATA || message.data.first() != Some(&TRANSFER) {
            return;
        }
        // A new one can only begin when that of a lost connection has ended.
        self.uploads = self.uploads.saturating_sub(1);
        if self.state != State::Upload {
            return;
        }
        if !arrived {
            self.disconnect(TcError::TransferFailed, now);
        } else if self.uploads == 0 {
            self.state = State::AwaitTransfer(now.saturating_add(SHORT));
        }
    }

    /// What happened, if something did.
    pub fn poll_event(&mut self) -> Option<TcEvent> {
        self.events.pop_front()
    }

    /// When to call [`TcClient::on_timeout`] at the latest.
    pub fn next_wakeup(&self) -> Option<Duration> {
        let gone = self.tc.map(|_| self.last_status.saturating_add(LONG));
        let measurements = self.measurements.values().filter_map(|m| match m {
            Measurement::Every { next, .. } => Some(*next),
            _ => None,
        });
        let new = (self.state == State::New).then_some(Duration::ZERO);
        let measurement = measurements.min();
        earliest([
            new,
            self.state.deadline(),
            gone,
            self.next_status,
            measurement,
        ])
    }

    /// Does what is due.
    pub fn on_timeout(&mut self, now: Duration) {
        if self.tc.is_some() && now >= self.last_status.saturating_add(LONG) {
            self.tc = None;
            if !matches!(self.state, State::Off(_) | State::New | State::AwaitStatus) {
                self.disconnect(TcError::Timeout, now);
            }
        }
        let is_due = self.state.deadline().is_some_and(|until| now >= until);
        match self.state {
            // Others need some time after the start too.
            State::New => self.state = State::Off(now.saturating_add(LONG)),
            State::Off(_) if is_due => self.state = State::AwaitStatus,
            State::AwaitVersionRequest(_) if is_due => self.ask_for_label(now),
            _ if is_due => self.disconnect(TcError::Timeout, now),
            _ => {}
        }
        if self.next_status.is_some_and(|due| now >= due) {
            self.send_status(now);
        }
        let mut due = Vec::new();
        for ((key, _), measurement) in &mut self.measurements {
            if let Measurement::Every { interval, next } = measurement {
                if now >= *next {
                    // On a grid, unless this comes much too late.
                    *next = next.saturating_add(*interval);
                    if *next <= now {
                        *next = now.saturating_add(*interval);
                    }
                    due.extend(self.values.get(key).map(|&value| (*key, value)));
                }
            }
        }
        for (key, value) in due {
            self.send_value(key, value);
        }
    }

    /// Takes a received message. Those of others are ignored.
    pub fn on_message(&mut self, message: &J1939Message, now: Duration) {
        if is_refusal(message, PROCESS_DATA) {
            let is_on = !matches!(self.state, State::New | State::Off(_) | State::AwaitStatus);
            if is_on && Some(message.source) == self.tc {
                self.disconnect(TcError::Refused, now);
            }
            return;
        }
        // Shorter ones are invalid.
        if message.pgn != PROCESS_DATA || message.data.len() < 8 {
            return;
        }
        let data = &message.data[..];
        if data[0] & 0xF == STATUS && message.destination.is_none() {
            self.on_status(message.source, data, now);
        } else if Some(message.source) == self.tc && message.destination.is_some() {
            match data[0] & 0xF {
                CAPABILITIES => self.on_capabilities(data, now),
                DESCRIPTOR => self.on_descriptor(data, now),
                _ if self.is_connected() => self.on_process_data(data, now),
                _ => {}
            }
        }
    }

    fn on_status(&mut self, source: u8, data: &[u8], now: Duration) {
        if matches!(self.state, State::New | State::Off(_)) && self.tc.is_none() {
            return;
        }
        if *self.tc.get_or_insert(source) != source {
            return; // the first one that was found is enough
        }
        self.last_status = now;
        let active = data[4] & 1 != 0;
        if self.state == State::AwaitStatus {
            self.active = active;
            self.outbox.push_back(working_set_master());
            self.send_status(now);
            self.send(filled(&[REQUEST_VERSION]));
            self.state = State::AwaitVersion(now.saturating_add(SHORT));
        } else if self.active != active {
            self.active = active;
            if self.is_connected() {
                self.events.push_back(TcEvent::Task { active });
            }
        }
    }

    fn on_capabilities(&mut self, data: &[u8], now: Duration) {
        match (self.state, data[0]) {
            (State::New | State::Off(_) | State::AwaitStatus, _) => {}
            (_, REQUEST_VERSION) => {
                let Capabilities {
                    version,
                    options,
                    booms,
                    sections,
                    channels,
                } = self.ours;
                let answer = [
                    VERSION, version, 0xFF, options, 0, booms, sections, channels,
                ];
                self.send(answer.to_vec());
                if matches!(self.state, State::AwaitVersionRequest(_)) {
                    self.ask_for_label(now);
                }
            }
            (State::AwaitVersion(_), VERSION) => {
                self.theirs = Some(Capabilities {
                    version: data[1],
                    options: data[3],
                    booms: data[5],
                    sections: data[6],
                    channels: data[7],
                });
                self.state = State::AwaitVersionRequest(now.saturating_add(LONG));
            }
            _ => {}
        }
    }

    /// Asks which description the task controller has.
    fn ask_for_label(&mut self, now: Duration) {
        self.send(filled(&[REQUEST_STRUCTURE_LABEL]));
        self.state = State::AwaitStructureLabel(now.saturating_add(SHORT));
    }

    fn on_descriptor(&mut self, data: &[u8], now: Duration) {
        let soon = now.saturating_add(SHORT);
        let device = &self.description.device;
        let has_none = data[1..] == [0xFF; 7];
        match (self.state, data[0]) {
            (State::AwaitStructureLabel(_), STRUCTURE_LABEL) => {
                // Some fill up the rest of a longer label.
                let (label, rest) = data[1..].split_at(7);
                let is_same =
                    label == device.structure_label
                        && (rest.is_empty()
                            || rest.strip_prefix(&device.extended_label[..]).is_some_and(
                                |filling| filling.iter().all(|b| matches!(b, 0 | b' ' | 0xFF)),
                            ));
                if has_none {
                    self.ask_for_transfer(now);
                } else if is_same {
                    self.send(filled(&[REQUEST_LOCALIZATION_LABEL]));
                    self.state = State::AwaitLocalizationLabel(soon);
                } else {
                    self.delete(now);
                }
            }
            (State::AwaitLocalizationLabel(_), LOCALIZATION_LABEL) => {
                if has_none {
                    self.ask_for_transfer(now);
                } else if data[1..8] == device.localization_label {
                    self.activate(now);
                } else {
                    self.delete(now);
                }
            }
            // Whether that worked, the next answers show.
            (State::AwaitDelete(_), DELETE_ANSWER) => self.ask_for_transfer(now),
            (State::AwaitTransferRequest(_), REQUEST_TRANSFER_ANSWER) => {
                if data[1] == 0 {
                    let mut data = Vec::with_capacity(self.pool.len() + 1);
                    data.push(TRANSFER);
                    data.extend(&self.pool);
                    self.uploads += 1;
                    self.send(data);
                    self.state = State::Upload;
                } else {
                    self.reject(TcError::OutOfMemory, now);
                }
            }
            // It can answer before this side has heard that everything arrived.
            (State::Upload | State::AwaitTransfer(_), TRANSFER_ANSWER) => match data[1] {
                0 => self.activate(now),
                1 => self.reject(TcError::OutOfMemory, now),
                _ => self.reject(TcError::TransferFailed, now),
            },
            (State::AwaitActivation(_), ACTIVATE_ANSWER) => {
                if data[1] == 0 {
                    self.connect();
                } else {
                    let error = TcError::InvalidPool {
                        error: data[1],
                        object_error: data[6],
                        parent: u16::from_le_bytes([data[2], data[3]]),
                        object: u16::from_le_bytes([data[4], data[5]]),
                    };
                    self.reject(error, now);
                }
            }
            _ => {}
        }
    }

    fn delete(&mut self, now: Duration) {
        self.send(filled(&[DELETE]));
        self.state = State::AwaitDelete(now.saturating_add(SHORT));
    }

    fn ask_for_transfer(&mut self, now: Duration) {
        let len = u32::try_from(self.pool.len()).unwrap_or(u32::MAX);
        let [a, b, c, d] = len.to_le_bytes();
        self.send(filled(&[REQUEST_TRANSFER, a, b, c, d]));
        self.state = State::AwaitTransferRequest(now.saturating_add(SHORT));
    }

    fn activate(&mut self, now: Duration) {
        self.send(filled(&[ACTIVATE]));
        self.state = State::AwaitActivation(now.saturating_add(SHORT));
    }

    fn connect(&mut self) {
        self.state = State::Connected;
        let theirs = self.theirs.unwrap_or_default();
        self.events.push_back(TcEvent::Connected(theirs));
        if self.active {
            self.events.push_back(TcEvent::Task { active: true });
        }
    }

    fn on_process_data(&mut self, data: &[u8], now: Duration) {
        let command = data[0] & 0xF;
        let element = u16::from(data[0] >> 4) | u16::from(data[1]) << 4;
        let ddi = u16::from_le_bytes([data[2], data[3]]);
        let value = i32::from_le_bytes([data[4], data[5], data[6], data[7]]);
        let key = (element, ddi);
        let mut elements = self.description.elements.iter();
        let is_known = elements.any(|e| e.number == element);
        let found = self.description.find(element, ddi);
        let unknown = match found {
            _ if !is_known => UNKNOWN_ELEMENT,
            None => UNKNOWN_DDI,
            Some(_) => 0,
        };
        let error = match command {
            REQUEST_VALUE if ddi == DEFAULT_DATA => {
                self.send_defaults();
                return;
            }
            REQUEST_VALUE => {
                let values = self.description.properties.iter().filter(|p| p.ddi == ddi);
                let property = values.map(|p| (p.id, p.value)).find(|(id, _)| {
                    let mut elements = self.description.elements.iter();
                    elements.any(|e| e.number == element && e.objects.contains(id))
                });
                let value = self.values.get(&key).copied();
                if let Some(value) = value.or(property.map(|(_, value)| value)) {
                    self.send_value(key, value);
                    return;
                }
                if unknown == 0 {
                    if !self.missing.contains(&key) {
                        self.missing.push(key);
                    }
                    self.events
                        .push_back(TcEvent::ValueMissing { element, ddi });
                }
                unknown
            }
            VALUE | SET_AND_ACKNOWLEDGE => {
                let settable = found.is_some_and(|data| data.settable);
                if settable {
                    let event = TcEvent::ValueSet {
                        element,
                        ddi,
                        value,
                    };
                    self.events.push_back(event);
                }
                if unknown == 0 && !settable {
                    NOT_SETTABLE
                } else {
                    unknown
                }
            }
            TIME_INTERVAL | ABOVE | BELOW | CHANGE if unknown == 0 => {
                self.start_measurement(key, command, value, now);
                0
            }
            // How far the tractor has gone, this side doesn't know.
            DISTANCE_INTERVAL if unknown == 0 => UNSUPPORTED_TRIGGER,
            TIME_INTERVAL | DISTANCE_INTERVAL | ABOVE | BELOW | CHANGE => unknown,
            _ => return,
        };
        // Without being asked, only bad news.
        if error != 0 || command == SET_AND_ACKNOWLEDGE {
            let is_new = self.theirs.is_some_and(|theirs| theirs.version >= 4);
            let about = if is_new { 0xF0 | command } else { 0xFF };
            let head = [data[0] & 0xF0 | ACKNOWLEDGE, data[1], data[2], data[3]];
            self.send(filled(&[&head[..], &[error, about]].concat()));
        }
    }

    fn send_defaults(&mut self) {
        let mut due = Vec::new();
        for element in &self.description.elements {
            for data in &self.description.process_data {
                if data.is_default && element.objects.contains(&data.id) {
                    let key = (element.number, data.ddi);
                    due.extend(self.values.get(&key).map(|&value| (key, value)));
                }
            }
        }
        for (key, value) in due {
            self.send_value(key, value);
        }
        self.events.push_back(TcEvent::DefaultsRequested);
    }

    fn send_value(&mut self, (element, ddi): Key, value: i32) {
        let [low, high] = (element << 4).to_le_bytes();
        let head = [low | VALUE, high];
        self.send([&head[..], &ddi.to_le_bytes(), &value.to_le_bytes()].concat());
    }

    fn send_status(&mut self, now: Duration) {
        let active = self.active.into();
        self.send(Vec::from([
            CLIENT_STATUS,
            0xFF,
            0xFF,
            0xFF,
            active,
            0,
            0,
            0,
        ]));
        self.next_status = Some(now.saturating_add(SHORT));
    }

    fn send(&mut self, data: Vec<u8>) {
        if let Some(tc) = self.tc {
            let message = J1939Message::new(PROCESS_DATA, data).with_destination(tc);
            self.outbox.push_back(message);
        }
    }

    /// Like [`TcClient::disconnect`], but trying again soon would be useless.
    fn reject(&mut self, error: TcError, now: Duration) {
        self.disconnect(error, now);
        self.state = State::Off(now.saturating_add(RETRY));
    }

    fn disconnect(&mut self, error: TcError, now: Duration) {
        self.state = State::Off(now.saturating_add(LONG));
        self.next_status = None;
        self.missing.clear();
        self.measurements.clear();
        self.outbox.clear();
        self.events.push_back(TcEvent::Disconnected(error));
    }
}
