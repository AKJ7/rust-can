//! [`VtClient`]: what an implement shows in the tractor.

use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;

use super::{earliest, filled, is_refusal, working_set_master};
use crate::{J1939Message, Pgn};

const FROM_VT: Pgn = Pgn::known(0xE600);
const TO_VT: Pgn = Pgn::known(0xE700);

const SOFT_KEY: u8 = 0x00;
const BUTTON: u8 = 0x01;
const POINTING: u8 = 0x02;
const SELECT_INPUT: u8 = 0x03;
const ESCAPE: u8 = 0x04;
const NUMERIC_VALUE: u8 = 0x05;
const ACTIVE_MASK: u8 = 0x06;
const SOFT_KEY_MASK: u8 = 0x07;
const STRING_VALUE: u8 = 0x08;
const LAYOUT: u8 = 0x09;
const POOL_TRANSFER: u8 = 0x11;
const POOL_END: u8 = 0x12;
const HIDE_SHOW: u8 = 0xA0;
const ENABLE_DISABLE: u8 = 0xA1;
const CHANGE_NUMERIC_VALUE: u8 = 0xA8;
const CHANGE_ACTIVE_MASK: u8 = 0xAD;
const CHANGE_SOFT_KEY_MASK: u8 = 0xAE;
const CHANGE_ATTRIBUTE: u8 = 0xAF;
const CHANGE_STRING_VALUE: u8 = 0xB3;
const GET_MEMORY: u8 = 0xC0;
const STORE_VERSION: u8 = 0xD0;
const LOAD_VERSION: u8 = 0xD1;
const GET_VERSIONS: u8 = 0xDF;
const VERSIONS: u8 = 0xE0;
const UNSUPPORTED: u8 = 0xFD;
const STATUS: u8 = 0xFE;
const MAINTENANCE: u8 = 0xFF;

/// Of a status, in the byte with what the terminal is busy with: it reads an object pool.
const BUSY_PARSING: u8 = 0x10;
/// The version of the standard that the client follows.
const VERSION: u8 = 6;
/// After this without a status, the terminal is gone. Also how long to wait for most answers.
const TIMEOUT: Duration = Duration::from_secs(3);
/// How long to wait for the answer to a change.
const COMMAND_TIMEOUT: Duration = Duration::from_millis(1500);
const MAINTENANCE_INTERVAL: Duration = Duration::from_secs(1);
/// When to try again after an error.
const RETRY: Duration = Duration::from_secs(5);

/// How a key or button changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Activation {
    /// It was let go, or doesn't stay pressed any more.
    Released,
    /// It was pressed.
    Pressed,
    /// It is still held.
    Held,
    /// It was pressed, but the finger moved away.
    Aborted,
}

impl Activation {
    fn from_code(code: u8) -> Option<Self> {
        Some(match code {
            0 => Self::Released,
            1 => Self::Pressed,
            2 => Self::Held,
            3 => Self::Aborted,
            _ => return None,
        })
    }
}

/// A key or button on the display.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Key {
    /// Its object.
    pub object: u16,
    /// The mask or container that it is in.
    pub parent: u16,
    /// The code that the pool gives it.
    pub code: u8,
    /// What happened.
    pub activation: Activation,
}

/// Why there is no connection to the terminal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum VtError {
    /// It didn't send its status, or didn't answer.
    Timeout,
    /// It doesn't have enough memory for the pool.
    OutOfMemory,
    /// The pool didn't arrive.
    TransferFailed,
    /// It doesn't want the messages of this node.
    Refused,
    /// There are errors in the pool. The client only tries again when the terminal was gone.
    InvalidPool {
        /// What is wrong, as bits: 0 errors in the pool, 1 out of memory, 4 something else.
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

impl fmt::Display for VtError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout => f.write_str("the terminal didn't answer in time"),
            Self::OutOfMemory => f.write_str("the terminal has not enough memory"),
            Self::TransferFailed => f.write_str("the object pool didn't arrive"),
            Self::Refused => f.write_str("the terminal refuses the messages"),
            Self::InvalidPool {
                error,
                object_error,
                object,
                parent,
            } => write!(
                f,
                "the terminal refuses the object pool: object {object} in {parent}, \
                 errors {error:#04X} and {object_error:#04X}"
            ),
        }
    }
}

impl core::error::Error for VtError {}

/// What a [`VtClient`] has to say.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum VtEvent {
    /// The pool is on the terminal, which has this version.
    Connected {
        /// 2 to 6.
        version: u8,
    },
    /// There is no connection any more, or it didn't come about. The client tries again.
    Disconnected(VtError),
    /// Which implement is shown now.
    Shown {
        /// Whether it is this one.
        ours: bool,
        /// Its data or alarm mask.
        mask: u16,
        /// Its soft key mask.
        soft_key_mask: u16,
    },
    /// A soft key.
    SoftKey(Key),
    /// A button in a mask.
    Button(Key),
    /// Somebody touched the mask where there is nothing.
    Touched {
        /// From the left, in pixels.
        x: u16,
        /// From the top.
        y: u16,
        /// What happened.
        activation: Activation,
    },
    /// An input object was selected or left.
    InputSelected {
        /// The object.
        object: u16,
        /// Whether it is selected.
        selected: bool,
        /// Whether something is being entered.
        open: bool,
    },
    /// Somebody left an input object without entering something.
    InputAborted {
        /// The object.
        object: u16,
    },
    /// Somebody entered a number.
    NumericValue {
        /// The input object or variable.
        object: u16,
        /// The value, without the offset and scale of the object.
        value: u32,
    },
    /// Somebody entered a text.
    StringValue {
        /// The input object or variable.
        object: u16,
        /// As in the pool: Latin-1, or UTF-16 with a byte order mark.
        value: Vec<u8>,
    },
    /// The terminal can't show a mask, and may have deleted the pool.
    MaskError {
        /// The mask.
        mask: u16,
        /// What is wrong, as bits: 2 an object is missing, 3 a mask or an object in it has
        /// errors, 4 something else, 5 the pool was deleted.
        error: u8,
    },
    /// The terminal didn't do what was asked with one of the methods.
    CommandFailed {
        /// The first byte of the command, such as `0xA8` for a numeric value.
        command: u8,
        /// The object.
        object: u16,
        /// Which error, as bits that depend on the command. `None` if it didn't
        /// answer, or doesn't know the command.
        error: Option<u8>,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Until this time, nothing is tried.
    Off(Duration),
    /// The terminal refused the pool, so it has to go away first.
    Rejected,
    AwaitStatus,
    AwaitMemory(Duration),
    AwaitVersions(Duration),
    AwaitLoad(Duration),
    /// The pool is on its way. That takes as long as it takes.
    Upload,
    /// Longer if the terminal says that it is busy with it.
    AwaitPoolEnd(Duration),
    AwaitStore(Duration),
    Connected,
}

/// Connects an implement to a virtual terminal: the display in the tractor.
///
/// It looks for a terminal, uploads its object pool, and keeps the connection alive. A pool is
/// made with a program for that, which saves it as an `.iop` file. This crate only carries it.
///
/// It does nothing by itself, see [`Node`](crate::Node). [`Implement`](super::Implement) runs it.
#[derive(Debug)]
pub struct VtClient {
    pool: Vec<u8>,
    label: Option<[u8; 7]>,
    state: State,
    /// The terminal's address.
    vt: Option<u8>,
    /// That of the implement, once it is known.
    address: Option<u8>,
    version: u8,
    last_status: Duration,
    shown: Option<(bool, u16, u16)>,
    next_maintenance: Option<Duration>,
    /// How many times the pool is on its way.
    uploads: u32,
    /// Changes that wait for the one before.
    commands: VecDeque<Vec<u8>>,
    awaiting: Option<(Vec<u8>, Duration)>,
    outbox: VecDeque<J1939Message>,
    events: VecDeque<VtEvent>,
}

impl VtClient {
    /// With an object pool, as in an `.iop` file.
    pub fn new(pool: impl Into<Vec<u8>>) -> Self {
        Self {
            pool: pool.into(),
            label: None,
            state: State::AwaitStatus,
            vt: None,
            address: None,
            uploads: 0,
            version: 0,
            last_status: Duration::ZERO,
            shown: None,
            next_maintenance: None,
            commands: VecDeque::new(),
            awaiting: None,
            outbox: VecDeque::new(),
            events: VecDeque::new(),
        }
    }

    /// Lets the terminal store the pool with this label, and doesn't upload it if the terminal
    /// has one with the label already. Change it with every change of the pool.
    #[must_use]
    pub fn with_version_label(mut self, label: [u8; 7]) -> Self {
        self.label = Some(label);
        self
    }

    /// Whether the pool is on a terminal.
    pub fn is_connected(&self) -> bool {
        self.state == State::Connected
    }

    /// The address of the terminal.
    pub fn terminal(&self) -> Option<u8> {
        self.vt
    }

    /// Changes the value of a number, a variable, a list and the like. Without offset and scale.
    ///
    /// Changes go one by one, and are forgotten if the connection ends. If one with the same
    /// target still waits, it is replaced. The same goes for the methods below.
    pub fn change_numeric_value(&mut self, object: u16, value: u32) {
        let [a, b] = object.to_le_bytes();
        let head = [CHANGE_NUMERIC_VALUE, a, b, 0xFF];
        self.command([&head[..], &value.to_le_bytes()].concat(), 3);
    }

    /// Changes a text. As in the pool: Latin-1, or UTF-16 with a byte order mark. What is beyond
    /// 65535 bytes is cut off.
    pub fn change_string_value(&mut self, object: u16, value: &[u8]) {
        let len = u16::try_from(value.len()).unwrap_or(u16::MAX);
        let [a, b] = object.to_le_bytes();
        let [low, high] = len.to_le_bytes();
        let mut data = Vec::from([CHANGE_STRING_VALUE, a, b, low, high]);
        data.extend(&value[..len.into()]);
        self.command(filled(&data), 3);
    }

    /// Shows another data or alarm mask. `working_set` is the object of that type in the pool.
    pub fn change_active_mask(&mut self, working_set: u16, mask: u16) {
        let ([a, b], [c, d]) = (working_set.to_le_bytes(), mask.to_le_bytes());
        self.command(filled(&[CHANGE_ACTIVE_MASK, a, b, c, d]), 3);
    }

    /// Shows other soft keys with a data mask, or an alarm mask.
    pub fn change_soft_key_mask(&mut self, is_alarm: bool, mask: u16, soft_key_mask: u16) {
        let ([a, b], [c, d]) = (mask.to_le_bytes(), soft_key_mask.to_le_bytes());
        let kind = if is_alarm { 2 } else { 1 };
        self.command(filled(&[CHANGE_SOFT_KEY_MASK, kind, a, b, c, d]), 4);
    }

    /// Shows or hides a container.
    pub fn show(&mut self, object: u16, visible: bool) {
        let [a, b] = object.to_le_bytes();
        self.command(filled(&[HIDE_SHOW, a, b, visible.into()]), 3);
    }

    /// Lets somebody use an input object or button, or not.
    pub fn enable(&mut self, object: u16, enabled: bool) {
        let [a, b] = object.to_le_bytes();
        self.command(filled(&[ENABLE_DISABLE, a, b, enabled.into()]), 3);
    }

    /// Changes one attribute of an object, by its number in the standard.
    pub fn change_attribute(&mut self, object: u16, attribute: u8, value: u32) {
        let [a, b] = object.to_le_bytes();
        let head = [CHANGE_ATTRIBUTE, a, b, attribute];
        self.command([&head[..], &value.to_le_bytes()].concat(), 4);
    }

    /// The first bytes, as many as `same`, say what it changes.
    fn command(&mut self, data: impl Into<Vec<u8>>, same: usize) {
        let data = data.into();
        let mut waiting = self.commands.iter_mut();
        match waiting.find(|other| other[..same] == data[..same]) {
            Some(other) => *other = data,
            None => self.commands.push_back(data),
        }
    }

    /// The next message to send, if there is one. Call [`VtClient::on_sent`] when it was sent.
    pub fn poll_transmit(&mut self, now: Duration) -> Option<J1939Message> {
        if self.is_connected() && self.awaiting.is_none() {
            if let Some(data) = self.commands.pop_front() {
                self.send(data.clone());
                self.awaiting = Some((data, now.saturating_add(COMMAND_TIMEOUT)));
            }
        }
        self.outbox.pop_front()
    }

    /// Says that a message arrived, or didn't. Only that with the object pool matters, which is
    /// long, but others do no harm.
    pub fn on_sent(&mut self, message: &J1939Message, arrived: bool, now: Duration) {
        if message.pgn != TO_VT || message.data.first() != Some(&POOL_TRANSFER) {
            return;
        }
        // A new one can only begin when that of a lost connection has ended.
        self.uploads = self.uploads.saturating_sub(1);
        if self.state != State::Upload {
            return;
        }
        if !arrived {
            self.disconnect(VtError::TransferFailed, now);
        } else if self.uploads == 0 {
            self.send(filled(&[POOL_END]));
            self.state = State::AwaitPoolEnd(now.saturating_add(TIMEOUT));
        }
    }

    /// What happened, if something did.
    pub fn poll_event(&mut self) -> Option<VtEvent> {
        self.events.pop_front()
    }

    /// When to call [`VtClient::on_timeout`] at the latest.
    pub fn next_wakeup(&self) -> Option<Duration> {
        let state = match self.state {
            State::Off(until)
            | State::AwaitMemory(until)
            | State::AwaitVersions(until)
            | State::AwaitLoad(until)
            | State::AwaitPoolEnd(until)
            | State::AwaitStore(until) => Some(until),
            State::AwaitStatus | State::Rejected | State::Upload | State::Connected => None,
        };
        let gone = self.vt.map(|_| self.last_status.saturating_add(TIMEOUT));
        let command = self.awaiting.as_ref().map(|(_, deadline)| *deadline);
        earliest([state, gone, command, self.next_maintenance])
    }

    /// Does what is due.
    pub fn on_timeout(&mut self, now: Duration) {
        if self.vt.is_some() && now >= self.last_status.saturating_add(TIMEOUT) {
            self.vt = None;
            match self.state {
                State::Rejected => self.state = State::AwaitStatus,
                State::Off(_) | State::AwaitStatus => {}
                _ => {
                    self.disconnect(VtError::Timeout, now);
                    self.state = State::AwaitStatus;
                }
            }
        }
        match self.state {
            State::Off(until) if now >= until => self.state = State::AwaitStatus,
            // A terminal that stores no pools doesn't have to answer.
            State::AwaitVersions(until) if now >= until => self.upload(),
            State::AwaitStore(until) if now >= until => self.connect(),
            State::AwaitMemory(until) | State::AwaitLoad(until) | State::AwaitPoolEnd(until)
                if now >= until =>
            {
                self.disconnect(VtError::Timeout, now);
            }
            _ => {}
        }
        if self.next_maintenance.is_some_and(|due| now >= due) {
            self.maintain(false, now);
        }
        if let Some((command, _)) = self.awaiting.take_if(|(_, deadline)| now >= *deadline) {
            self.fail(&command, None);
        }
    }

    /// Takes a received message. Those of others are ignored.
    pub fn on_message(&mut self, message: &J1939Message, now: Duration) {
        if is_refusal(message, TO_VT) {
            let is_off = matches!(self.state, State::Rejected | State::Off(_));
            if Some(message.source) == self.vt && !is_off {
                self.disconnect(VtError::Refused, now);
            }
            return;
        }
        // Shorter ones are invalid.
        if message.pgn != FROM_VT || message.data.len() < 8 {
            return;
        }
        let data = &message.data[..];
        if data[0] == STATUS {
            self.on_status(message.source, data, now);
        } else if Some(message.source) == self.vt {
            // The status says who is shown by its address, and this is how to know ours.
            self.address = message.destination.or(self.address);
            if message.destination.is_some() {
                self.on_answer(data, now);
                self.on_input(data);
            }
        }
    }

    fn on_status(&mut self, source: u8, data: &[u8], now: Duration) {
        if *self.vt.get_or_insert(source) != source {
            return; // the first one that was found is enough
        }
        self.last_status = now;
        match &mut self.state {
            State::AwaitStatus => {
                self.outbox.push_back(working_set_master());
                self.maintain(true, now);
                let len = u32::try_from(self.pool.len()).unwrap_or(u32::MAX);
                let [a, b, c, d] = len.to_le_bytes();
                self.send(filled(&[GET_MEMORY, 0xFF, a, b, c, d]));
                self.state = State::AwaitMemory(now.saturating_add(TIMEOUT));
            }
            State::AwaitPoolEnd(deadline) | State::AwaitLoad(deadline)
                if data[6] & BUSY_PARSING != 0 =>
            {
                *deadline = now.saturating_add(TIMEOUT);
            }
            State::Connected => {
                let shown = (
                    Some(data[1]) == self.address,
                    u16::from_le_bytes([data[2], data[3]]),
                    u16::from_le_bytes([data[4], data[5]]),
                );
                if self.shown.replace(shown) != Some(shown) {
                    self.events.push_back(VtEvent::Shown {
                        ours: shown.0,
                        mask: shown.1,
                        soft_key_mask: shown.2,
                    });
                }
            }
            _ => {}
        }
    }

    /// Handles answers to what the client sent.
    fn on_answer(&mut self, data: &[u8], now: Duration) {
        match (self.state, data[0]) {
            (State::AwaitMemory(_), GET_MEMORY) => {
                self.version = data[1];
                if data[2] != 0 {
                    self.disconnect(VtError::OutOfMemory, now);
                } else if self.label.is_some() {
                    self.send(filled(&[GET_VERSIONS]));
                    self.state = State::AwaitVersions(now.saturating_add(TIMEOUT));
                } else {
                    self.upload();
                }
            }
            (State::AwaitVersions(_), VERSIONS) => {
                let labels = data[2..].chunks_exact(7).take(data[1].into());
                match self
                    .label
                    .filter(|label| labels.into_iter().any(|l| l == label))
                {
                    Some(label) => {
                        self.send_label(LOAD_VERSION, label);
                        self.state = State::AwaitLoad(now.saturating_add(TIMEOUT));
                    }
                    None => self.upload(),
                }
            }
            (State::AwaitVersions(_), UNSUPPORTED) if data[1] == GET_VERSIONS => self.upload(),
            (State::AwaitLoad(_), LOAD_VERSION) if data[5] == 0 => self.connect(),
            (State::AwaitLoad(_), LOAD_VERSION) => self.upload(),
            (State::AwaitPoolEnd(_), POOL_END) => {
                if data[1] == 0 && data[6] == 0 {
                    if let Some(label) = self.label {
                        self.send_label(STORE_VERSION, label);
                        self.state = State::AwaitStore(now.saturating_add(TIMEOUT));
                    } else {
                        self.connect();
                    }
                } else {
                    let error = VtError::InvalidPool {
                        error: data[1],
                        object_error: data[6],
                        parent: u16::from_le_bytes([data[2], data[3]]),
                        object: u16::from_le_bytes([data[4], data[5]]),
                    };
                    self.disconnect(error, now);
                    self.state = State::Rejected;
                }
            }
            // The pool is in use, even if it wasn't stored.
            (State::AwaitStore(_), STORE_VERSION) => self.connect(),
            (State::Connected, function) => {
                let unsupported = function == UNSUPPORTED;
                let about = if unsupported { data[1] } else { function };
                if let Some((command, _)) = self.awaiting.take_if(|(c, _)| c[0] == about) {
                    let error = match function {
                        UNSUPPORTED => None,
                        CHANGE_NUMERIC_VALUE | CHANGE_ACTIVE_MASK => Some(data[3]),
                        CHANGE_SOFT_KEY_MASK | CHANGE_STRING_VALUE => Some(data[5]),
                        _ => Some(data[4]),
                    };
                    if error != Some(0) {
                        self.fail(&command, error);
                    }
                }
            }
            _ => {}
        }
    }

    /// Handles what somebody does on the terminal, and answers.
    fn on_input(&mut self, data: &[u8]) {
        // Byte by byte as in AgIsoStack++. From version 6 on, the high bits of a byte have a
        // number that the answer repeats.
        let number = |byte: u8| if self.version >= 6 { byte | 0x0F } else { 0xFF };
        let object = u16::from_le_bytes([data[1], data[2]]);
        let (event, answer) = match data[0] {
            function @ (SOFT_KEY | BUTTON) => {
                let Some(activation) = Activation::from_code(data[1]) else {
                    return;
                };
                let key = Key {
                    object: u16::from_le_bytes([data[2], data[3]]),
                    parent: u16::from_le_bytes([data[4], data[5]]),
                    code: data[6],
                    activation,
                };
                let mut answer = data[..8].to_vec();
                answer[7] = number(data[7]);
                let event = if function == SOFT_KEY {
                    VtEvent::SoftKey(key)
                } else {
                    VtEvent::Button(key)
                };
                (Some(event), answer)
            }
            POINTING => {
                let code = match self.version {
                    0..=3 => 1,
                    4 | 5 => data[5],
                    _ => data[5] & 0x0F,
                };
                let used = match self.version {
                    0..=3 => 5,
                    4 | 5 => 6,
                    _ => 8,
                };
                let event = Activation::from_code(code).map(|activation| VtEvent::Touched {
                    x: object,
                    y: u16::from_le_bytes([data[3], data[4]]),
                    activation,
                });
                (event, filled(&data[..used]))
            }
            SELECT_INPUT => {
                let selected = data[3] == 1;
                let open = self.version < 4 || data[4] & 1 != 0;
                let mut answer = filled(&[SELECT_INPUT, data[1], data[2], selected.into()]);
                if self.version >= 4 {
                    answer[4] = open.into();
                }
                answer[7] = number(data[7]);
                let event = VtEvent::InputSelected {
                    object,
                    selected,
                    open,
                };
                (Some(event), answer)
            }
            ESCAPE => {
                let mut answer = filled(&data[..3]);
                answer[7] = number(data[7]);
                (Some(VtEvent::InputAborted { object }), answer)
            }
            NUMERIC_VALUE => {
                let mut answer = data[..8].to_vec();
                answer[3] = number(data[3]);
                let value = u32::from_le_bytes([data[4], data[5], data[6], data[7]]);
                (Some(VtEvent::NumericValue { object, value }), answer)
            }
            ACTIVE_MASK => (mask_error(object, data[3]), filled(&data[..3])),
            SOFT_KEY_MASK => (mask_error(object, data[5]), filled(&data[..5])),
            STRING_VALUE => {
                let Some(value) = data[4..].get(..data[3].into()) else {
                    return;
                };
                let value = value.to_vec();
                let answer = filled(&[STRING_VALUE, 0xFF, 0xFF, data[1], data[2]]);
                (Some(VtEvent::StringValue { object, value }), answer)
            }
            // Where the user has put things, which matters to nobody, but wants an answer
            LAYOUT => {
                let mut answer = data[..8].to_vec();
                answer[7] = number(data[7]);
                (None, answer)
            }
            // Auxiliary controls
            function @ 0x20..=0x2F if self.version >= 5 => (None, filled(&[UNSUPPORTED, function])),
            _ => return,
        };
        self.send(answer);
        self.events.extend(event);
    }

    fn upload(&mut self) {
        let mut data = Vec::with_capacity(self.pool.len() + 1);
        data.push(POOL_TRANSFER);
        data.extend(&self.pool);
        self.uploads += 1;
        self.send(filled(&data));
        self.state = State::Upload;
    }

    fn connect(&mut self) {
        self.state = State::Connected;
        self.shown = None;
        self.commands.clear();
        let version = self.version;
        self.events.push_back(VtEvent::Connected { version });
    }

    fn disconnect(&mut self, error: VtError, now: Duration) {
        self.state = State::Off(now.saturating_add(RETRY));
        self.next_maintenance = None;
        self.commands.clear();
        self.awaiting = None;
        self.outbox.clear();
        self.events.push_back(VtEvent::Disconnected(error));
    }

    /// Says that a change wasn't made.
    fn fail(&mut self, command: &[u8], error: Option<u8>) {
        let at = if command[0] == CHANGE_SOFT_KEY_MASK {
            2
        } else {
            1
        };
        self.events.push_back(VtEvent::CommandFailed {
            command: command[0],
            object: u16::from_le_bytes([command[at], command[at + 1]]),
            error,
        });
    }

    /// Says that the implement is still there.
    fn maintain(&mut self, is_first: bool, now: Duration) {
        self.send(filled(&[MAINTENANCE, is_first.into(), VERSION]));
        self.next_maintenance = Some(now.saturating_add(MAINTENANCE_INTERVAL));
    }

    fn send_label(&mut self, function: u8, label: [u8; 7]) {
        let mut data = Vec::from([function]);
        data.extend(label);
        self.send(data);
    }

    fn send(&mut self, data: Vec<u8>) {
        if let Some(vt) = self.vt {
            // As in AgIsoStack++
            let message = J1939Message::new(TO_VT, data).with_destination(vt);
            self.outbox.push_back(message.with_priority(5));
        }
    }
}

fn mask_error(mask: u16, byte: u8) -> Option<VtEvent> {
    let error = byte & 0x3C;
    (error != 0).then_some(VtEvent::MaskError { mask, error })
}
