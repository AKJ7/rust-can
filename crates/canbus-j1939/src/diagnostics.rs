//! [`DiagnosticMessage`]: the fault codes of a control unit (DM1 and DM2).

use alloc::vec::Vec;
use core::fmt;

use crate::{J1939Error, J1939Message, Pgn};

/// The highest suspect parameter number.
const MAX_SPN: u32 = 0x7_FFFF;
const MAX_FAILURE_MODE: u8 = 31;
const MAX_COUNT: u8 = 127;

/// Whether a lamp is on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum LampState {
    /// It is off.
    #[default]
    Off,
    /// It is on.
    On,
    /// The lamp itself has a fault.
    Error,
    /// The control unit has no such lamp.
    NotAvailable,
}

/// How a lamp that is on flashes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Flash {
    /// Once in a second.
    Slow,
    /// Twice in a second or faster.
    Fast,
    /// Not defined.
    Reserved,
    /// It doesn't flash, or the control unit doesn't say.
    #[default]
    No,
}

/// A lamp on the dashboard.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Lamp {
    /// Whether it is on.
    pub state: LampState,
    /// Whether it flashes.
    pub flash: Flash,
}

impl Lamp {
    /// One that is on, and doesn't flash.
    pub const ON: Self = Self {
        state: LampState::On,
        flash: Flash::No,
    };

    const fn from_bits(state: u8, flash: u8) -> Self {
        Self {
            state: match state & 3 {
                0 => LampState::Off,
                1 => LampState::On,
                2 => LampState::Error,
                _ => LampState::NotAvailable,
            },
            flash: match flash & 3 {
                0 => Flash::Slow,
                1 => Flash::Fast,
                2 => Flash::Reserved,
                _ => Flash::No,
            },
        }
    }

    const fn to_bits(self) -> (u8, u8) {
        (self.state as u8, self.flash as u8)
    }

    /// Whether it is on.
    pub fn is_on(self) -> bool {
        self.state == LampState::On
    }
}

/// The four lamps that a control unit can ask for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Lamps {
    /// The malfunction indicator lamp: a fault that matters for emissions.
    pub malfunction: Lamp,
    /// The red one: stop the vehicle.
    pub red_stop: Lamp,
    /// The amber one: something is wrong, but the vehicle can go on.
    pub amber_warning: Lamp,
    /// Something that is probably not electronic, such as a temperature that is too high.
    pub protect: Lamp,
}

impl Lamps {
    fn from_bytes(state: u8, flash: u8) -> Self {
        let lamp = |shift: u8| Lamp::from_bits(state >> shift, flash >> shift);
        Self {
            malfunction: lamp(6),
            red_stop: lamp(4),
            amber_warning: lamp(2),
            protect: lamp(0),
        }
    }

    fn to_bytes(self) -> [u8; 2] {
        let mut bytes = [0; 2];
        for lamp in [
            self.malfunction,
            self.red_stop,
            self.amber_warning,
            self.protect,
        ] {
            let (state, flash) = lamp.to_bits();
            bytes = [bytes[0] << 2 | state, bytes[1] << 2 | flash];
        }
        bytes
    }

    /// The names of those that are on.
    pub fn on(&self) -> impl Iterator<Item = &'static str> + use<> {
        let lamps = [
            (self.malfunction, "malfunction"),
            (self.red_stop, "red stop"),
            (self.amber_warning, "amber warning"),
            (self.protect, "protect"),
        ];
        let lamps = lamps.into_iter().filter(|(lamp, _)| lamp.is_on());
        lamps.map(|(_, name)| name)
    }
}

/// A fault code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Fault {
    /// What is faulty: a suspect parameter number (SPN), at most 524287.
    pub spn: u32,
    /// In what way: a failure mode identifier (FMI), at most 31.
    pub failure_mode: u8,
    /// How many times it has come, at most 126. 127 means that the control unit doesn't know.
    pub count: u8,
    /// Whether the control unit packs [`Fault::spn`] in one of the three ways from before 1996.
    /// It doesn't say in which one, so `spn` is probably wrong then. It is read as in the
    /// current way.
    pub old_format: bool,
}

impl Fault {
    /// A fault in the current format.
    pub const fn new(spn: u32, failure_mode: u8, count: u8) -> Self {
        Self {
            spn,
            failure_mode,
            count,
            old_format: false,
        }
    }

    const fn from_bytes([a, b, c, d]: [u8; 4]) -> Self {
        Self {
            spn: u32::from_le_bytes([a, b, c >> 5, 0]),
            failure_mode: c & MAX_FAILURE_MODE,
            count: d & MAX_COUNT,
            old_format: d & 0x80 != 0,
        }
    }

    fn to_bytes(self) -> Result<[u8; 4], J1939Error> {
        if self.spn > MAX_SPN || self.failure_mode > MAX_FAILURE_MODE || self.count > MAX_COUNT {
            return Err(J1939Error::InvalidFault);
        }
        let [a, b, c, _] = self.spn.to_le_bytes();
        let old = u8::from(self.old_format) << 7;
        Ok([a, b, c << 5 | self.failure_mode, old | self.count])
    }

    /// What the failure mode means. `None` for reserved ones.
    pub const fn failure_text(&self) -> Option<&'static str> {
        Some(match self.failure_mode {
            0 => "too high, most severe",
            1 => "too low, most severe",
            2 => "erratic, intermittent or incorrect data",
            3 => "voltage too high, or shorted to high",
            4 => "voltage too low, or shorted to low",
            5 => "current too low, or open circuit",
            6 => "current too high, or grounded circuit",
            7 => "mechanical system doesn't respond, or is out of adjustment",
            8 => "abnormal frequency, pulse width or period",
            9 => "abnormal update rate",
            10 => "abnormal rate of change",
            11 => "unknown cause",
            12 => "bad device or component",
            13 => "out of calibration",
            14 => "special instructions",
            15 => "too high, least severe",
            16 => "too high, moderately severe",
            17 => "too low, least severe",
            18 => "too low, moderately severe",
            19 => "error in data from the network",
            20 => "data drifted high",
            21 => "data drifted low",
            31 => "condition exists",
            _ => return None,
        })
    }
}

/// Such as `SPN 110 FMI 3 (5x)`.
impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            spn,
            failure_mode,
            count,
            ..
        } = self;
        write!(f, "SPN {spn} FMI {failure_mode} ({count}x)")
    }
}

/// The fault codes of a control unit, and the lamps it asks for: what is in
/// [`DiagnosticMessage::ACTIVE`] and [`DiagnosticMessage::EARLIER`].
///
/// ```
/// use canbus_j1939::{DiagnosticMessage, Fault, J1939Message, Lamp};
///
/// let mut faults = DiagnosticMessage::default();
/// faults.lamps.amber_warning = Lamp::ON;
/// faults.faults.push(Fault::new(110, 3, 5));
/// let message = J1939Message::new(DiagnosticMessage::ACTIVE, faults.encode()?);
///
/// let received = DiagnosticMessage::from_message(&message).unwrap();
/// assert_eq!(received, faults);
/// assert_eq!(received.to_string(), "lamps amber warning, SPN 110 FMI 3 (5x)");
/// # Ok::<(), canbus_j1939::J1939Error>(())
/// ```
#[derive(Debug, Clone, PartialEq, Eq, Hash, Default)]
pub struct DiagnosticMessage {
    /// The lamps.
    pub lamps: Lamps,
    /// The faults.
    pub faults: Vec<Fault>,
}

impl DiagnosticMessage {
    /// DM1: faults that are there now. Control units send it every second.
    pub const ACTIVE: Pgn = Pgn::DM1;
    /// DM2: faults that were there earlier. Control units send it when asked with
    /// [`J1939Message::request`].
    pub const EARLIER: Pgn = Pgn::DM2;

    /// What a received message says. `None` if it isn't one of the two, or too short.
    pub fn from_message(message: &J1939Message) -> Option<Self> {
        let is_one = matches!(message.pgn, Self::ACTIVE | Self::EARLIER);
        is_one.then(|| Self::decode(&message.data))?
    }

    /// Reads the data of such a message. `None` if it is too short.
    pub fn decode(data: &[u8]) -> Option<Self> {
        let (&[state, flash], codes) = data.split_first_chunk()?;
        let codes = codes.chunks_exact(4);
        let faults = codes.map(|c| Fault::from_bytes([c[0], c[1], c[2], c[3]]));
        // There is none, which some send as zeros and some as ones.
        let is_none =
            |fault: &Fault| matches!((fault.spn, fault.failure_mode), (0, 0) | (MAX_SPN, 31));
        Some(Self {
            lamps: Lamps::from_bytes(state, flash),
            faults: faults.filter(|fault| !is_none(fault)).collect(),
        })
    }

    /// The data of such a message.
    ///
    /// # Errors
    ///
    /// [`J1939Error::InvalidFault`] if a number is out of its range.
    pub fn encode(&self) -> Result<Vec<u8>, J1939Error> {
        let mut data = Vec::from(self.lamps.to_bytes());
        if self.faults.is_empty() {
            data.extend([0; 4]);
        }
        for fault in &self.faults {
            data.extend(fault.to_bytes()?);
        }
        data.resize(data.len().max(8), 0xFF);
        Ok(data)
    }
}

impl fmt::Display for DiagnosticMessage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        /// The others are only counted.
        const SHOWN: usize = 20;
        for (index, lamp) in self.lamps.on().enumerate() {
            write!(f, "{}{lamp}", if index == 0 { "lamps " } else { "+" })?;
        }
        if self.lamps.on().next().is_some() {
            f.write_str(", ")?;
        }
        if self.faults.is_empty() {
            f.write_str("no faults")?;
        }
        for (index, fault) in self.faults.iter().take(SHOWN).enumerate() {
            write!(f, "{}{fault}", if index == 0 { "" } else { ", " })?;
        }
        match self.faults.len().saturating_sub(SHOWN) {
            0 => Ok(()),
            more => write!(f, " and {more} more"),
        }
    }
}
