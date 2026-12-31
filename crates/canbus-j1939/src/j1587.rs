//! SAE J1587, the messages of trucks from before J1939.
//!
//! They go over J1708, which is a serial bus and not CAN: `canbus::legacy::j1708` in
//! [rust-can](https://docs.rs/rust-can). A [`J1587Message`] is what is in such a message.
//!
//! ```
//! use canbus_j1939::j1587::{J1587Message, Parameter};
//!
//! let message = J1587Message::decode(128, &[84, 100, 190, 0x20, 0x1C]);
//! assert_eq!(
//!     message.to_string(),
//!     "MID 128 Engine #1: PID 84 Road Speed 50 mph, PID 190 Engine Speed 1800 rpm"
//! );
//! assert_eq!(message.parameters[1], Parameter::new(190, [0x20, 0x1C]));
//! ```
//!
//! SAE sells the standard, so only well-known parameters have a name, and fewer a value.
//! Names, values and the layout follow `CANExplorer`, except for parameter 254. Nothing was
//! tested on a truck. Messages in several sections (parameter 192) aren't put together.

use alloc::vec::Vec;
use core::fmt;

use crate::J1939Error;

/// Says that the next byte is the number on the second page.
const SECOND_PAGE: u8 = 255;
/// Data of a manufacturer, without a length: the rest of the message.
const ESCAPE: u16 = 254;

/// Parameters of a control unit, in one message.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct J1587Message {
    /// Who sends it: a message identifier (MID).
    pub mid: u8,
    /// What it says.
    pub parameters: Vec<Parameter>,
    /// The bytes at the end that aren't a whole parameter.
    pub rest: Vec<u8>,
}

/// A parameter and its data.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct Parameter {
    /// Its number (PID). Those of the second page start at 256.
    pub pid: u16,
    /// The data, without its length.
    pub data: Vec<u8>,
}

/// How long the data of a parameter is.
enum Len {
    Fixed(usize),
    /// The first byte says it.
    Counted,
    Rest,
}

impl Len {
    const fn of(pid: u16) -> Self {
        match pid {
            ESCAPE => Self::Rest,
            _ => match pid & 0xFF {
                0..=127 => Self::Fixed(1),
                128..=191 => Self::Fixed(2),
                _ => Self::Counted,
            },
        }
    }
}

impl J1587Message {
    /// Without parameters.
    pub const fn new(mid: u8) -> Self {
        Self {
            mid,
            parameters: Vec::new(),
            rest: Vec::new(),
        }
    }

    /// With one more parameter.
    #[must_use]
    pub fn with(mut self, parameter: Parameter) -> Self {
        self.parameters.push(parameter);
        self
    }

    /// Reads what is between the MID and the checksum.
    pub fn decode(mid: u8, data: &[u8]) -> Self {
        let mut message = Self::new(mid);
        let mut rest = data;
        while let Some((parameter, after)) = Parameter::split(rest) {
            message.parameters.push(parameter);
            rest = after;
        }
        message.rest = rest.to_vec();
        message
    }

    /// What goes between the MID and the checksum. The bus allows 19 bytes.
    ///
    /// # Errors
    ///
    /// [`J1939Error::InvalidParameter`] if a parameter doesn't have the length that its number
    /// asks for, or can't exist.
    pub fn encode(&self) -> Result<Vec<u8>, J1939Error> {
        let mut bytes = Vec::new();
        for (index, Parameter { pid, data }) in self.parameters.iter().enumerate() {
            let invalid = J1939Error::InvalidParameter(*pid);
            let [low, page] = pid.to_le_bytes();
            if page > 1 || low == SECOND_PAGE {
                return Err(invalid);
            }
            if page == 1 {
                bytes.push(SECOND_PAGE);
            }
            bytes.push(low);
            match Len::of(*pid) {
                Len::Fixed(len) if len != data.len() => return Err(invalid),
                Len::Rest if index + 1 != self.parameters.len() || !self.rest.is_empty() => {
                    return Err(invalid);
                }
                Len::Counted => bytes.push(u8::try_from(data.len()).map_err(|_| invalid)?),
                Len::Fixed(_) | Len::Rest => {}
            }
            bytes.extend(data);
        }
        bytes.extend(&self.rest);
        Ok(bytes)
    }
}

impl Parameter {
    /// A parameter.
    pub fn new(pid: u16, data: impl Into<Vec<u8>>) -> Self {
        Self {
            pid,
            data: data.into(),
        }
    }

    /// The first one, and what comes after it.
    fn split(bytes: &[u8]) -> Option<(Self, &[u8])> {
        let (&first, mut rest) = bytes.split_first()?;
        let mut pid = u16::from(first);
        if first == SECOND_PAGE {
            let (&second, after) = rest.split_first()?;
            if second == SECOND_PAGE {
                return None;
            }
            pid = 0x100 | u16::from(second);
            rest = after;
        }
        let len = match Len::of(pid) {
            Len::Fixed(len) => len,
            Len::Rest => rest.len(),
            Len::Counted => {
                let (&len, after) = rest.split_first()?;
                rest = after;
                len.into()
            }
        };
        let (data, rest) = rest.split_at_checked(len)?;
        Some((Self::new(pid, data), rest))
    }

    /// The value and its unit, for those that are known.
    pub fn value(&self) -> Option<(f64, &'static str)> {
        let (factor, unit) = match self.pid {
            84 | 85 => (0.5, "mph"),
            91 => (0.4, "%"),
            92 => (0.5, "%"),
            190 | 191 => (0.25, "rpm"),
            _ => return None,
        };
        let raw = match self.data[..] {
            [byte] => u16::from(byte),
            [low, high] => u16::from_le_bytes([low, high]),
            _ => return None,
        };
        Some((f64::from(raw) * factor, unit))
    }
}

/// The name of who sends a message, for well-known ones.
pub const fn mid_name(mid: u8) -> Option<&'static str> {
    Some(match mid {
        128 => "Engine #1",
        130 => "Transmission",
        136 => "Brakes, Power Unit (ABS)",
        137 => "Brakes, Trailer (ABS)",
        140 => "Instrument Cluster",
        142 => "Vehicle Management System",
        143 => "Fuel System",
        162 => "Vehicle Navigation",
        171 => "Driver Information",
        178 => "Vehicle Security",
        181 => "Communication Unit",
        190 => "Engine #2",
        _ => return None,
    })
}

/// The name of a parameter, for well-known ones.
pub const fn pid_name(pid: u16) -> Option<&'static str> {
    Some(match pid {
        84 => "Road Speed",
        85 => "Cruise Control Set Speed",
        91 => "Accelerator Pedal",
        92 => "Engine Load",
        100 => "Engine Oil Pressure",
        102 => "Boost Pressure",
        110 => "Engine Coolant Temperature",
        182 => "Trip Fuel",
        190 => "Engine Speed",
        191 => "Transmission Output Shaft Speed",
        245 => "Total Vehicle Distance",
        247 => "Total Engine Hours",
        _ => return None,
    })
}

impl fmt::Display for Parameter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "PID {}", self.pid)?;
        if let Some(name) = pid_name(self.pid) {
            write!(f, " {name}")?;
        }
        if let Some((value, unit)) = self.value() {
            return write!(f, " {value} {unit}");
        }
        self.data
            .iter()
            .try_for_each(|byte| write!(f, " {byte:02X}"))
    }
}

impl fmt::Display for J1587Message {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "MID {}", self.mid)?;
        if let Some(name) = mid_name(self.mid) {
            write!(f, " {name}")?;
        }
        for (index, parameter) in self.parameters.iter().enumerate() {
            write!(f, "{}{parameter}", if index == 0 { ": " } else { ", " })?;
        }
        if !self.rest.is_empty() {
            f.write_str(", incomplete:")?;
            self.rest
                .iter()
                .try_for_each(|byte| write!(f, " {byte:02X}"))?;
        }
        Ok(())
    }
}
