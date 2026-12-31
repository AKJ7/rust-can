//! OBD-II (SAE J1979, ISO 15031-5): what every car answers about its emissions, engine and
//! fault codes.
//!
//! [`Obd`] finds out how a car wants to be asked, and asks all of its control units at once:
//!
//! | Bus | Cars | rust-can's interface |
//! | --- | --- | --- |
//! | CAN, with 11 or 29 bits | since about 2003, all since 2008 | any for CAN |
//! | CAN, with UDS (SAE J1979-2) | since about 2023 | any for CAN |
//! | J1850 VPW | of GM and others, until 2007 | `elm327_vpw` |
//! | ISO 9141-2 and ISO 14230 | others, until 2007 | `elm327_kline`; for ISO 14230 also `kline_raw` |
//!
//! [`Pid::values`], [`describe`] and [`Status`] read the data, also without `std`.
//!
//! # Sources
//!
//! The standards aren't free. The formulas are those of `CANExplorer`, and were compared with
//! the tables of `OBDb` and python-OBD. The descriptions of fault codes are in this crate's own
//! words. Less certain are:
//!
//! - **SAE J1979-2:** the identifiers and masks are those of ISO 27145. Freeze frames are
//!   missing.
//! - **Test results** of buses before CAN, whose tests only the manufacturer knows.
//!
//! It has been tried on simulated cars only.

#[cfg(feature = "std")]
mod client;
mod codes;
#[cfg(feature = "decode")]
mod decode;
mod values;

use alloc::vec::Vec;
use core::fmt;

#[cfg(feature = "std")]
pub use client::{Identifiers, Obd};
pub use codes::describe;
#[cfg(feature = "decode")]
pub use decode::ObdDecoder;
pub use values::{Pid, Quantity, Value};

pub use crate::sae::{ParseSaeCodeError, SaeCode};

/// A control unit, by the identifier that its answers have on CAN, or its address on other
/// buses. Displayed in hexadecimal digits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Unit(pub u32);

impl fmt::Display for Unit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:02X}", self.0)
    }
}

/// What a control unit measured.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Reading {
    /// Who measured it.
    pub unit: Unit,
    /// What it is.
    pub pid: Pid,
    /// The data as it came.
    pub data: Vec<u8>,
}

impl Reading {
    /// What the data means: [`Pid::values`].
    pub fn values(&self) -> Vec<Value> {
        self.pid.values(&self.data)
    }
}

/// Which fault codes to read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum DtcKind {
    /// Those for which the warning lamp is on.
    Stored,
    /// Those that were found once, and are not sure yet.
    Pending,
    /// Those that clearing doesn't remove. Only cars since about 2010 have them.
    Permanent,
}

/// A fault code. Displayed such as `P0420`, or `P0420-00` with a failure type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct ObdDtc {
    /// Who has it.
    pub unit: Unit,
    /// The code. [`describe`] says what it means.
    pub code: SaeCode,
    /// In what way it failed. Only cars with UDS say so.
    pub failure_type: Option<u8>,
}

impl fmt::Display for ObdDtc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.code)?;
        match self.failure_type {
            Some(kind) => write!(f, "-{kind:02X}"),
            None => Ok(()),
        }
    }
}

/// The warning lamp, and which parts of the car were tested: the data of [`Pid::STATUS`] and
/// [`Pid::STATUS_THIS_TRIP`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Status {
    /// Whether the warning lamp is on. Always `false` for [`Pid::STATUS_THIS_TRIP`].
    pub warning_lamp: bool,
    /// How many fault codes are stored.
    pub codes: u8,
    /// The parts that the car has a test for, and whether it is complete.
    pub monitors: Vec<(&'static str, bool)>,
}

impl Status {
    /// Reads the four bytes. `None` if there are fewer.
    pub fn from_data(data: &[u8]) -> Option<Self> {
        let &[a, b, c, d, ..] = data else {
            return None;
        };
        let always = ["misfires", "fuel system", "components"];
        // Bit 3 is for engines without spark plugs.
        let others = if b & 8 == 0 {
            [
                "catalyst",
                "heated catalyst",
                "fuel vapour system",
                "secondary air",
                "particle filter",
                "oxygen sensors",
                "oxygen sensor heaters",
                "exhaust gas recirculation",
            ]
        } else {
            [
                "hydrocarbon catalyst",
                "nitrogen oxide catalyst",
                "",
                "boost pressure",
                "",
                "exhaust gas sensors",
                "particle filter",
                "exhaust gas recirculation",
            ]
        };
        let mut monitors = Vec::new();
        for (bit, name) in always.into_iter().enumerate() {
            if b >> bit & 1 != 0 {
                monitors.push((name, b >> (bit + 4) & 1 == 0));
            }
        }
        for (bit, name) in others.into_iter().enumerate() {
            if c >> bit & 1 != 0 && !name.is_empty() {
                monitors.push((name, d >> bit & 1 == 0));
            }
        }
        Some(Self {
            warning_lamp: a & 0x80 != 0,
            codes: a & 0x7F,
            monitors,
        })
    }
}

/// How a test of the car itself went.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct TestResult {
    /// Who tested.
    pub unit: Unit,
    /// What was tested. Unknown on buses before CAN.
    pub monitor: Option<u8>,
    /// Which test it was. From `80` on, only the manufacturer knows.
    pub test: u8,
    /// How the numbers are scaled. Unknown on buses before CAN.
    pub scaling: Option<u8>,
    /// What was measured.
    pub value: u16,
    /// The lowest value that is all right.
    pub min: Option<u16>,
    /// The highest value that is all right.
    pub max: Option<u16>,
}

impl TestResult {
    /// Reads the results in an answer about a monitor on CAN, each with 8 bytes.
    #[cfg(feature = "std")]
    fn from_can(unit: Unit, monitor: u8, data: &[u8]) -> impl Iterator<Item = Self> + '_ {
        data.chunks_exact(8).map(move |d| {
            let number = |at| u16::from_be_bytes([d[at], d[at + 1]]);
            Self {
                unit,
                monitor: Some(monitor),
                test: d[0],
                scaling: Some(d[1]),
                value: number(2),
                min: Some(number(4)),
                max: Some(number(6)),
            }
        })
    }

    fn number(&self, raw: u16) -> f64 {
        if self.scaling.is_some_and(|id| id >= 0x80) {
            f64::from(i16::from_be_bytes(raw.to_be_bytes()))
        } else {
            f64::from(raw)
        }
    }

    /// Whether the value is within its limits.
    pub fn passed(&self) -> bool {
        let value = self.number(self.value);
        self.min.is_none_or(|min| self.number(min) <= value)
            && self.max.is_none_or(|max| value <= self.number(max))
    }

    /// A value of this test as a quantity, if this crate knows the scaling.
    pub fn scaled(&self, raw: u16) -> Option<Quantity> {
        let (factor, offset, unit) = values::scaling(self.scaling?)?;
        Some(Quantity::Number(self.number(raw) * factor + offset, unit))
    }

    /// What was tested, if this crate knows it.
    pub fn name(&self) -> Option<&'static str> {
        Some(match self.monitor? {
            0x01..=0x10 => "oxygen sensor",
            0x21..=0x24 => "catalyst",
            0x31..=0x34 => "exhaust gas recirculation",
            0x35..=0x38 => "valve timing",
            0x39..=0x3D => "fuel vapour system",
            0x41..=0x50 => "oxygen sensor heater",
            0x61..=0x64 => "heated catalyst",
            0x71..=0x74 => "secondary air",
            0x81..=0x84 => "fuel system",
            0x85 | 0x86 => "boost pressure",
            0x90 | 0x91 => "nitrogen oxide adsorber",
            0x98 | 0x99 => "nitrogen oxide catalyst",
            0xA1..=0xAD => "misfires",
            0xB0 | 0xB1 => "particle filter",
            _ => return None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status() {
        // CANExplorer's simulated car: all three common tests, all of them complete.
        let status = Status::from_data(&[0x82, 0x07, 0xFF, 0x00]).unwrap();
        assert!(status.warning_lamp);
        assert_eq!((status.codes, status.monitors.len()), (2, 11));
        assert!(status.monitors.iter().all(|(_, complete)| *complete));
        let diesel = Status::from_data(&[0, 0x1F, 0x0D, 0x08]).unwrap();
        assert!(!diesel.warning_lamp);
        assert_eq!(
            diesel.monitors,
            [
                ("misfires", false),
                ("fuel system", true),
                ("components", true),
                ("hydrocarbon catalyst", true),
                ("boost pressure", false),
            ]
        );
        assert_eq!(Status::from_data(&[1, 2, 3]), None);
    }
}
