//! [`Signal`]: a value in the data of a message.

use std::fmt;
use std::iter;
use std::ops::RangeInclusive;

use crate::attributes::Attributes;
use crate::codec::Codec;
use crate::error::{DbError, Result};

/// Which byte of a signal comes first.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ByteOrder {
    /// The least significant one, also called Intel.
    #[default]
    LittleEndian,
    /// The most significant one, also called Motorola.
    BigEndian,
}

/// What the bits of a signal are.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ValueType {
    /// A number from 0 on.
    #[default]
    Unsigned,
    /// A number in two's complement.
    Signed,
    /// A floating point number of 16, 32 or 64 bits.
    Float,
}

/// Names for some values of a signal.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Choices(Vec<(i128, String)>);

impl Choices {
    /// No names.
    pub fn new() -> Self {
        Self::default()
    }

    /// Names a value, in place of the name that it had.
    pub fn insert(&mut self, value: impl Into<i128>, name: impl Into<String>) {
        let (value, name) = (value.into(), name.into());
        match self.0.iter_mut().find(|(v, _)| *v == value) {
            Some(entry) => entry.1 = name,
            None => self.0.push((value, name)),
        }
    }

    /// The name of a value, as it is in the data.
    pub fn name(&self, value: impl Into<i128>) -> Option<&str> {
        let value = value.into();
        let entry = self.0.iter().find(|(v, _)| *v == value);
        entry.map(|(_, name)| name.as_str())
    }

    /// The value that has a name.
    pub fn value(&self, name: &str) -> Option<i128> {
        let entry = self.0.iter().find(|(_, n)| n == name);
        entry.map(|(value, _)| *value)
    }

    /// All values and their names, as in the file.
    pub fn iter(&self) -> impl Iterator<Item = (i128, &str)> {
        self.0.iter().map(|(value, name)| (*value, name.as_str()))
    }

    /// How many values have a name.
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// Whether none has.
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

impl<V: Into<i128>, N: Into<String>> FromIterator<(V, N)> for Choices {
    fn from_iter<I: IntoIterator<Item = (V, N)>>(entries: I) -> Self {
        let mut choices = Self::new();
        for (value, name) in entries {
            choices.insert(value, name);
        }
        choices
    }
}

/// When a multiplexed signal is there: another signal has one of some values.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Multiplexer {
    /// The name of the other signal.
    pub signal: String,
    /// The values, as they are in the data.
    pub values: Vec<RangeInclusive<u64>>,
}

/// A value in the data of a message: where its bits are, and what they mean.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Signal {
    /// The name.
    pub name: String,
    /// The first bit. Bits are counted from the lowest of each byte, so that 8 is the lowest
    /// of the second. In little endian, this is the lowest bit of the signal; in big endian,
    /// the highest. This is how DBC files have it.
    pub start: u32,
    /// How many bits there are.
    pub length: u32,
    /// The order of the bytes.
    pub byte_order: ByteOrder,
    /// What the bits are.
    pub value_type: ValueType,
    /// What the number in the data is multiplied with,
    pub scale: f64,
    /// and what is then added.
    pub offset: f64,
    /// The smallest value, after scaling.
    pub minimum: Option<f64>,
    /// The largest value, after scaling.
    pub maximum: Option<f64>,
    /// The unit, after scaling.
    pub unit: Option<String>,
    /// Names for values, before scaling.
    pub choices: Choices,
    /// When the signal is there, if not always.
    pub multiplexer: Option<Multiplexer>,
    /// Whether others depend on it.
    pub is_multiplexer: bool,
    /// The value to send as long as there is no other, before scaling.
    pub initial: Option<f64>,
    /// The suspect parameter number, in J1939.
    pub spn: Option<u32>,
    /// What the file says about it.
    pub comment: Option<String>,
    /// The nodes that use it.
    pub receivers: Vec<String>,
    /// Other attributes, in DBC files.
    pub attributes: Attributes,
    /// The name of at most 32 characters that a DBC file has in place of a longer one.
    pub short_name: Option<String>,
}

impl Signal {
    /// An unsigned number in little endian, without scaling.
    pub fn new(name: impl Into<String>, start: u32, length: u32) -> Self {
        Self {
            name: name.into(),
            start,
            length,
            byte_order: ByteOrder::default(),
            value_type: ValueType::default(),
            scale: 1.0,
            offset: 0.0,
            minimum: None,
            maximum: None,
            unit: None,
            choices: Choices::new(),
            multiplexer: None,
            is_multiplexer: false,
            initial: None,
            spn: None,
            comment: None,
            receivers: Vec::new(),
            attributes: Attributes::new(),
            short_name: None,
        }
    }

    /// The value after scaling.
    #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
    pub fn physical(&self, raw: &Raw) -> f64 {
        // Large numbers lose less if they are only converted at the end.
        if let (Some(raw), true) = (raw.to_i128(), self.has_whole_scaling()) {
            let value = raw.checked_mul(self.scale as i128);
            let value = value.and_then(|value| value.checked_add(self.offset as i128));
            if let (Some(value), true) = (value, raw.unsigned_abs() > 1 << 53) {
                return value as f64;
            }
        }
        self.scaled(raw.to_f64())
    }

    #[inline]
    pub(crate) fn scaled(&self, raw: f64) -> f64 {
        raw * self.scale + self.offset
    }

    fn has_whole_scaling(&self) -> bool {
        let whole = |x: f64| x.fract() == 0.0 && x.abs() < 9e15;
        whole(self.scale) && whole(self.offset)
    }

    /// The name of a value.
    pub fn choice(&self, raw: &Raw) -> Option<&str> {
        if self.choices.is_empty() {
            return None;
        }
        self.choices.name(raw.to_i128()?)
    }

    /// What has to be in the data for a value.
    #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
    pub(crate) fn to_raw(&self, codec: &Codec, input: &Input, check: bool) -> Result<Raw> {
        let out_of_range = || DbError::OutOfRange {
            signal: self.name.clone(),
            value: input.to_string(),
        };
        let physical = match input {
            Input::Int(value) => *value as f64,
            Input::Float(value) => *value,
            Input::Raw(raw) => {
                return Some(raw.clone())
                    .filter(|r| codec.fits(r))
                    .ok_or_else(out_of_range);
            }
            Input::Choice(name) => {
                let value = self.choices.value(name);
                let value = value.ok_or_else(|| DbError::UnknownChoice {
                    signal: self.name.clone(),
                    choice: name.clone(),
                })?;
                let raw = Raw::from_i128(value).filter(|r| codec.fits(r));
                return raw.ok_or_else(out_of_range);
            }
        };
        let raw = match input {
            Input::Int(value) if self.has_whole_scaling() && !codec.is_float() => {
                let scale = self.scale as i128;
                value
                    .checked_sub(self.offset as i128)
                    .filter(|value| value.checked_rem(scale) == Some(0))
                    .and_then(|value| Raw::from_i128(value.checked_div(scale)?))
            }
            _ => None,
        };
        let raw = raw.unwrap_or_else(|| {
            let raw = (physical - self.offset) / self.scale;
            if codec.is_float() {
                Raw::Float(raw)
            } else {
                Raw::Float(raw.round_ties_even())
            }
        });
        // The limits can leave out values with a name, such as "not available".
        if check && self.choice(&raw).is_none() {
            let tolerance = self.scale.abs() * 1e-6;
            let below = self.minimum.is_some_and(|min| physical < min - tolerance);
            let above = self.maximum.is_some_and(|max| physical > max + tolerance);
            if below || above {
                return Err(out_of_range());
            }
        }
        Some(raw).filter(|r| codec.fits(r)).ok_or_else(out_of_range)
    }

    /// What is sent as long as there is no value.
    pub(crate) fn initial_raw(&self, codec: &Codec) -> Raw {
        let initial = self.initial.map(Raw::Float);
        initial
            .filter(|raw| codec.fits(raw))
            .unwrap_or(Raw::Unsigned(0))
    }
}

impl Multiplexer {
    /// With a single value.
    pub fn new(signal: impl Into<String>, value: u64) -> Self {
        Self {
            signal: signal.into(),
            values: iter::once(value..=value).collect(),
        }
    }
}

/// The value of a signal as it is in the data, before scaling.
#[derive(Debug, Clone, PartialEq)]
pub enum Raw {
    /// Of an unsigned signal.
    Unsigned(u64),
    /// Of a signed one.
    Signed(i64),
    /// Of one with floating point numbers.
    Float(f64),
    /// The bits of one that has more than 64, the highest first.
    Wide(Vec<u8>),
}

impl Raw {
    /// As a floating point number, which is exact up to 2⁵³.
    #[allow(clippy::cast_precision_loss)]
    pub fn to_f64(&self) -> f64 {
        match self {
            Self::Unsigned(value) => *value as f64,
            Self::Signed(value) => *value as f64,
            Self::Float(value) => *value,
            Self::Wide(bytes) => {
                let add = |sum: f64, byte: &u8| sum * 256.0 + f64::from(*byte);
                bytes.iter().fold(0.0, add)
            }
        }
    }

    /// As a whole number, if it is one that fits.
    pub fn to_i128(&self) -> Option<i128> {
        match self {
            Self::Unsigned(value) => Some((*value).into()),
            Self::Signed(value) => Some((*value).into()),
            #[allow(clippy::cast_possible_truncation)] // checked
            Self::Float(value) => {
                (value.fract() == 0.0 && value.abs() < 1e38).then_some(*value as i128)
            }
            Self::Wide(bytes) => {
                let used = bytes.iter().skip_while(|b| **b == 0);
                if used.clone().count() > 15 {
                    return None;
                }
                Some(used.fold(0, |sum, byte| sum << 8 | i128::from(*byte)))
            }
        }
    }

    fn from_i128(value: i128) -> Option<Self> {
        let unsigned = u64::try_from(value).map(Self::Unsigned);
        unsigned
            .or_else(|_| i64::try_from(value).map(Self::Signed))
            .ok()
    }
}

/// `1500`, `-40`, `0.5`, or `0x…` for more than 64 bits.
impl fmt::Display for Raw {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unsigned(value) => write!(f, "{value}"),
            Self::Signed(value) => write!(f, "{value}"),
            Self::Float(value) => write!(f, "{value}"),
            Self::Wide(bytes) => {
                f.write_str("0x")?;
                bytes.iter().try_for_each(|byte| write!(f, "{byte:02X}"))
            }
        }
    }
}

/// A value to put into a signal. Numbers and texts convert into it.
#[derive(Debug, Clone, PartialEq)]
pub enum Input {
    /// A whole number, after scaling.
    Int(i128),
    /// A number, after scaling.
    Float(f64),
    /// The name of a value.
    Choice(String),
    /// What is in the data, before scaling.
    Raw(Raw),
}

impl fmt::Display for Input {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Int(value) => write!(f, "{value}"),
            Self::Float(value) => write!(f, "{value}"),
            Self::Choice(name) => f.write_str(name),
            Self::Raw(raw) => write!(f, "raw {raw}"),
        }
    }
}

macro_rules! input_from {
    ($($from:ty => $variant:ident),*) => {$(
        impl From<$from> for Input {
            fn from(value: $from) -> Self {
                Self::$variant(value.into())
            }
        }
    )*};
}
input_from!(
    i8 => Int, i16 => Int, i32 => Int, i64 => Int, i128 => Int,
    u8 => Int, u16 => Int, u32 => Int, u64 => Int, bool => Int,
    f32 => Float, f64 => Float, &str => Choice, String => Choice, Raw => Raw
);
