//! Option values, and reading them as the type a backend wants.

use std::collections::BTreeSet;
use std::fmt;

use super::BusConfig;
use crate::{Error, ErrorKind, Result};

/// The value of a backend-specific option in [`BusConfig::extra`].
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    /// True or false.
    Bool(bool),
    /// An integer.
    Int(i64),
    /// A number with a fraction.
    Float(f64),
    /// Text.
    String(String),
}

impl Value {
    /// Converts text from a file or environment variable by python-can's rules:
    /// `500` becomes an integer, `87.5` a float, `true` (in any case) a bool, and
    /// anything else stays text.
    pub fn from_text(text: &str) -> Self {
        if let Ok(b) = text.to_ascii_lowercase().parse() {
            return Self::Bool(b);
        }
        if let Ok(i) = text.parse() {
            return Self::Int(i);
        }
        // Only digits with a point: `1e5`, `inf` and `nan` stay text.
        let mantissa = text.split('e').next().unwrap_or_default();
        if mantissa.contains('.')
            && mantissa.ends_with(|c: char| c.is_ascii_digit())
            && is_plain_decimal(mantissa)
        {
            if let Ok(f) = text.parse() {
                return Self::Float(f);
            }
        }
        Self::String(text.to_owned())
    }

    /// This value as a bool: also from 0 and 1, and the words `true`/`false`,
    /// `yes`/`no` and `on`/`off`.
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            Self::Int(0) => Some(false),
            Self::Int(1) => Some(true),
            Self::String(s) => match s.to_ascii_lowercase().as_str() {
                "true" | "yes" | "on" | "1" => Some(true),
                "false" | "no" | "off" | "0" => Some(false),
                _ => None,
            },
            Self::Int(_) | Self::Float(_) => None,
        }
    }

    /// This value as an integer, also from text.
    pub fn as_int(&self) -> Option<i64> {
        match self {
            Self::Int(i) => Some(*i),
            Self::String(s) => s.parse().ok(),
            Self::Bool(_) | Self::Float(_) => None,
        }
    }
}

fn is_plain_decimal(s: &str) -> bool {
    s.strip_prefix(['+', '-'])
        .unwrap_or(s)
        .chars()
        .all(|c| c.is_ascii_digit() || c == '.')
}

impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Bool(v) => v.fmt(f),
            Self::Int(v) => v.fmt(f),
            Self::Float(v) => v.fmt(f),
            Self::String(v) => v.fmt(f),
        }
    }
}

impl From<bool> for Value {
    fn from(v: bool) -> Self {
        Self::Bool(v)
    }
}

impl From<i64> for Value {
    fn from(v: i64) -> Self {
        Self::Int(v)
    }
}

impl From<i32> for Value {
    fn from(v: i32) -> Self {
        Self::Int(v.into())
    }
}

impl From<u32> for Value {
    fn from(v: u32) -> Self {
        Self::Int(v.into())
    }
}

impl From<f64> for Value {
    fn from(v: f64) -> Self {
        Self::Float(v)
    }
}

impl From<&str> for Value {
    fn from(v: &str) -> Self {
        Self::String(v.to_owned())
    }
}

impl From<String> for Value {
    fn from(v: String) -> Self {
        Self::String(v)
    }
}

pub(super) fn wrong_type(key: &str, value: &Value, wanted: &str) -> Error {
    Error::new(
        ErrorKind::InvalidInput,
        format!("`{key}` must be {wanted}, not `{value}`"),
    )
}

/// Reads a backend's own options out of [`BusConfig::extra`], keeping track of which
/// ones the backend knows.
///
/// ```
/// use canbus::{BusConfig, Options};
///
/// let config = BusConfig::new("mybackend", "0").with_extra("rate", 5).with_extra("tpyo", 1);
/// let mut options = Options::new(&config);
/// assert_eq!(options.int::<u32>("rate")?, Some(5));
/// assert_eq!(options.finish(), ["tpyo"]);
/// # Ok::<(), canbus::Error>(())
/// ```
#[derive(Debug)]
pub struct Options<'a> {
    config: &'a BusConfig,
    known: BTreeSet<&'static str>,
}

impl<'a> Options<'a> {
    /// The options of a configuration.
    pub fn new(config: &'a BusConfig) -> Self {
        Self {
            config,
            known: BTreeSet::new(),
        }
    }

    /// The value of an option as given, if it was.
    pub fn get(&mut self, key: &'static str) -> Option<&'a Value> {
        self.known.insert(key);
        self.config.extra.get(key)
    }

    /// An option that is on or off.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if it is something else.
    pub fn bool(&mut self, key: &'static str) -> Result<Option<bool>> {
        self.get(key)
            .map(|v| {
                v.as_bool()
                    .ok_or_else(|| wrong_type(key, v, "true or false"))
            })
            .transpose()
    }

    /// An integer option.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if it is not an integer, or doesn't fit in `T`.
    pub fn int<T: TryFrom<i64>>(&mut self, key: &'static str) -> Result<Option<T>> {
        self.get(key)
            .map(|v| {
                v.as_int()
                    .and_then(|i| T::try_from(i).ok())
                    .ok_or_else(|| wrong_type(key, v, "an integer in range"))
            })
            .transpose()
    }

    /// A text option. Numbers and bools are turned back into text.
    pub fn string(&mut self, key: &'static str) -> Option<String> {
        self.get(key).map(ToString::to_string)
    }

    /// Logs a warning for each option that was never asked for, and returns their
    /// names. Call it after reading every option.
    pub fn finish(self) -> Vec<&'a str> {
        let unknown: Vec<&str> = self
            .config
            .extra
            .keys()
            .map(String::as_str)
            .filter(|k| !self.known.contains(k))
            .collect();
        for key in &unknown {
            log::warn!("{}: unknown option `{key}` ignored", self.config.interface);
        }
        unknown
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_is_converted_as_python_can_does() {
        for (text, want) in [
            ("500000", Value::Int(500_000)),
            ("-3", Value::Int(-3)),
            ("+3", Value::Int(3)),
            ("87.5", Value::Float(87.5)),
            (".5", Value::Float(0.5)),
            ("1.5e3", Value::Float(1500.0)),
            ("True", Value::Bool(true)),
            ("FALSE", Value::Bool(false)),
        ] {
            assert_eq!(Value::from_text(text), want, "{text}");
        }
        for text in ["1e5", "inf", "nan", "5.", "yes", "0x10", "", "1.2.3", "."] {
            assert_eq!(Value::from_text(text), Value::from(text), "{text}");
        }
    }
}
