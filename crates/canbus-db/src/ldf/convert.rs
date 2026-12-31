//! What the data of frames means, by an LDF file.

use std::fmt;

use canbus_core::id;
use canbus_core::lin::{LinFrame, LinId};

use super::{Encoding, EncodingValue, Initial, Ldf, LdfFrame, LdfSignal, PhysicalRange};
use crate::database::{BusDef, Contents, Node};
use crate::error::{DbError, Problem, Report, Result};
use crate::message::MessageDef;
use crate::signal::{ByteOrder, Input, Raw, Signal};

/// A value of a signal.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum LdfValue<'a> {
    /// One with a name.
    Name(&'a str),
    /// A number with a scale and maybe a unit.
    Physical(f64, Option<&'a str>),
    /// A number of which nothing else is known, or one in decimal digits.
    Number(u64),
    /// A text.
    Text(String),
    /// Bytes of which nothing else is known.
    Bytes(Vec<u8>),
}

impl fmt::Display for LdfValue<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Name(name) => f.write_str(name),
            // Without the noise of floating point numbers
            Self::Physical(value, unit) => {
                write!(f, "{}", (value * 1e9).round() / 1e9)?;
                unit.map_or(Ok(()), |unit| write!(f, " {unit}"))
            }
            Self::Number(value) => write!(f, "{value}"),
            Self::Text(text) => f.write_str(text),
            Self::Bytes(bytes) => bytes.iter().try_for_each(|byte| write!(f, "{byte:02X}")),
        }
    }
}

/// The bits of a signal, the lowest first in the lowest byte.
fn extract(data: &[u8], start: u32, width: u32) -> Option<u64> {
    let end = start.checked_add(width)?;
    if width > 64 || end as usize > 8 * data.len() {
        return None;
    }
    let bit = |at: u32| u64::from(data[at as usize / 8] >> (at % 8) & 1);
    Some((0..width).fold(0, |value, i| value | bit(start + i) << i))
}

fn insert(data: &mut [u8], start: u32, width: u32, value: u64) {
    for i in 0..width {
        let at = start + i;
        let (byte, bit) = (&mut data[at as usize / 8], at % 8);
        *byte = *byte & !(1 << bit) | u8::from(value >> i & 1 == 1) << bit;
    }
}

impl LdfSignal {
    fn is_array(&self) -> bool {
        matches!(self.initial, Initial::Bytes(_))
    }

    /// The bytes as they are in the data.
    fn bytes(&self, raw: u64) -> Vec<u8> {
        raw.to_le_bytes()[..self.width.div_ceil(8).min(8) as usize].to_vec()
    }

    fn initial_raw(&self) -> u64 {
        match &self.initial {
            Initial::Number(value) => *value,
            Initial::Bytes(bytes) => from_bytes(bytes),
        }
    }

    fn fits(&self, raw: u64) -> bool {
        raw.checked_shr(self.width).unwrap_or(0) == 0
    }

    /// The number that has these bytes in the data, if there are as many.
    fn number_of(&self, bytes: &[u8]) -> Option<u64> {
        (bytes.len() * 8 == self.width as usize).then(|| from_bytes(bytes))
    }
}

/// Up to 8 bytes, the lowest first.
fn from_bytes(bytes: &[u8]) -> u64 {
    let bytes = bytes.iter().take(8).rev();
    bytes.fold(0, |value, byte| value << 8 | u64::from(*byte))
}

impl PhysicalRange {
    #[allow(clippy::cast_precision_loss)]
    fn value(&self, raw: u64) -> f64 {
        raw as f64 * self.scale + self.offset
    }

    fn raw(&self, value: f64) -> Option<u64> {
        let raw = ((value - self.offset) / self.scale).round_ties_even();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // checked
        let raw = (0.0..1.8e19).contains(&raw).then_some(raw as u64)?;
        (self.minimum..=self.maximum).contains(&raw).then_some(raw)
    }
}

impl Encoding {
    fn decode(&self, signal: &LdfSignal, raw: u64) -> Option<LdfValue<'_>> {
        let bytes = || signal.bytes(raw);
        self.values.iter().find_map(|value| match value {
            EncodingValue::Logical(value, name) if *value == raw => Some(match name {
                Some(name) => LdfValue::Name(name),
                None => LdfValue::Number(raw),
            }),
            EncodingValue::Physical(range)
                if !signal.is_array() && (range.minimum..=range.maximum).contains(&raw) =>
            {
                Some(LdfValue::Physical(range.value(raw), range.unit.as_deref()))
            }
            EncodingValue::Bcd => {
                let digits = bytes().into_iter().try_fold(0, |number, digit| {
                    (digit < 10).then(|| number * 10 + u64::from(digit))
                });
                digits.map(LdfValue::Number)
            }
            EncodingValue::Ascii => String::from_utf8(bytes()).ok().map(LdfValue::Text),
            _ => None,
        })
    }

    /// What has to be in the data for a value. `None` if nothing here has it.
    fn encode(&self, signal: &LdfSignal, input: &Input) -> Option<u64> {
        self.values.iter().find_map(|value| match (value, input) {
            (EncodingValue::Logical(raw, Some(name)), Input::Choice(text)) if name == text => {
                Some(*raw)
            }
            (EncodingValue::Logical(raw, None), Input::Int(value))
                if i128::from(*raw) == *value =>
            {
                Some(*raw)
            }
            #[allow(clippy::cast_precision_loss)]
            (EncodingValue::Physical(range), Input::Int(value)) => range.raw(*value as f64),
            (EncodingValue::Physical(range), Input::Float(value)) => range.raw(*value),
            (EncodingValue::Bcd, Input::Int(value)) => {
                let mut rest = u64::try_from(*value).ok()?;
                let mut digits = vec![0; signal.width as usize / 8];
                for digit in digits.iter_mut().rev() {
                    *digit = (rest % 10).to_le_bytes()[0];
                    rest /= 10;
                }
                if rest > 0 {
                    return None;
                }
                signal.number_of(&digits)
            }
            (EncodingValue::Ascii, Input::Choice(text)) => signal.number_of(text.as_bytes()),
            _ => None,
        })
    }

    fn has_numbers(&self) -> bool {
        let mut values = self.values.iter();
        values.any(|value| matches!(value, EncodingValue::Physical(_) | EncodingValue::Bcd))
    }
}

impl Ldf {
    fn check_byte_order(&self) -> Result<()> {
        if self.byte_order == Some(ByteOrder::BigEndian) {
            let what = "signals of LDF files in big endian can't be decoded or encoded";
            return Err(DbError::Unsupported(what.into()));
        }
        Ok(())
    }

    /// The frame with this identifier.
    pub fn frame_for(&self, id: LinId) -> Option<&LdfFrame> {
        self.frames.iter().find(|frame| frame.id == id)
    }

    /// Takes the values out of a frame. In one that several slaves share, the first byte says
    /// whose it is.
    ///
    /// Signals are left out if the frame is too short for them.
    ///
    /// # Errors
    ///
    /// [`DbError::NoMessage`] if the file has no such frame, and [`DbError::Unsupported`] for
    /// signals in big endian.
    pub fn decode(&self, frame: &LinFrame) -> Result<Vec<(&LdfSignal, LdfValue<'_>)>> {
        self.check_byte_order()?;
        let mut events = self.event_triggered_frames.iter();
        let def = match events.find(|event| event.id == frame.id()) {
            Some(event) => {
                let id = frame.data().first().copied().map(LinId::from_low_bits);
                let def = id.and_then(|id| self.frame_for(id));
                def.filter(|def| event.frames.contains(&def.name))
            }
            None => self.frame_for(frame.id()),
        };
        let def = def.ok_or(DbError::NoMessage)?;
        let values = def.signals.iter().filter_map(|(name, start)| {
            let signal = self.signal(name)?;
            let raw = extract(frame.data(), *start, signal.width)?;
            let known = self.encoding(name).and_then(|e| e.decode(signal, raw));
            let value = known.unwrap_or_else(|| {
                if signal.is_array() {
                    LdfValue::Bytes(signal.bytes(raw))
                } else {
                    LdfValue::Number(raw)
                }
            });
            Some((signal, value))
        });
        Ok(values.collect())
    }

    /// Makes an unconditional frame. Signals without a value have their initial one, and bits
    /// without a signal are 1.
    ///
    /// Values are names, texts, or numbers after scaling. [`Input::Raw`] is what is in the
    /// data, where the first byte of an array is the lowest.
    ///
    /// # Errors
    ///
    /// - [`DbError::UnknownMessage`] and [`DbError::UnknownSignal`] if there are none.
    /// - [`DbError::OutOfRange`] and [`DbError::UnknownChoice`] if a signal can't have a value.
    /// - [`DbError::Unsupported`] for signals in big endian, or outside of the frame.
    pub fn encode<N: AsRef<str>, V: Into<Input> + Clone>(
        &self,
        frame: &str,
        values: &[(N, V)],
    ) -> Result<LinFrame> {
        self.check_byte_order()?;
        let def = self.frame(frame);
        let def = def.ok_or_else(|| DbError::UnknownMessage(frame.to_owned()))?;
        for (name, _) in values {
            let name = name.as_ref();
            if !def.signals.iter().any(|(signal, _)| signal == name) {
                return Err(DbError::UnknownSignal(name.to_owned()));
            }
        }
        let mut data = vec![0xFF; def.len().into()];
        for (name, start) in &def.signals {
            let signal = self.signal(name);
            let signal = signal.ok_or_else(|| DbError::UnknownSignal(name.clone()))?;
            let value = values.iter().rev().find(|(n, _)| n.as_ref() == name);
            let raw = match value {
                None => signal.initial_raw(),
                Some((_, value)) => self.to_raw(signal, &value.clone().into())?,
            };
            if extract(&data, *start, signal.width).is_none() {
                return Err(DbError::Unsupported(format!(
                    "the signal `{name}` doesn't fit into `{frame}`"
                )));
            }
            insert(&mut data, *start, signal.width, raw);
        }
        Ok(LinFrame::new(def.id, &data)?.with_checksum(self.checksum(def)))
    }

    fn to_raw(&self, signal: &LdfSignal, input: &Input) -> Result<u64> {
        let encoding = self.encoding(&signal.name);
        let encoded = encoding.and_then(|e| e.encode(signal, input));
        let has_numbers = encoding.is_some_and(Encoding::has_numbers);
        let raw = encoded.or_else(|| match input {
            Input::Raw(raw) => u64::try_from(raw.to_i128()?).ok(),
            Input::Int(value) if !has_numbers => u64::try_from(*value).ok(),
            Input::Float(value) if !has_numbers => {
                u64::try_from(Raw::Float(*value).to_i128()?).ok()
            }
            _ => None,
        });
        raw.filter(|raw| signal.fits(*raw)).ok_or_else(|| {
            let signal = signal.name.clone();
            match input {
                Input::Choice(choice) => DbError::UnknownChoice {
                    signal,
                    choice: choice.clone(),
                },
                other => DbError::OutOfRange {
                    signal,
                    value: other.to_string(),
                },
            }
        })
    }
}

/// As a database.
pub(crate) fn contents(ldf: &Ldf, report: &mut Report) -> Result<Contents> {
    let mut contents = Contents::new();
    if ldf.check_byte_order().is_err() {
        let what = "signals in big endian aren't supported in LDF files";
        report.mistake(Problem::new(None, what))?;
        return Ok(contents);
    }
    let bus = ldf.channel_name.clone().unwrap_or_else(|| "LIN".into());
    let mut def = BusDef::new(bus.clone());
    def.bitrate = Some(ldf.baudrate).filter(|rate| *rate > 0);
    contents.buses.push(def);
    contents.version.clone_from(&ldf.file_revision);
    let nodes = [&ldf.master.name].into_iter().chain(&ldf.slaves);
    contents.nodes = nodes.map(Node::new).collect();
    for frame in &ldf.frames {
        let id = id::standard(frame.id.as_raw().into()).map_err(DbError::from)?;
        let mut message = MessageDef::new(&frame.name, id, frame.len().into());
        message.senders = vec![frame.publisher.clone()];
        message.bus = Some(bus.clone());
        // Names that aren't there were reported already.
        let signals = frame.signals.iter();
        let signals = signals.filter_map(|(name, start)| Some((ldf.signal(name)?, *start)));
        message.signals = signals
            .map(|(signal, start)| convert(signal, start, ldf.encoding(&signal.name)))
            .collect();
        contents.messages.push(message);
    }
    Ok(contents)
}

fn convert(signal: &LdfSignal, start: u32, encoding: Option<&Encoding>) -> Signal {
    let mut def = Signal::new(&signal.name, start, signal.width);
    let mut initial = signal.initial_raw();
    if signal.is_array() && start % 8 == 0 {
        // The first byte of an array comes first, also when it is shown as a number.
        def.byte_order = ByteOrder::BigEndian;
        def.start = start + 7;
        initial = initial.swap_bytes() >> (64 - signal.width.min(64));
    }
    #[allow(clippy::cast_precision_loss)]
    if initial < 1 << 53 {
        def.initial = Some(initial as f64);
    }
    def.receivers.clone_from(&signal.subscribers);
    let values = encoding.map_or(&[][..], |encoding| &encoding.values);
    let mut ranges = Vec::new();
    for value in values {
        match value {
            EncodingValue::Logical(value, Some(name)) => def.choices.insert(*value, name.clone()),
            EncodingValue::Physical(range) if !signal.is_array() => ranges.push(range),
            _ => {}
        }
    }
    // A signal of a database has one scale. With several, only the number in the data is right.
    let same = |a: &PhysicalRange, b: &PhysicalRange| {
        a.scale.to_bits() == b.scale.to_bits()
            && a.offset.to_bits() == b.offset.to_bits()
            && a.unit == b.unit
    };
    if let Some((first, others)) = ranges.split_first() {
        if first.scale != 0.0 && others.iter().all(|other| same(first, other)) {
            (def.scale, def.offset) = (first.scale, first.offset);
            def.unit.clone_from(&first.unit);
            let limits = ranges.iter().flat_map(|r| [r.minimum, r.maximum]);
            let limits: Vec<f64> = limits.map(|raw| first.value(raw)).collect();
            def.minimum = limits.iter().copied().reduce(f64::min);
            def.maximum = limits.iter().copied().reduce(f64::max);
        }
    }
    def
}
