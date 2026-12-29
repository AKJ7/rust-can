//! [`MessageDef`], and what it means for data: [`MessageRef`] and [`Decoded`].

use std::fmt;
use std::ops::Deref;
use std::time::Duration;

use canbus_core::frame::fd_padded_len;
use canbus_core::{DataFrame, FdFrame, Frame, Id, IdExt as _};

use crate::attributes::Attributes;
use crate::error::{DbError, Result};
use crate::layout::Layout;
use crate::signal::{ByteOrder, Input, Raw, Signal};

/// The longest data that a CAN FD frame has.
const FD_MAX_LEN: usize = 64;

/// A message: its identifier, and the signals in its data.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct MessageDef {
    /// The name.
    pub name: String,
    /// The identifier. In J1939, its priority and addresses are examples.
    pub id: Id,
    /// How many bytes of data it has. J1939 sends more than 8 in several frames.
    pub length: u16,
    /// The signals.
    pub signals: Vec<Signal>,
    /// The messages in its data, if it is a container.
    pub container: Option<Container>,
    /// Which message this is, if it is in a container.
    pub header_id: Option<u32>,
    /// Whether it is sent as a CAN FD frame.
    pub is_fd: bool,
    /// Whether frames belong to it by their parameter group, whoever sends them.
    pub is_j1939: bool,
    /// The nodes that send it.
    pub senders: Vec<String>,
    /// How often it is sent.
    pub cycle_time: Option<Duration>,
    /// The bus that it is on.
    pub bus: Option<String>,
    /// What the file says about it.
    pub comment: Option<String>,
    /// What bytes without signals have if [`EncodeOptions::pad`] is set.
    pub unused_bits: u8,
    /// Other attributes, in DBC files.
    pub attributes: Attributes,
    /// The name of at most 32 characters that a DBC file has in place of a longer one.
    pub short_name: Option<String>,
}

/// What a container frame of AUTOSAR can have in its data.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Container {
    /// The order of the bytes in the headers.
    pub header_byte_order: ByteOrder,
    /// The messages. Any of them can be there, in any order.
    pub messages: Vec<MessageDef>,
}

impl MessageDef {
    /// A message without signals.
    pub fn new(name: impl Into<String>, id: impl Into<Id>, length: u16) -> Self {
        Self {
            name: name.into(),
            id: id.into(),
            length,
            signals: Vec::new(),
            container: None,
            header_id: None,
            is_fd: false,
            is_j1939: false,
            senders: Vec::new(),
            cycle_time: None,
            bus: None,
            comment: None,
            unused_bits: 0xFF,
            attributes: Attributes::new(),
            short_name: None,
        }
    }

    /// The signal with this name.
    pub fn signal(&self, name: &str) -> Option<&Signal> {
        self.signals.iter().find(|signal| signal.name == name)
    }

    pub(crate) fn key(&self) -> (u32, bool) {
        (self.id.as_raw(), self.id.is_extended())
    }
}

/// How to put values into data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct EncodeOptions {
    /// Allow values outside of the limits in the file, as long as the signal has enough bits.
    pub ignore_limits: bool,
    /// Fill bits that belong to no signal with [`MessageDef::unused_bits`], not with zeros.
    pub pad: bool,
    /// Leave out values for signals that aren't there, instead of failing.
    pub ignore_inactive: bool,
}

impl EncodeOptions {
    /// Values have to be within their limits, and other bits are 0.
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets [`EncodeOptions::ignore_limits`].
    #[must_use]
    pub fn with_ignore_limits(mut self, ignore: bool) -> Self {
        self.ignore_limits = ignore;
        self
    }

    /// Sets [`EncodeOptions::pad`].
    #[must_use]
    pub fn with_pad(mut self, pad: bool) -> Self {
        self.pad = pad;
        self
    }

    /// Sets [`EncodeOptions::ignore_inactive`].
    #[must_use]
    pub fn with_ignore_inactive(mut self, ignore: bool) -> Self {
        self.ignore_inactive = ignore;
        self
    }
}

/// A message of a [`Database`](crate::Database), which can decode and encode its data.
///
/// It has the fields of its [`MessageDef`].
#[derive(Debug, Clone, Copy)]
pub struct MessageRef<'a> {
    pub(crate) def: &'a MessageDef,
    pub(crate) layout: &'a Layout,
}

impl Deref for MessageRef<'_> {
    type Target = MessageDef;

    fn deref(&self) -> &MessageDef {
        self.def
    }
}

impl<'a> MessageRef<'a> {
    /// The definition, for as long as the database lives.
    pub fn definition(self) -> &'a MessageDef {
        self.def
    }

    /// Takes the values out of data, such as that of a J1939 message of several frames.
    ///
    /// Signals are left out if the data is too short for them, or if a multiplexer says that
    /// others are there.
    pub fn decode(&self, data: &[u8]) -> Decoded<'a> {
        let signals = self.def.signals.iter().zip(&self.layout.signals);
        let signals = signals
            .filter(|(_, compiled)| compiled.is_active(data))
            .filter_map(|(signal, compiled)| {
                let raw = compiled.codec.as_ref()?.raw(data)?;
                Some(DecodedSignal { signal, raw })
            });
        let mut found = Vec::with_capacity(self.def.signals.len());
        found.extend(signals);
        Decoded {
            message: self.def,
            signals: found,
            contained: self.contained(data).collect(),
        }
    }

    /// The messages in the data of a container.
    fn contained(&self, data: &[u8]) -> impl Iterator<Item = Contained<'a>> {
        let (def, layout) = (self.def, self.layout);
        let container = def.container.iter();
        container.flat_map(move |container| {
            let find = |id| {
                let mut messages = container.messages.iter().zip(&layout.contained);
                let found = messages.find(|(def, _)| def.header_id == Some(id));
                found.map(|(def, layout)| MessageRef { def, layout })
            };
            split_container(data, container.header_byte_order)
                .into_iter()
                .map(move |(header_id, data)| Contained {
                    header_id,
                    data: data.to_vec(),
                    message: find(header_id).map(|message| message.decode(data)),
                })
        })
    }

    /// Puts values into data. Signals without one have their initial value, or else 0.
    ///
    /// # Errors
    ///
    /// Those of [`Database::encode`](crate::Database::encode).
    pub fn encode<N: AsRef<str>, V: Into<Input> + Clone>(
        &self,
        values: &[(N, V)],
    ) -> Result<Vec<u8>> {
        self.encode_with(values, EncodeOptions::default())
    }

    /// The same with options.
    ///
    /// # Errors
    ///
    /// Those of [`Database::encode`](crate::Database::encode).
    pub fn encode_with<N: AsRef<str>, V: Into<Input> + Clone>(
        &self,
        values: &[(N, V)],
        options: EncodeOptions,
    ) -> Result<Vec<u8>> {
        if self.def.container.is_some() {
            return Err(DbError::Unsupported(format!(
                "the message `{}` contains others: use `encode_container`",
                self.def.name
            )));
        }
        let mut inputs: Vec<Option<Input>> = vec![None; self.def.signals.len()];
        for (name, value) in values {
            let name = name.as_ref();
            let at = self.def.signals.iter().position(|s| s.name == name);
            let at = at.ok_or_else(|| DbError::UnknownSignal(name.to_owned()))?;
            inputs[at] = Some(value.clone().into());
        }
        let fill = if options.pad { self.def.unused_bits } else { 0 };
        let mut data = vec![fill; self.def.length.into()];
        // Multiplexers come before what depends on them.
        for &at in &self.layout.order {
            let (signal, compiled) = (&self.def.signals[at], &self.layout.signals[at]);
            let codec = compiled.codec.as_ref().filter(|c| c.end() <= data.len());
            let input = inputs[at].take();
            if !compiled.is_active(&data) {
                if input.is_some() && !options.ignore_inactive {
                    return Err(DbError::Inactive(signal.name.clone()));
                }
                continue;
            }
            let raw = match (codec, input) {
                (Some(codec), Some(input)) => {
                    signal.to_raw(codec, &input, !options.ignore_limits)?
                }
                (Some(codec), None) => signal.initial_raw(codec),
                (None, None) => continue,
                (None, Some(_)) => {
                    return Err(DbError::Unsupported(format!(
                        "the signal `{}` doesn't fit into its message",
                        signal.name
                    )));
                }
            };
            if let Some(codec) = codec {
                codec.insert(&mut data, &raw);
            }
        }
        Ok(data)
    }

    /// Puts messages into the data of a container, each with its header. The data is as
    /// long as they need.
    ///
    /// # Errors
    ///
    /// - [`DbError::Unsupported`] if this is no container, or there are more than fit.
    /// - [`DbError::UnknownMessage`] if it can't have one of them.
    /// - Those of [`Database::encode`](crate::Database::encode).
    pub fn encode_container<M: AsRef<str>, N: AsRef<str>, V: Into<Input> + Clone>(
        &self,
        messages: &[(M, &[(N, V)])],
        options: EncodeOptions,
    ) -> Result<Vec<u8>> {
        let Some(container) = &self.def.container else {
            return Err(DbError::Unsupported(format!(
                "the message `{}` is no container",
                self.def.name
            )));
        };
        let mut data = Vec::new();
        for (name, values) in messages {
            let name = name.as_ref();
            let mut candidates = container.messages.iter().zip(&self.layout.contained);
            let (def, layout) = candidates
                .find(|(def, _)| def.name == name)
                .ok_or_else(|| DbError::UnknownMessage(name.to_owned()))?;
            let bytes = MessageRef { def, layout }.encode_with(values, options)?;
            let (Some(header), Ok(length)) = (def.header_id, u8::try_from(bytes.len())) else {
                return Err(DbError::Unsupported(format!(
                    "`{name}` can't be in a container"
                )));
            };
            let [_, id @ ..] = header.to_be_bytes();
            match container.header_byte_order {
                ByteOrder::BigEndian => data.extend(id),
                ByteOrder::LittleEndian => data.extend(id.iter().rev()),
            }
            data.push(length);
            data.extend(bytes);
        }
        if data.len() > self.def.length.into() {
            return Err(DbError::Unsupported(format!(
                "these messages need {} bytes, and `{}` has {}",
                data.len(),
                self.def.name,
                self.def.length
            )));
        }
        Ok(data)
    }

    /// A frame with this data. If it is one of CAN FD, zeros are added up to the next length
    /// that there is, and the attribute `CANFD_BRS` says whether the data is sent faster,
    /// which it is without it.
    ///
    /// # Errors
    ///
    /// [`DbError::Unsupported`] if the data is longer than a frame.
    pub fn frame(&self, data: &[u8]) -> Result<Frame> {
        let is_fd = self.def.is_fd || !self.def.is_j1939 && data.len() > 8;
        let limit = if is_fd { FD_MAX_LEN } else { 8 };
        if data.len() > limit {
            return Err(DbError::Unsupported(format!(
                "the message `{}` doesn't fit into one frame",
                self.def.name
            )));
        }
        if !is_fd {
            return Ok(DataFrame::new(self.def.id, data)?.into());
        }
        let mut data = data.to_vec();
        data.resize(fd_padded_len(data.len()).unwrap_or(FD_MAX_LEN), 0);
        let frame = FdFrame::new(self.def.id, &data)?;
        Ok(frame.with_brs(self.layout.brs).into())
    }
}

/// The header identifiers and data of the messages in a container.
pub(crate) fn split_container(mut data: &[u8], order: ByteOrder) -> Vec<(u32, &[u8])> {
    let mut messages = Vec::new();
    while let [a, b, c, length, rest @ ..] = data {
        let header = match order {
            ByteOrder::BigEndian => [0, *a, *b, *c],
            ByteOrder::LittleEndian => [0, *c, *b, *a],
        };
        let header = u32::from_be_bytes(header);
        if header == 0 && *length == 0 {
            break; // the rest is not used
        }
        let (message, rest) = rest.split_at(rest.len().min(usize::from(*length)));
        messages.push((header, message));
        data = rest;
    }
    messages
}

/// The values in the data of a message, from [`Database::decode`](crate::Database::decode).
///
/// Its text is `EngineData: EngineSpeed=1500 rpm, Gear=First`.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Decoded<'a> {
    /// The message.
    pub message: &'a MessageDef,
    /// Those of its signals that are there.
    pub signals: Vec<DecodedSignal<'a>>,
    /// The messages in it, if it is a container.
    pub contained: Vec<Contained<'a>>,
}

/// A message in a container.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Contained<'a> {
    /// Says which it is.
    pub header_id: u32,
    /// Its data.
    pub data: Vec<u8>,
    /// The values, if the database has a message with this header.
    pub message: Option<Decoded<'a>>,
}

/// The value of a signal. Its text is the name of the value, or the number and the unit.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct DecodedSignal<'a> {
    /// The signal.
    pub signal: &'a Signal,
    /// The value as it is in the data.
    pub raw: Raw,
}

impl<'a> Decoded<'a> {
    /// The value of a signal, if it is there.
    pub fn get(&self, name: &str) -> Option<&DecodedSignal<'a>> {
        self.signals.iter().find(|s| s.signal.name == name)
    }
}

impl<'a> DecodedSignal<'a> {
    /// The value after scaling.
    pub fn value(&self) -> f64 {
        self.signal.physical(&self.raw)
    }

    /// The name of the value, if it has one.
    pub fn choice(&self) -> Option<&'a str> {
        self.signal.choice(&self.raw)
    }
}

impl fmt::Display for Decoded<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message.name)?;
        for (i, signal) in self.signals.iter().enumerate() {
            let separator = if i == 0 { ": " } else { ", " };
            write!(f, "{separator}{}={signal}", signal.signal.name)?;
        }
        if self.message.container.is_none() {
            return Ok(());
        }
        f.write_str(" [")?;
        for (i, contained) in self.contained.iter().enumerate() {
            if i > 0 {
                f.write_str("; ")?;
            }
            match &contained.message {
                Some(message) => write!(f, "{message}")?,
                None => write!(f, "unknown {:06X}", contained.header_id)?,
            }
        }
        f.write_str("]")
    }
}

impl fmt::Display for DecodedSignal<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(choice) = self.choice() {
            return f.write_str(choice);
        }
        if let (Raw::Wide(_), 1.0, 0.0) = (&self.raw, self.signal.scale, self.signal.offset) {
            write!(f, "{}", self.raw)?;
        } else {
            write!(f, "{}", Rounded(self.value()))?;
        }
        match &self.signal.unit {
            Some(unit) => write!(f, " {unit}"),
            None => Ok(()),
        }
    }
}

/// A number without the noise that scaling adds, such as in 62.300000000000004.
struct Rounded(f64);

impl fmt::Display for Rounded {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Whole numbers have none.
        if self.0.fract() == 0.0 {
            return write!(f, "{}", self.0);
        }
        let digits = format!("{:.11e}", self.0);
        write!(f, "{}", digits.parse().unwrap_or(self.0))
    }
}
