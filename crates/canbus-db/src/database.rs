//! [`Database`]: the messages of a file, ready to use, and [`Contents`], to edit them.

use std::collections::hash_map::Entry;
use std::collections::{HashMap, HashSet};
use std::path::Path;
use std::sync::Arc;

use canbus_core::batch::flags;
use canbus_core::{ExtendedId, Frame, FrameBatch, Id, IdExt as _};
use canbus_j1939::{J1939Id, Pgn};

use crate::attributes::{AttributeDefinition, AttributeOwner, AttributeValue, Attributes};
use crate::error::{DbError, Problem, Result};
use crate::format::{Format, LoadOptions};
use crate::layout::{Compiled, Layout};
use crate::message::{
    Decoded, DecodedSignal, EncodeOptions, MessageDef, MessageRef, split_container,
};
use crate::signal::{ByteOrder, Choices, Input, Signal};

/// A control unit, or whatever else sends and receives.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct Node {
    /// The name.
    pub name: String,
    /// What the file says about it.
    pub comment: Option<String>,
    /// Other attributes, in DBC files.
    pub attributes: Attributes,
    /// The name of at most 32 characters that a DBC file has in place of a longer one.
    pub short_name: Option<String>,
}

impl Node {
    /// A node without attributes.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }
}

/// A bus. Files in the formats ARXML and KCD can have several.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct BusDef {
    /// The name.
    pub name: String,
    /// The bitrate.
    pub bitrate: Option<u32>,
    /// The bitrate of CAN FD data.
    pub data_bitrate: Option<u32>,
    /// What the file says about it.
    pub comment: Option<String>,
}

impl BusDef {
    /// A bus of which only the name is known.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }
}

/// What is in a file, as data that can be edited.
///
/// [`Database::new`] makes it usable, and [`Database::into_contents`] gives it back.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct Contents {
    /// The version of the database.
    pub version: Option<String>,
    /// What the file says about itself.
    pub comment: Option<String>,
    /// The buses.
    pub buses: Vec<BusDef>,
    /// The nodes.
    pub nodes: Vec<Node>,
    /// The messages.
    pub messages: Vec<MessageDef>,
    /// Attributes of the whole database, in DBC files.
    pub attributes: Attributes,
    /// Which attributes there are, in DBC files.
    pub definitions: Vec<AttributeDefinition>,
    /// Names for values that belong to no signal, in DBC files.
    pub value_tables: Vec<(String, Choices)>,
    /// Statements of a DBC file that this crate doesn't use, such as environment variables
    /// and signal groups. They are written as they were, so they have to be changed too if
    /// they are about a message, signal or node that gets another name or identifier.
    pub other_statements: Vec<String>,
}

impl Contents {
    /// Without messages.
    pub fn new() -> Self {
        Self::default()
    }

    /// The definition of an attribute.
    pub fn definition(&self, name: &str) -> Option<&AttributeDefinition> {
        self.definitions.iter().find(|d| d.name == name)
    }

    /// An attribute of a message, or its default.
    pub fn message_attribute<'a>(
        &'a self,
        message: &'a MessageDef,
        name: &str,
    ) -> Option<&'a AttributeValue> {
        self.attribute(&message.attributes, name, AttributeOwner::Message)
    }

    /// An attribute of a signal, or its default.
    pub fn signal_attribute<'a>(
        &'a self,
        signal: &'a Signal,
        name: &str,
    ) -> Option<&'a AttributeValue> {
        self.attribute(&signal.attributes, name, AttributeOwner::Signal)
    }

    fn attribute<'a>(
        &'a self,
        attributes: &'a Attributes,
        name: &str,
        owner: AttributeOwner,
    ) -> Option<&'a AttributeValue> {
        attributes.get(name).or_else(|| {
            let definition = self.definition(name).filter(|d| d.owner == owner);
            definition?.default.as_ref()
        })
    }

    /// Only keeps the messages of one bus, for files in which several have the same
    /// identifiers.
    pub fn retain_bus(&mut self, name: &str) {
        self.buses.retain(|bus| bus.name == name);
        self.messages.retain(|m| m.bus.as_deref() == Some(name));
    }
}

/// The messages and signals of a file, ready to decode and encode frames.
///
/// ```
/// use canbus_core::{DataFrame, id};
/// use canbus_db::{Database, Format};
///
/// let db = Database::parse(
///     r#"
/// BO_ 256 EngineData: 8 Engine
///  SG_ EngineSpeed : 0|16@1+ (0.25,0) [0|16000] "rpm" Dashboard
///  SG_ Gear : 16|4@1+ (1,0) [0|0] "" Dashboard
/// VAL_ 256 Gear 0 "Neutral" 1 "First" ;
/// "#,
///     Format::Dbc,
/// )?;
///
/// let frame = db.encode("EngineData", &[("EngineSpeed", 1500.0), ("Gear", 1.0)])?;
/// let values = db.decode(&frame)?;
/// assert_eq!(values.get("EngineSpeed").unwrap().value(), 1500.0);
/// assert_eq!(values.to_string(), "EngineData: EngineSpeed=1500 rpm, Gear=First");
/// # Ok::<(), canbus_db::DbError>(())
/// ```
///
/// It is cheap to clone.
#[derive(Debug, Clone)]
pub struct Database(Arc<Inner>);

#[derive(Debug)]
struct Inner {
    contents: Contents,
    /// As many as messages.
    layouts: Vec<Layout>,
    by_id: HashMap<(u32, bool), usize>,
    /// J1939 messages.
    by_pgn: HashMap<Pgn, usize>,
    by_name: HashMap<String, usize>,
    warnings: Vec<Problem>,
}

/// The parameter group of an identifier.
fn pgn(raw: u32) -> Option<Pgn> {
    let id = ExtendedId::new(raw)?;
    J1939Id::from_id(Id::Extended(id)).map(|id| id.pgn())
}

impl Database {
    /// Reads a file. Its extension says the format, and the first mistake ends it: see
    /// [`LoadOptions`] for files that have some.
    ///
    /// # Errors
    ///
    /// - [`DbError::Io`] if the file can't be read.
    /// - [`DbError::UnknownFormat`] if it has another extension.
    /// - [`DbError::Invalid`] if it has a mistake.
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        LoadOptions::new().open(path)
    }

    /// Reads the text of a file.
    ///
    /// # Errors
    ///
    /// [`DbError::Invalid`] if it has a mistake.
    pub fn parse(text: &str, format: Format) -> Result<Self> {
        LoadOptions::new().parse(text, format)
    }

    /// Makes messages usable.
    ///
    /// # Errors
    ///
    /// [`DbError::Invalid`] if signals overlap, don't fit into their message, or depend on
    /// others that aren't there.
    pub fn new(contents: Contents) -> Result<Self> {
        let (database, mistakes) = Self::compile(contents, Vec::new());
        match mistakes.into_iter().next() {
            Some(problem) => Err(DbError::Invalid(problem)),
            None => Ok(database),
        }
    }

    /// The same, but mistakes become [`Database::warnings`].
    pub fn new_lenient(contents: Contents) -> Self {
        Self::lenient(contents, Vec::new())
    }

    pub(crate) fn lenient(contents: Contents, mut warnings: Vec<Problem>) -> Self {
        let (database, mistakes) = Self::compile(contents, Vec::new());
        // Nobody else has it yet.
        let Ok(mut inner) = Arc::try_unwrap(database.0) else {
            unreachable!("a new database has one owner")
        };
        warnings.extend(mistakes);
        warnings.append(&mut inner.warnings);
        inner.warnings = warnings;
        Self(Arc::new(inner))
    }

    pub(crate) fn strict(contents: Contents, warnings: Vec<Problem>) -> Result<Self> {
        let (database, mistakes) = Self::compile(contents, warnings);
        match mistakes.into_iter().next() {
            Some(problem) => Err(DbError::Invalid(problem)),
            None => Ok(database),
        }
    }

    /// With its mistakes.
    fn compile(contents: Contents, mut warnings: Vec<Problem>) -> (Self, Vec<Problem>) {
        let mut mistakes = Vec::new();
        let (mut by_id, mut by_pgn) = (HashMap::new(), HashMap::new());
        let mut by_name = HashMap::new();
        let mut layouts = Vec::with_capacity(contents.messages.len());
        for (i, message) in contents.messages.iter().enumerate() {
            layouts.push(Layout::new(message, &contents, &mut mistakes));
            match by_id.entry(message.key()) {
                Entry::Vacant(entry) => _ = entry.insert(i),
                Entry::Occupied(entry) => {
                    let first: &MessageDef = &contents.messages[*entry.get()];
                    let text = format!(
                        "`{}` and `{}` have the same identifier {:X}: frames are decoded as the first",
                        first.name,
                        message.name,
                        message.id.as_raw()
                    );
                    warnings.push(Problem::new(None, text));
                }
            }
            let mut names = HashSet::new();
            for signal in &message.signals {
                if !names.insert(&signal.name) {
                    let text = format!(
                        "`{}` has several signals `{}`: only the first can be found",
                        message.name, signal.name
                    );
                    warnings.push(Problem::new(None, text));
                }
            }
            if let (true, true, Some(pgn)) = (
                message.is_j1939,
                message.id.is_extended(),
                pgn(message.id.as_raw()),
            ) {
                by_pgn.entry(pgn).or_insert(i);
            }
            by_name.entry(message.name.clone()).or_insert(i);
        }
        let database = Self(Arc::new(Inner {
            contents,
            layouts,
            by_id,
            by_pgn,
            by_name,
            warnings,
        }));
        (database, mistakes)
    }

    /// What is in it.
    pub fn contents(&self) -> &Contents {
        &self.0.contents
    }

    /// What is in it, to be changed.
    pub fn into_contents(self) -> Contents {
        match Arc::try_unwrap(self.0) {
            Ok(inner) => inner.contents,
            Err(shared) => shared.contents.clone(),
        }
    }

    /// What was wrong with the file, but didn't keep it from being read.
    pub fn warnings(&self) -> &[Problem] {
        &self.0.warnings
    }

    /// All messages.
    pub fn messages(&self) -> impl Iterator<Item = MessageRef<'_>> {
        (0..self.0.layouts.len()).map(|i| self.at(i))
    }

    fn at(&self, i: usize) -> MessageRef<'_> {
        MessageRef {
            def: &self.0.contents.messages[i],
            layout: &self.0.layouts[i],
        }
    }

    /// The message with this name: the first, if several buses have one.
    pub fn message(&self, name: &str) -> Option<MessageRef<'_>> {
        self.0.by_name.get(name).map(|&i| self.at(i))
    }

    /// The message that frames with this identifier are: the one that has it, or else the
    /// J1939 message with the same parameter group. If several buses use an identifier, it
    /// is the first; [`Contents::retain_bus`] picks one.
    pub fn message_for(&self, id: impl Into<Id>) -> Option<MessageRef<'_>> {
        let id = id.into();
        let raw = id.as_raw();
        let by_id = self.0.by_id.get(&(raw, id.is_extended()));
        let found = by_id.or_else(|| {
            if self.0.by_pgn.is_empty() || !id.is_extended() {
                return None;
            }
            self.0.by_pgn.get(&pgn(raw)?)
        });
        found.map(|&i| self.at(i))
    }

    /// The values in a frame. Signals are left out if the data is too short for them, or if
    /// a multiplexer says that others are there.
    ///
    /// # Errors
    ///
    /// [`DbError::NoMessage`] if no message has its identifier, or it is not a data frame.
    pub fn decode(&self, frame: &Frame) -> Result<Decoded<'_>> {
        let (Frame::Data(_) | Frame::Fd(_), Some(id)) = (frame, frame.id()) else {
            return Err(DbError::NoMessage);
        };
        let message = self.message_for(id).ok_or(DbError::NoMessage)?;
        Ok(message.decode(frame.data()))
    }

    /// A frame with these values. Other signals have their initial value, or else 0.
    ///
    /// # Errors
    ///
    /// - [`DbError::UnknownMessage`], [`DbError::UnknownSignal`] or
    ///   [`DbError::UnknownChoice`] for a name that isn't in the file.
    /// - [`DbError::OutOfRange`] if a value doesn't fit into its signal, or is outside of
    ///   the limits in the file.
    /// - [`DbError::Inactive`] if a multiplexer has a value with which a signal isn't there.
    /// - [`DbError::Unsupported`] if the message is a container or longer than a frame.
    pub fn encode<N: AsRef<str>, V: Into<Input> + Clone>(
        &self,
        message: &str,
        values: &[(N, V)],
    ) -> Result<Frame> {
        self.encode_with(message, values, EncodeOptions::default())
    }

    /// The same with options.
    ///
    /// # Errors
    ///
    /// Those of [`Database::encode`].
    pub fn encode_with<N: AsRef<str>, V: Into<Input> + Clone>(
        &self,
        message: &str,
        values: &[(N, V)],
        options: EncodeOptions,
    ) -> Result<Frame> {
        let message = self
            .message(message)
            .ok_or_else(|| DbError::UnknownMessage(message.to_owned()))?;
        message.frame(&message.encode_with(values, options)?)
    }

    /// A signal by its path: `Message.Signal`, or `Container.Message.Signal`.
    ///
    /// # Errors
    ///
    /// [`DbError::UnknownMessage`] or [`DbError::UnknownSignal`].
    pub fn signal(&self, path: &str) -> Result<SignalRef<'_>> {
        // Names in ARXML and SYM files can have dots.
        let splits = |path: &'_ str| -> Vec<(String, String)> {
            let dots = path.match_indices('.').map(|(at, _)| at);
            dots.map(|at| (path[..at].to_owned(), path[at + 1..].to_owned()))
                .collect()
        };
        let mut message_known = false;
        for (name, rest) in splits(path) {
            let Some(message) = self.message(&name) else {
                continue;
            };
            message_known = true;
            if let Some(signal) = find_signal(message, &rest) {
                return Ok(SignalRef::new(self, message, None, signal));
            }
            let Some(container) = &message.def.container else {
                continue;
            };
            for (name, rest) in splits(&rest) {
                let inner = container.messages.iter().zip(&message.layout.contained);
                for (def, layout) in inner.filter(|(def, _)| def.name == name) {
                    let found = find_signal(MessageRef { def, layout }, &rest);
                    if let (Some(signal), Some(header)) = (found, def.header_id) {
                        let inside = Some((header, container.header_byte_order));
                        return Ok(SignalRef::new(self, message, inside, signal));
                    }
                }
            }
        }
        Err(if message_known || !path.contains('.') {
            DbError::UnknownSignal(path.to_owned())
        } else {
            let name = path.split_once('.').map_or(path, |(name, _)| name);
            DbError::UnknownMessage(name.to_owned())
        })
    }

    /// The text of a DBC file with everything in it that such a file can have.
    pub fn to_dbc(&self) -> crate::DbcText {
        crate::dbc::write(self.contents())
    }
}

fn find_signal<'a>(message: MessageRef<'a>, name: &str) -> Option<(&'a Signal, &'a Compiled)> {
    let mut signals = message.def.signals.iter().zip(&message.layout.signals);
    signals.find(|(signal, _)| signal.name == name)
}

/// A signal of a [`Database`], to take only its values out of many frames.
#[derive(Debug, Clone)]
pub struct SignalRef<'a> {
    message: &'a MessageDef,
    /// The header and its byte order, if it is in a container.
    inside: Option<(u32, ByteOrder)>,
    signal: &'a Signal,
    compiled: &'a Compiled,
    id: u32,
    extended: bool,
    /// For J1939, frames with other identifiers can also be this message,
    pgn: Option<Pgn>,
    /// but not with these.
    others: Vec<u32>,
}

/// The values of a signal over time, from [`SignalRef::samples`].
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct Samples {
    /// When each frame was seen, in seconds since 1970.
    pub timestamps: Vec<f64>,
    /// The values after scaling.
    pub values: Vec<f64>,
}

impl<'a> SignalRef<'a> {
    fn new(
        db: &'a Database,
        message: MessageRef<'a>,
        inside: Option<(u32, ByteOrder)>,
        (signal, compiled): (&'a Signal, &'a Compiled),
    ) -> Self {
        let (id, extended) = message.def.key();
        let own_pgn = pgn(id).filter(|_| message.def.is_j1939 && extended);
        // Only the first message with a parameter group gets frames by it.
        let is_first = |pgn: &Pgn| {
            let first = db.0.by_pgn.get(pgn).map(|&i| &db.0.contents.messages[i]);
            first.is_some_and(|first| std::ptr::eq(first, message.def))
        };
        let own_pgn = own_pgn.filter(is_first);
        let others = db.0.by_id.keys().filter(|&&(raw, is_extended)| {
            is_extended && raw != id && own_pgn.is_some() && pgn(raw) == own_pgn
        });
        Self {
            message: message.def,
            inside,
            signal,
            compiled,
            id,
            extended,
            pgn: own_pgn,
            others: others.map(|&(raw, _)| raw).collect(),
        }
    }

    /// The signal itself.
    pub fn definition(&self) -> &'a Signal {
        self.signal
    }

    /// The message of the frames that have it.
    pub fn message(&self) -> &'a MessageDef {
        self.message
    }

    #[inline]
    fn is_in(&self, id: u32, frame_flags: u8) -> bool {
        const OTHER: u8 = flags::REMOTE | flags::ERROR | flags::XL;
        if frame_flags & OTHER != 0 || (frame_flags & flags::EXTENDED != 0) != self.extended {
            return false;
        }
        id == self.id || self.pgn.is_some() && pgn(id) == self.pgn && !self.others.contains(&id)
    }

    /// The value in a frame, if it has the signal.
    pub fn decode(&self, frame: &Frame) -> Option<DecodedSignal<'a>> {
        let id = frame.id()?;
        let (Frame::Data(_) | Frame::Fd(_)) = frame else {
            return None;
        };
        let extended = if id.is_extended() { flags::EXTENDED } else { 0 };
        if !self.is_in(id.as_raw(), extended) {
            return None;
        }
        let data = self.own_data(frame.data())?;
        let codec = self.compiled.codec.as_ref()?;
        let raw = self.compiled.is_active(data).then(|| codec.raw(data))??;
        Some(DecodedSignal {
            signal: self.signal,
            raw,
        })
    }

    /// The part of the data that has it.
    #[inline]
    fn own_data<'d>(&self, data: &'d [u8]) -> Option<&'d [u8]> {
        let Some((header, order)) = self.inside else {
            return Some(data);
        };
        let messages = split_container(data, order);
        let found = messages.into_iter().find(|(h, _)| *h == header);
        found.map(|(_, data)| data)
    }

    /// Calls a function with each row that has the signal, and its value after scaling.
    fn for_each(&self, batch: &FrameBatch, mut f: impl FnMut(usize, f64)) {
        let Some(codec) = &self.compiled.codec else {
            return;
        };
        let rows = batch.ids().iter().zip(batch.flags());
        for (row, (&id, &frame_flags)) in rows.enumerate() {
            if !self.is_in(id, frame_flags) {
                continue;
            }
            let Some(data) = self.own_data(batch.row(row)) else {
                continue;
            };
            if !self.compiled.is_active(data) {
                continue;
            }
            if let Some(raw) = codec.number(data) {
                f(row, self.signal.scaled(raw));
            }
        }
    }

    /// The values after scaling, one for each row. Rows that don't have the signal are NaN.
    ///
    /// They are calculated as `f64`, which has 53 bits: use [`SignalRef::decode`] for longer
    /// signals of which every bit counts.
    pub fn decode_batch(&self, batch: &FrameBatch) -> Vec<f64> {
        let mut values = vec![f64::NAN; batch.len()];
        self.for_each(batch, |row, value| values[row] = value);
        values
    }

    /// The values after scaling, with their times, of the rows that have the signal.
    pub fn samples(&self, batch: &FrameBatch) -> Samples {
        let mut samples = Samples::default();
        self.extend_samples(batch, &mut samples);
        samples
    }

    /// Adds the values of another batch, to read a file piece by piece.
    pub fn extend_samples(&self, batch: &FrameBatch, samples: &mut Samples) {
        let times = batch.timestamps();
        self.for_each(batch, |row, value| {
            samples.timestamps.push(times[row]);
            samples.values.push(value);
        });
    }
}
