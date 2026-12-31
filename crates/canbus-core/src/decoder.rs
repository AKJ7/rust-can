//! Decoding protocols in traffic between others: [`Decoder`] says what a frame means, and
//! puts messages together that are longer than a frame.
//!
//! Each protocol crate has its decoders, behind the feature `decode`. [`Decoders`] asks
//! several of them.
//!
//! A listener can't trust anything: frames are missing, transfers start in the middle, and
//! lengths are wrong. So decoders keep to [`Limits`], and never fail. They return `None` for
//! what isn't theirs, and otherwise say how sure they are.
//!
//! # Writing a decoder
//!
//! ```
//! use core::fmt;
//! use canbus_core::decoder::{Confidence, Decoder, Decoders, Description, Info};
//! use canbus_core::{DataFrame, IdExt as _, Message, Timestamp, id};
//!
//! /// Doors send whether they are open.
//! struct DoorDecoder;
//!
//! #[derive(Debug)]
//! struct Door {
//!     open: bool,
//! }
//!
//! impl fmt::Display for Door {
//!     fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
//!         f.write_str(if self.open { "open" } else { "closed" })
//!     }
//! }
//!
//! impl Description for Door {}
//!
//! impl Decoder for DoorDecoder {
//!     fn name(&self) -> &'static str {
//!         "door"
//!     }
//!
//!     fn feed(&mut self, msg: &Message) -> Option<Info> {
//!         if msg.frame.id()?.as_raw() != 0x321 {
//!             return None;
//!         }
//!         let open = *msg.frame.data().first()? != 0;
//!         Some(Info::new("door", Confidence::Medium, Door { open }))
//!     }
//!
//!     fn reset(&mut self) {}
//! }
//!
//! let mut decoders = Decoders::new().with(DoorDecoder);
//! let frame = DataFrame::new(id::standard(0x321)?, &[1])?;
//! let info = decoders.feed(&Message::new(frame.into(), Timestamp::ZERO)).unwrap();
//! assert_eq!(info.to_string(), "door open");
//! # Ok::<(), canbus_core::FrameError>(())
//! ```

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::id::Id;
use crate::message::Message;

/// Says what frames mean, without taking part.
///
/// Give it every message of a bus in the order they came, in both directions. Several
/// channels can be mixed if the messages have a [`Channel`](crate::Channel).
pub trait Decoder: Send {
    /// The protocol, such as `ISO-TP`.
    fn name(&self) -> &'static str;

    /// Takes a message, and returns what it means. `None` if it isn't of this protocol.
    fn feed(&mut self, msg: &Message) -> Option<Info>;

    /// Forgets all transfers, for example before another recording.
    fn reset(&mut self);
}

impl<D: Decoder + ?Sized> Decoder for Box<D> {
    fn name(&self) -> &'static str {
        (**self).name()
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        (**self).feed(msg)
    }

    fn reset(&mut self) {
        (**self).reset();
    }
}

/// Says what whole messages mean, which another protocol carries: UDS in ISO-TP.
pub trait PayloadDecoder: Send {
    /// The protocol, such as `UDS`.
    fn name(&self) -> &'static str;

    /// Takes a message, and returns what it means. `None` if it isn't of this protocol.
    fn decode(&mut self, payload: &[u8]) -> Option<Info>;
}

impl<D: PayloadDecoder + ?Sized> PayloadDecoder for Box<D> {
    fn name(&self) -> &'static str {
        (**self).name()
    }

    fn decode(&mut self, payload: &[u8]) -> Option<Info> {
        (**self).decode(payload)
    }
}

/// How sure a decoder is that a message is of its protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Confidence {
    /// It could be, but many others look the same.
    Low,
    /// It has a form that others rarely have.
    Medium,
    /// It continues what was seen before, or has an identifier that only this protocol uses.
    High,
}

/// What a message says. The text is only made when it is displayed.
pub trait Description: fmt::Display + fmt::Debug + Send + Sync {
    /// The parts, for programs. The names stay the same between versions.
    fn fields(&self) -> Vec<Field> {
        Vec::new()
    }
}

/// A part of a [`Description`].
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Field {
    /// What it is, such as `length`.
    pub name: &'static str,
    /// Its value.
    pub value: FieldValue,
}

impl Field {
    /// A part with its name.
    pub fn new(name: &'static str, value: impl Into<FieldValue>) -> Self {
        Self {
            name,
            value: value.into(),
        }
    }
}

/// The value of a [`Field`].
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum FieldValue {
    /// A number.
    Number(u64),
    /// A number that isn't whole.
    Decimal(f64),
    /// Text, such as a name.
    Text(String),
    /// Bytes.
    Bytes(Vec<u8>),
}

macro_rules! from_numbers {
    ($($number:ty)*) => {$(
        impl From<$number> for FieldValue {
            fn from(value: $number) -> Self {
                Self::Number(value.into())
            }
        }
    )*};
}

from_numbers!(u8 u16 u32 u64 bool);

impl From<usize> for FieldValue {
    fn from(value: usize) -> Self {
        Self::Number(value as u64)
    }
}

impl From<f64> for FieldValue {
    fn from(value: f64) -> Self {
        Self::Decimal(value)
    }
}

impl From<String> for FieldValue {
    fn from(value: String) -> Self {
        Self::Text(value)
    }
}

impl From<&str> for FieldValue {
    fn from(value: &str) -> Self {
        Self::Text(value.into())
    }
}

impl From<&[u8]> for FieldValue {
    fn from(value: &[u8]) -> Self {
        Self::Bytes(value.into())
    }
}

impl fmt::Display for FieldValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Number(value) => write!(f, "{value}"),
            Self::Decimal(value) => write!(f, "{value}"),
            Self::Text(value) => f.write_str(value),
            Self::Bytes(value) => write!(f, "{}", Preview::whole(value)),
        }
    }
}

/// What a [`Decoder`] found out about a message.
///
/// Displayed with the protocol, and what it carries behind a bar:
/// `ISO-TP SF (3 B): 22 F1 90 | UDS ReadDataByIdentifier F190`.
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct Info {
    /// The protocol, such as `ISO-TP`.
    pub protocol: &'static str,
    /// How sure the decoder is.
    pub confidence: Confidence,
    /// A whole message, if this frame completes one.
    pub payload: Option<Vec<u8>>,
    /// What the payload means, in the protocol above.
    pub inner: Option<Box<Info>>,
    description: Arc<dyn Description>,
}

impl Info {
    /// What a message means, without a payload.
    pub fn new(
        protocol: &'static str,
        confidence: Confidence,
        description: impl Description + 'static,
    ) -> Self {
        Self {
            protocol,
            confidence,
            payload: None,
            inner: None,
            description: Arc::new(description),
        }
    }

    /// The same with a whole message, which `above` decodes. If it knows the message, this
    /// is as sure as the surer one.
    #[must_use]
    pub fn with_payload(mut self, payload: Vec<u8>, above: &mut PayloadDecoders) -> Self {
        self.inner = above.decode(&payload).map(Box::new);
        if let Some(inner) = &self.inner {
            self.confidence = self.confidence.max(inner.confidence);
        }
        self.payload = Some(payload);
        self
    }

    /// What it says, without the protocol and what it carries.
    pub fn description(&self) -> &dyn Description {
        &*self.description
    }

    /// The parts of the description.
    pub fn fields(&self) -> Vec<Field> {
        self.description.fields()
    }

    /// The value of a part, by its name.
    pub fn field(&self, name: &str) -> Option<FieldValue> {
        let mut fields = self.fields().into_iter();
        fields.find(|f| f.name == name).map(|f| f.value)
    }

    /// This, and what it carries, from the lowest protocol to the highest.
    pub fn layers(&self) -> impl Iterator<Item = &Self> {
        core::iter::successors(Some(self), |info| info.inner.as_deref())
    }
}

impl fmt::Display for Info {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (index, info) in self.layers().enumerate() {
            let bar = if index == 0 { "" } else { " | " };
            write!(f, "{bar}{} {}", info.protocol, info.description)?;
        }
        Ok(())
    }
}

/// Several decoders at once.
///
/// Every decoder gets every message, as it may be a part of a transfer. The surest one says
/// what it means, or the first of those that are equally sure.
#[derive(Default)]
pub struct Decoders {
    decoders: Vec<Member>,
}

struct Member {
    /// All, if there are none.
    ids: Option<Vec<Id>>,
    decoder: Box<dyn Decoder>,
}

impl Decoders {
    /// None yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a decoder.
    #[must_use]
    pub fn with(mut self, decoder: impl Decoder + 'static) -> Self {
        self.decoders.push(Member {
            ids: None,
            decoder: Box::new(decoder),
        });
        self
    }

    /// Adds a decoder that only gets the frames with these identifiers. That helps with
    /// protocols that others look like, such as ISO-TP.
    #[must_use]
    pub fn with_ids(
        mut self,
        ids: impl IntoIterator<Item = Id>,
        decoder: impl Decoder + 'static,
    ) -> Self {
        self.decoders.push(Member {
            ids: Some(ids.into_iter().collect()),
            decoder: Box::new(decoder),
        });
        self
    }
}

impl fmt::Debug for Decoders {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let names = self.decoders.iter().map(|m| m.decoder.name());
        f.debug_list().entries(names).finish()
    }
}

impl Decoder for Decoders {
    fn name(&self) -> &'static str {
        "several"
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        let id = msg.frame.id();
        let mut best = None;
        for Member { ids, decoder } in &mut self.decoders {
            if let Some(ids) = ids {
                if !id.is_some_and(|id| ids.contains(&id)) {
                    continue;
                }
            }
            surest(&mut best, decoder.feed(msg));
        }
        best
    }

    fn reset(&mut self) {
        for member in &mut self.decoders {
            member.decoder.reset();
        }
    }
}

/// The protocols that another one can carry. The surest one says what a message means, or the
/// first of those that are equally sure.
#[derive(Default)]
pub struct PayloadDecoders {
    decoders: Vec<Box<dyn PayloadDecoder>>,
}

impl PayloadDecoders {
    /// None yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds one.
    pub fn push(&mut self, decoder: impl PayloadDecoder + 'static) {
        self.decoders.push(Box::new(decoder));
    }

    /// What a message means.
    pub fn decode(&mut self, payload: &[u8]) -> Option<Info> {
        let mut best = None;
        for decoder in &mut self.decoders {
            surest(&mut best, decoder.decode(payload));
        }
        best
    }
}

impl fmt::Debug for PayloadDecoders {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let names = self.decoders.iter().map(PayloadDecoder::name);
        f.debug_list().entries(names).finish()
    }
}

fn surest(best: &mut Option<Info>, info: Option<Info>) {
    if let Some(info) = info {
        if best.as_ref().is_none_or(|b| info.confidence > b.confidence) {
            *best = Some(info);
        }
    }
}

/// The start of some bytes, for descriptions. Displayed as `22 F1 90`, with ` …` at the end
/// if there are more.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Preview {
    bytes: [u8; Self::MAX],
    shown: usize,
    more: bool,
}

impl Preview {
    /// How many bytes are shown.
    pub const MAX: usize = 32;

    /// The first bytes.
    pub fn new(data: &[u8]) -> Self {
        let shown = data.len().min(Self::MAX);
        let mut bytes = [0; Self::MAX];
        bytes[..shown].copy_from_slice(&data[..shown]);
        Self {
            bytes,
            shown,
            more: data.len() > shown,
        }
    }

    /// All bytes, displayed in the same way.
    pub fn whole(data: &[u8]) -> impl fmt::Display + '_ {
        Hex(data)
    }

    /// The bytes that are shown.
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.shown]
    }

    /// Whether there are more.
    pub const fn is_cut(&self) -> bool {
        self.more
    }

    /// Whether there are none.
    pub const fn is_empty(&self) -> bool {
        self.shown == 0
    }
}

impl fmt::Display for Preview {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", Hex(self.as_bytes()))?;
        f.write_str(if self.more { " …" } else { "" })
    }
}

struct Hex<'a>(&'a [u8]);

impl fmt::Display for Hex<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (index, byte) in self.0.iter().enumerate() {
            write!(f, "{}{byte:02X}", if index == 0 { "" } else { " " })?;
        }
        Ok(())
    }
}

/// How much a decoder remembers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Limits {
    /// Unfinished transfers at the same time. Default: 256.
    pub transfers: usize,
    /// Bytes of one transfer. Longer ones are given up. Default: 1 MiB.
    pub transfer_bytes: usize,
    /// Bytes of all transfers together. Default: 16 MiB.
    pub total_bytes: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            transfers: 256,
            transfer_bytes: 1 << 20,
            total_bytes: 16 << 20,
        }
    }
}

impl Limits {
    /// Sets how many unfinished transfers there can be.
    #[must_use]
    pub const fn with_transfers(mut self, transfers: usize) -> Self {
        self.transfers = transfers;
        self
    }

    /// Sets how long one transfer can be.
    #[must_use]
    pub const fn with_transfer_bytes(mut self, bytes: usize) -> Self {
        self.transfer_bytes = bytes;
        self
    }

    /// Sets how much all transfers can have together.
    #[must_use]
    pub const fn with_total_bytes(mut self, bytes: usize) -> Self {
        self.total_bytes = bytes;
        self
    }
}

/// The unfinished transfers of a decoder, within [`Limits`]. If there are too many, the one
/// that was used longest ago is forgotten.
///
/// Only what arrives takes memory, never what a frame announces.
#[derive(Debug)]
#[allow(clippy::struct_field_names)] // the obvious one
pub struct Transfers<K, S> {
    limits: Limits,
    transfers: BTreeMap<K, Transfer<S>>,
    bytes: usize,
    /// Counts uses.
    clock: u64,
}

#[derive(Debug)]
struct Transfer<S> {
    state: S,
    data: Vec<u8>,
    used: u64,
}

impl<K: Ord + Clone, S> Transfers<K, S> {
    /// None yet.
    pub const fn new(limits: Limits) -> Self {
        Self {
            limits,
            transfers: BTreeMap::new(),
            bytes: 0,
            clock: 0,
        }
    }

    /// The limits.
    pub const fn limits(&self) -> Limits {
        self.limits
    }

    /// How many there are.
    pub fn len(&self) -> usize {
        self.transfers.len()
    }

    /// Whether there are none.
    pub fn is_empty(&self) -> bool {
        self.transfers.is_empty()
    }

    /// How many bytes all of them have.
    pub const fn bytes(&self) -> usize {
        self.bytes
    }

    /// Starts a transfer without data, in place of one with the same key.
    pub fn start(&mut self, key: K, state: S) {
        self.remove(&key);
        if self.limits.transfers == 0 {
            return;
        }
        while self.transfers.len() >= self.limits.transfers {
            self.forget_oldest(None);
        }
        self.clock += 1;
        let transfer = Transfer {
            state,
            data: Vec::new(),
            used: self.clock,
        };
        self.transfers.insert(key, transfer);
    }

    /// What the decoder remembers about a transfer, and its data so far.
    pub fn get(&mut self, key: &K) -> Option<(&mut S, &[u8])> {
        let transfer = self.transfers.get_mut(key)?;
        Some((&mut transfer.state, &transfer.data))
    }

    /// Adds data. Returns `false` if there is no such transfer, or it is too long now and
    /// was given up.
    pub fn append(&mut self, key: &K, data: &[u8]) -> bool {
        let Some(transfer) = self.transfers.get_mut(key) else {
            return false;
        };
        let len = transfer.data.len() + data.len();
        if len > self.limits.transfer_bytes.min(self.limits.total_bytes) {
            self.remove(key);
            return false;
        }
        self.clock += 1;
        transfer.used = self.clock;
        transfer.data.extend_from_slice(data);
        self.bytes += data.len();
        while self.bytes > self.limits.total_bytes {
            self.forget_oldest(Some(key));
        }
        true
    }

    /// Takes away data from the end, so that this much is left.
    pub fn truncate(&mut self, key: &K, len: usize) {
        if let Some(transfer) = self.transfers.get_mut(key) {
            self.bytes -= transfer.data.len().saturating_sub(len);
            transfer.data.truncate(len);
        }
    }

    /// Ends a transfer, and returns what is known about it.
    pub fn remove(&mut self, key: &K) -> Option<(S, Vec<u8>)> {
        let transfer = self.transfers.remove(key)?;
        self.bytes -= transfer.data.len();
        Some((transfer.state, transfer.data))
    }

    /// Forgets all.
    pub fn clear(&mut self) {
        self.transfers.clear();
        self.bytes = 0;
    }

    fn forget_oldest(&mut self, except: Option<&K>) {
        let others = self.transfers.iter().filter(|(k, _)| Some(*k) != except);
        let oldest = others.min_by_key(|(_, t)| t.used).map(|(k, _)| k.clone());
        if let Some(key) = oldest {
            self.remove(&key);
        }
    }
}

#[cfg(test)]
mod tests {
    use alloc::string::ToString as _;
    use alloc::vec;

    use super::*;
    use crate::{DataFrame, Timestamp, id};

    #[derive(Debug)]
    struct Text(&'static str);

    impl fmt::Display for Text {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str(self.0)
        }
    }

    impl Description for Text {
        fn fields(&self) -> Vec<Field> {
            vec![Field::new("text", self.0)]
        }
    }

    struct Always(&'static str, Confidence);

    impl Decoder for Always {
        fn name(&self) -> &'static str {
            self.0
        }

        fn feed(&mut self, _: &Message) -> Option<Info> {
            Some(Info::new(self.0, self.1, Text("frame")))
        }

        fn reset(&mut self) {}
    }

    impl PayloadDecoder for Always {
        fn name(&self) -> &'static str {
            self.0
        }

        fn decode(&mut self, _: &[u8]) -> Option<Info> {
            Some(Info::new(self.0, self.1, Text("message")))
        }
    }

    fn msg(id: u16) -> Message {
        let frame = DataFrame::new(id::standard(id).unwrap(), &[1]).unwrap();
        Message::new(frame.into(), Timestamp::ZERO)
    }

    #[test]
    fn the_surest_one_wins() {
        let ids = [id::standard(0x100).unwrap()];
        let mut decoders = Decoders::new()
            .with(Always("a", Confidence::Low))
            .with(Always("b", Confidence::Low))
            .with_ids(ids, Always("c", Confidence::High));
        assert_eq!(decoders.feed(&msg(0x100)).unwrap().protocol, "c");
        assert_eq!(decoders.feed(&msg(0x101)).unwrap().protocol, "a");
        assert!(Decoders::new().feed(&msg(1)).is_none());
    }

    #[test]
    fn layers() {
        let mut above = PayloadDecoders::new();
        above.push(Always("upper", Confidence::Medium));
        let info = Info::new("lower", Confidence::Low, Text("frame"));
        let info = info.with_payload(vec![1, 2], &mut above);
        assert_eq!(info.to_string(), "lower frame | upper message");
        assert_eq!(info.confidence, Confidence::Medium);
        assert_eq!(info.payload.as_deref(), Some(&[1, 2][..]));
        assert_eq!(info.field("text"), Some("frame".into()));
        assert_eq!(info.field("other"), None);
        assert_eq!(info.layers().count(), 2);
    }

    #[test]
    fn previews() {
        assert_eq!(Preview::new(&[0x22, 0xF1]).to_string(), "22 F1");
        assert!(Preview::new(&[]).is_empty());
        let long = Preview::new(&[0; 33]).to_string();
        assert!(long.ends_with("00 …") && long.len() == 32 * 3 + "…".len());
    }

    #[test]
    fn limits_of_transfers() {
        let limits = Limits::default()
            .with_transfers(2)
            .with_transfer_bytes(10)
            .with_total_bytes(12);
        let mut transfers = Transfers::new(limits);
        transfers.start(1, ());
        transfers.start(2, ());
        assert!(transfers.append(&1, &[0; 5]));
        // 2 is the one that was used longest ago.
        transfers.start(3, ());
        assert!(!transfers.append(&2, &[0]));
        assert!(transfers.append(&3, &[0; 7]));
        assert_eq!((transfers.len(), transfers.bytes()), (2, 12));
        // Too much together, then too much alone.
        assert!(transfers.append(&3, &[0; 1]));
        assert_eq!((transfers.len(), transfers.bytes()), (1, 8));
        assert!(!transfers.append(&3, &[0; 3]));
        assert_eq!((transfers.len(), transfers.bytes()), (0, 0));

        transfers.start(4, ());
        transfers.append(&4, &[1, 2, 3]);
        transfers.truncate(&4, 2);
        assert_eq!(transfers.get(&4).unwrap().1, [1, 2]);
        assert_eq!(transfers.remove(&4).unwrap().1, [1, 2]);
        assert_eq!(transfers.bytes(), 0);
    }
}
