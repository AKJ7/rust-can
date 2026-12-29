//! [`Address`]: which frames belong to a connection.

use canbus_core::{ExtendedId, Filter, Frame, Id, IdExt as _};

/// The two directions of a connection: the identifiers, and with some kinds of addressing
/// the first data byte, of the frames sent and received.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Address {
    tx: Id,
    rx: Id,
    /// The address byte before the protocol's own bytes.
    prefixes: Option<(u8, u8)>,
}

impl Address {
    /// Normal addressing: the identifiers alone tell connections apart. The usual kind.
    pub fn normal(tx: impl Into<Id>, rx: impl Into<Id>) -> Self {
        Self {
            tx: tx.into(),
            rx: rx.into(),
            prefixes: None,
        }
    }

    /// Normal fixed addressing, for physical requests: 29-bit identifiers `18DAttss`, with
    /// the addresses of the target and the source.
    pub fn normal_fixed(source: u8, target: u8) -> Self {
        Self::normal(
            fixed_id(0x18DA, target, source),
            fixed_id(0x18DA, source, target),
        )
    }

    /// Extended addressing: the first data byte is the address of the receiver, `target`
    /// in sent frames and `source` in received ones.
    pub fn extended(tx: impl Into<Id>, rx: impl Into<Id>, source: u8, target: u8) -> Self {
        Self {
            prefixes: Some((target, source)),
            ..Self::normal(tx, rx)
        }
    }

    /// Mixed addressing: the first data byte is an address extension, the same in both
    /// directions.
    pub fn mixed(tx: impl Into<Id>, rx: impl Into<Id>, extension: u8) -> Self {
        Self {
            prefixes: Some((extension, extension)),
            ..Self::normal(tx, rx)
        }
    }

    /// Mixed addressing with 29-bit identifiers `18CEttss`, for physical requests.
    pub fn mixed_fixed(source: u8, target: u8, extension: u8) -> Self {
        Self::mixed(
            fixed_id(0x18CE, target, source),
            fixed_id(0x18CE, source, target),
            extension,
        )
    }

    /// The identifier of sent frames.
    pub const fn tx(&self) -> Id {
        self.tx
    }

    /// The identifier of received frames.
    pub const fn rx(&self) -> Id {
        self.rx
    }

    /// The filter that passes the received frames. With extended and mixed addressing, it
    /// also passes those of other connections with the same identifier.
    pub fn filter(&self) -> Filter {
        if self.rx.is_extended() {
            Filter::extended(self.rx.as_raw(), ExtendedId::MAX.as_raw())
        } else {
            Filter::standard(self.rx.as_raw(), 0x7FF)
        }
    }

    pub(crate) fn tx_prefix(&self) -> Option<u8> {
        self.prefixes.map(|(tx, _)| tx)
    }

    /// How many bytes of each frame the address takes.
    pub(crate) fn prefix_len(&self) -> usize {
        usize::from(self.prefixes.is_some())
    }

    /// The data of a received frame after the address, if it belongs to this connection.
    pub(crate) fn strip<'a>(&self, frame: &'a Frame) -> Option<&'a [u8]> {
        if frame.id() != Some(self.rx) {
            return None;
        }
        match self.prefixes {
            None => Some(frame.data()),
            Some((_, rx)) => frame.data().strip_prefix(&[rx]),
        }
    }
}

fn fixed_id(base: u32, target: u8, source: u8) -> Id {
    let raw = base << 16 | u32::from(target) << 8 | u32::from(source);
    // Both bases are below 0x2000, so it always fits.
    Id::Extended(ExtendedId::new(raw).unwrap_or(ExtendedId::MAX))
}
