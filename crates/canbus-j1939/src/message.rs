//! [`J1939Message`]: a parameter group on its way.

use alloc::vec::Vec;

use crate::{NULL_ADDRESS, Pgn};

/// A message: of up to 1785 bytes, or up to 117 MB if it is to one node.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct J1939Message {
    /// What it is about.
    pub pgn: Pgn,
    /// 0–7; lower goes first. Of a received message with more than 8 bytes, it is that of
    /// the transport protocol.
    pub priority: u8,
    /// The sender's address. When sending, it is ignored: the node uses its own.
    pub source: u8,
    /// The receiver's address, or `None` for every node.
    pub destination: Option<u8>,
    /// The data.
    pub data: Vec<u8>,
}

impl J1939Message {
    /// A message to every node, with priority 6.
    pub fn new(pgn: Pgn, data: impl Into<Vec<u8>>) -> Self {
        Self {
            pgn,
            priority: 6,
            source: NULL_ADDRESS,
            destination: None,
            data: data.into(),
        }
    }

    /// Asks one node, or all with `None`, for a parameter group.
    pub fn request(pgn: Pgn, destination: Option<u8>) -> Self {
        Self {
            destination,
            ..Self::new(Pgn::REQUEST, pgn.to_bytes())
        }
    }

    /// To one node.
    #[must_use]
    pub fn with_destination(mut self, address: u8) -> Self {
        self.destination = Some(address);
        self
    }

    /// With another priority.
    #[must_use]
    pub fn with_priority(mut self, priority: u8) -> Self {
        self.priority = priority;
        self
    }

    /// What a [`Pgn::REQUEST`] asks for. `None` for other messages.
    pub fn requested(&self) -> Option<Pgn> {
        if self.pgn != Pgn::REQUEST {
            return None;
        }
        Pgn::from_bytes(*self.data.first_chunk()?)
    }
}
