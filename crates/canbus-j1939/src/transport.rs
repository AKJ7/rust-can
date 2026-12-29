//! The frames of the transport protocol (J1939-21), as bytes.

use core::time::Duration;

use crate::{AbortReason, Pgn};

/// The longest message.
pub(crate) const MAX_LEN: usize = 1785;
/// The data bytes in one frame.
pub(crate) const PACKET_LEN: usize = 7;

/// T1: between two frames of a block.
pub(crate) const NEXT_PACKET: Duration = Duration::from_millis(750);
/// T2 and T3: after asking for a block, and after sending one.
pub(crate) const ANSWER: Duration = Duration::from_millis(1250);
/// T4: after being told to wait.
pub(crate) const HOLD: Duration = Duration::from_millis(1050);
/// How many times in a row the same frame may be asked for again.
pub(crate) const MAX_RETRIES: u8 = 2;

/// What a connection management frame says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Control {
    /// Announces a message to one node.
    RequestToSend {
        len: u16,
        packets: u8,
        /// The most packets to ask for at once.
        limit: u8,
    },
    /// Asks for packets. None means to wait.
    ClearToSend {
        packets: u8,
        next: u8,
    },
    /// The whole message arrived.
    EndOfMessage {
        len: u16,
        packets: u8,
    },
    /// Announces a message to every node.
    Broadcast {
        len: u16,
        packets: u8,
    },
    Abort(AbortReason),
}

#[allow(clippy::many_single_char_names)] // the bytes of a frame
impl Control {
    pub(crate) fn encode(self, pgn: Pgn) -> [u8; 8] {
        let [a, b, c, d, e] = match self {
            Self::RequestToSend {
                len,
                packets,
                limit,
            } => {
                let [low, high] = len.to_le_bytes();
                [16, low, high, packets, limit]
            }
            Self::ClearToSend { packets, next } => [17, packets, next, 0xFF, 0xFF],
            Self::EndOfMessage { len, packets } => {
                let [low, high] = len.to_le_bytes();
                [19, low, high, packets, 0xFF]
            }
            Self::Broadcast { len, packets } => {
                let [low, high] = len.to_le_bytes();
                [32, low, high, packets, 0xFF]
            }
            Self::Abort(reason) => [255, reason.0, 0xFF, 0xFF, 0xFF],
        };
        let [x, y, z] = pgn.to_bytes();
        [a, b, c, d, e, x, y, z]
    }

    /// `None` for what is invalid or unknown.
    pub(crate) fn decode(data: &[u8]) -> Option<(Self, Pgn)> {
        let &[kind, b, c, d, e, x, y, z] = data else {
            return None;
        };
        let len = u16::from_le_bytes([b, c]);
        let control = match kind {
            16 => Self::RequestToSend {
                len,
                packets: d,
                limit: e,
            },
            17 => Self::ClearToSend {
                packets: b,
                next: c,
            },
            19 => Self::EndOfMessage { len, packets: d },
            32 => Self::Broadcast { len, packets: d },
            255 => Self::Abort(AbortReason(b)),
            _ => return None,
        };
        Some((control, Pgn::from_bytes([x, y, z])?))
    }
}

/// How many packets a message needs.
#[allow(clippy::cast_possible_truncation)] // at most 255, as the length is checked
pub(crate) fn packet_count(len: usize) -> u8 {
    len.min(MAX_LEN).div_ceil(PACKET_LEN) as u8
}

/// A data frame: its number, counting from 1, and its part of the message.
pub(crate) fn packet(message: &[u8], number: u8) -> [u8; 8] {
    let mut data = [0xFF; 8];
    data[0] = number;
    let start = (usize::from(number) - 1) * PACKET_LEN;
    let rest = message.get(start..).unwrap_or_default();
    let part = &rest[..rest.len().min(PACKET_LEN)];
    data[1..=part.len()].copy_from_slice(part);
    data
}
