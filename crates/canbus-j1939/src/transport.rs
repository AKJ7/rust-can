//! The frames of the transport protocols, as bytes: that of J1939-21, the extended one, and that
//! of J1939-22.

use alloc::vec::Vec;
use core::time::Duration;

use crate::{AbortReason, Pgn};

/// T1: between two frames of a block.
pub(crate) const NEXT_PACKET: Duration = Duration::from_millis(750);
/// T2 and T3: after asking for a block, and after sending one.
pub(crate) const ANSWER: Duration = Duration::from_millis(1250);
/// T4: after being told to wait.
pub(crate) const HOLD: Duration = Duration::from_millis(1050);
/// T5 of J1939-22: after saying that all was sent.
pub(crate) const CONFIRMATION: Duration = Duration::from_secs(3);
/// How many times in a row the same frame may be asked for again.
pub(crate) const MAX_RETRIES: u8 = 2;

/// Which protocol carries a message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(crate) enum Kind {
    /// For 9 to 1785 bytes.
    Classic,
    /// For more, to one node.
    Extended,
    /// J1939-22, for CAN FD.
    Fd,
}

impl Kind {
    /// What a frame belongs to, and whether it is a data frame. J1939-22 needs CAN FD: in other
    /// frames, its numbers can mean something else.
    pub(crate) const fn of(pgn: Pgn, is_fd: bool) -> Option<(Self, bool)> {
        Some(match pgn {
            Pgn::TRANSPORT_CONTROL => (Self::Classic, false),
            Pgn::TRANSPORT_DATA => (Self::Classic, true),
            Pgn::EXTENDED_CONTROL => (Self::Extended, false),
            Pgn::EXTENDED_DATA => (Self::Extended, true),
            Pgn::FD_CONTROL if is_fd => (Self::Fd, false),
            Pgn::FD_DATA if is_fd => (Self::Fd, true),
            _ => return None,
        })
    }

    pub(crate) const fn control_pgn(self) -> Pgn {
        match self {
            Self::Classic => Pgn::TRANSPORT_CONTROL,
            Self::Extended => Pgn::EXTENDED_CONTROL,
            Self::Fd => Pgn::FD_CONTROL,
        }
    }

    pub(crate) const fn data_pgn(self) -> Pgn {
        match self {
            Self::Classic => Pgn::TRANSPORT_DATA,
            Self::Extended => Pgn::EXTENDED_DATA,
            Self::Fd => Pgn::FD_DATA,
        }
    }

    /// The bytes of a message in one frame.
    pub(crate) const fn packet_len(self) -> usize {
        match self {
            Self::Classic | Self::Extended => 7,
            Self::Fd => 60,
        }
    }

    /// The shortest and longest message.
    const fn lengths(self) -> (usize, usize) {
        match self {
            Self::Classic => (9, 1785),
            Self::Extended => (1786, 7 * 0xFF_FFFF),
            Self::Fd => (1, 0xFF_FFFF),
        }
    }

    pub(crate) const fn max_len(self) -> usize {
        self.lengths().1
    }

    /// How many packets a message needs, or `None` if it isn't for this protocol.
    pub(crate) fn packet_count(self, len: usize) -> Option<u32> {
        let (min, max) = self.lengths();
        if !(min..=max).contains(&len) {
            return None;
        }
        u32::try_from(len.div_ceil(self.packet_len())).ok()
    }

    /// A data frame with a part of the message. Packets count from 1, and those of the extended
    /// protocol from `offset`.
    pub(crate) fn packet(self, session: u8, message: &[u8], number: u32, offset: u32) -> Vec<u8> {
        let [low, middle, high, _] = number.to_le_bytes();
        let mut data = match self {
            Self::Classic | Self::Extended => {
                Vec::from([number.wrapping_sub(offset).to_le_bytes()[0]])
            }
            Self::Fd => Vec::from([session << 4, low, middle, high]),
        };
        let start = usize::try_from(number - 1).unwrap_or(usize::MAX);
        let start = start.saturating_mul(self.packet_len());
        let rest = message.get(start..).unwrap_or_default();
        data.extend(&rest[..rest.len().min(self.packet_len())]);
        let len = canbus_core::frame::fd_padded_len(data.len()).unwrap_or(data.len());
        data.resize(len.max(8), 0xFF);
        data
    }

    /// Takes a data frame apart: the session, the number, and the part of the message.
    pub(crate) fn split_packet(self, data: &[u8]) -> Option<(u8, u32, &[u8])> {
        match self {
            Self::Classic | Self::Extended => {
                let (&number, data) = data.split_first()?;
                Some((0, number.into(), data))
            }
            Self::Fd => {
                let (&[session, low, middle, high], data) = data.split_first_chunk()?;
                let number = u32::from_le_bytes([low, middle, high, 0]);
                Some((session >> 4, number, data))
            }
        }
    }
}

/// What a connection management frame says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Control {
    /// Announces a message to one node.
    RequestToSend {
        len: u32,
        packets: u32,
        /// The most packets to ask for at once.
        limit: u8,
    },
    /// Asks for packets. None means to wait.
    ClearToSend {
        packets: u8,
        next: u32,
    },
    /// Of the extended protocol: the next packets start after this one.
    Offset {
        packets: u8,
        offset: u32,
    },
    /// Of J1939-22: all packets were sent.
    Finished {
        len: u32,
        packets: u32,
    },
    /// The whole message arrived.
    EndOfMessage {
        len: u32,
        packets: u32,
    },
    /// Announces a message to every node.
    Broadcast {
        len: u32,
        packets: u32,
    },
    Abort(AbortReason),
}

#[allow(clippy::many_single_char_names)] // the bytes of a frame
impl Control {
    pub(crate) fn encode(self, kind: Kind, session: u8, pgn: Pgn) -> Vec<u8> {
        if kind == Kind::Fd {
            return self.encode_fd(session, pgn);
        }
        let extended = kind == Kind::Extended;
        // Those with `packets` as a byte are only for the classic protocol, where it is one.
        let byte = |number: u32| number.to_le_bytes()[0];
        let [a, b, c, d, e] = match self {
            Self::RequestToSend { len, .. } if extended => with_u32(20, len),
            Self::EndOfMessage { len, .. } if extended => with_u32(23, len),
            Self::ClearToSend { packets, next } if extended => with_u24(21, packets, next),
            Self::Offset { packets, offset } => with_u24(22, packets, offset),
            Self::RequestToSend {
                len,
                packets,
                limit,
            } => {
                let [low, high, ..] = len.to_le_bytes();
                [16, low, high, byte(packets), limit]
            }
            Self::ClearToSend { packets, next } => [17, packets, byte(next), 0xFF, 0xFF],
            Self::EndOfMessage { len, packets } | Self::Finished { len, packets } => {
                let [low, high, ..] = len.to_le_bytes();
                [19, low, high, byte(packets), 0xFF]
            }
            Self::Broadcast { len, packets } => {
                let [low, high, ..] = len.to_le_bytes();
                [32, low, high, byte(packets), 0xFF]
            }
            Self::Abort(reason) => [255, reason.0, 0xFF, 0xFF, 0xFF],
        };
        let [x, y, z] = pgn.to_bytes();
        Vec::from([a, b, c, d, e, x, y, z])
    }

    /// Control and session, length, packets, two bytes that depend on it, and what it is about.
    fn encode_fd(self, session: u8, pgn: Pgn) -> Vec<u8> {
        const NONE: u32 = 0xFF_FFFF;
        let (control, len, packets, x, y) = match self {
            Self::RequestToSend {
                len,
                packets,
                limit,
            } => (0, len, packets, limit, 0),
            Self::ClearToSend { packets, next } => (1, NONE, next, packets, 0),
            Self::Finished { len, packets } => (2, len, packets, 0, 0),
            Self::EndOfMessage { len, packets } => (3, len, packets, 0xFF, 0xFF),
            Self::Broadcast { len, packets } => (4, len, packets, 0xFF, 0),
            Self::Abort(reason) => (15, NONE, NONE, 0xFF, reason.0),
            Self::Offset { .. } => (14, NONE, NONE, 0xFF, 0xFF), // there is none
        };
        let mut data = Vec::from([session << 4 | control]);
        data.extend(&len.to_le_bytes()[..3]);
        data.extend(&packets.to_le_bytes()[..3]);
        data.extend([x, y]);
        data.extend(pgn.to_bytes());
        data
    }

    /// With the session. `None` for what is invalid or unknown.
    pub(crate) fn decode(kind: Kind, data: &[u8]) -> Option<(Self, u8, Pgn)> {
        if kind == Kind::Fd {
            return Self::decode_fd(data);
        }
        let &[control, b, c, d, e, x, y, z] = data else {
            return None;
        };
        let pgn = Pgn::from_bytes([x, y, z])?;
        let short = u32::from(u16::from_le_bytes([b, c]));
        let long = u32::from_le_bytes([b, c, d, e]);
        let number = u32::from_le_bytes([c, d, e, 0]);
        let control = match (kind, control) {
            (_, 255) => Self::Abort(AbortReason(b)),
            (Kind::Classic, 16) => Self::RequestToSend {
                len: short,
                packets: d.into(),
                limit: e,
            },
            (Kind::Classic, 17) => Self::ClearToSend {
                packets: b,
                next: c.into(),
            },
            (Kind::Classic, 19) => Self::EndOfMessage {
                len: short,
                packets: d.into(),
            },
            (Kind::Classic, 32) => Self::Broadcast {
                len: short,
                packets: d.into(),
            },
            (Kind::Extended, 20) => Self::RequestToSend {
                len: long,
                packets: long.div_ceil(7),
                limit: 0xFF,
            },
            (Kind::Extended, 21) => Self::ClearToSend {
                packets: b,
                next: number,
            },
            (Kind::Extended, 22) => Self::Offset {
                packets: b,
                offset: number,
            },
            (Kind::Extended, 23) => Self::EndOfMessage {
                len: long,
                packets: long.div_ceil(7),
            },
            _ => return None,
        };
        Some((control, 0, pgn))
    }

    fn decode_fd(data: &[u8]) -> Option<(Self, u8, Pgn)> {
        let &[first, a, b, c, d, e, f, x, y, p, q, r] = data.first_chunk()?;
        let len = u32::from_le_bytes([a, b, c, 0]);
        let packets = u32::from_le_bytes([d, e, f, 0]);
        let control = match first & 0xF {
            0 => Self::RequestToSend {
                len,
                packets,
                limit: x,
            },
            1 => Self::ClearToSend {
                packets: x,
                next: packets,
            },
            2 => Self::Finished { len, packets },
            3 => Self::EndOfMessage { len, packets },
            4 => Self::Broadcast { len, packets },
            15 => Self::Abort(AbortReason(y)),
            _ => return None,
        };
        Some((control, first >> 4, Pgn::from_bytes([p, q, r])?))
    }
}

const fn with_u32(control: u8, number: u32) -> [u8; 5] {
    let [a, b, c, d] = number.to_le_bytes();
    [control, a, b, c, d]
}

const fn with_u24(control: u8, packets: u8, number: u32) -> [u8; 5] {
    let [a, b, c, _] = number.to_le_bytes();
    [control, packets, a, b, c]
}
