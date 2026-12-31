//! [`J1939Error`]: what can go wrong.

use core::fmt;

use canbus_core::{Error, ErrorKind};

/// Why a message could not be sent or received, or was invalid.
///
/// [`J1939`](crate::J1939) returns it as the source of an [`Error`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum J1939Error {
    /// This is not a parameter group number.
    InvalidPgn(u32),
    /// The priority is above 7.
    InvalidPriority(u8),
    /// The message can't go to this address: no node can have it, or messages of up to 8
    /// bytes with this parameter group always go to every node.
    InvalidDestination(u8),
    /// A part of a NAME is out of its range.
    InvalidName,
    /// The message is longer than its protocol allows: 1785 bytes to every node, 117 MB to one,
    /// 16 MB with J1939-22, 223 bytes in fast packets, or 64 bytes for groups in one frame.
    TooLong,
    /// The assurance data don't have one of the sizes that they can have.
    InvalidAssurance,
    /// A number of a fault code is out of its range.
    InvalidFault,
    /// The data of this J1587 parameter has the wrong length, or there is no such parameter.
    InvalidParameter(u16),
    /// The node has no address, so it can't send.
    NoAddress,
    /// Another node took this node's address while the message was sent.
    AddressLost,
    /// The other side didn't answer or go on in time.
    Timeout,
    /// The other side gave up the message.
    Aborted(AbortReason),
    /// Frames were lost, and asking for them again didn't help.
    Lost,
    /// The other side asked for frames while they were sent, or too many times.
    UnexpectedRequest,
    /// The other side started a new message before the end of this one.
    Interrupted,
}

impl fmt::Display for J1939Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidPgn(raw) => write!(f, "{raw:#X} is not a parameter group number"),
            Self::InvalidPriority(priority) => write!(f, "priority {priority} is above 7"),
            Self::InvalidDestination(address) => {
                write!(f, "the message can't be sent to address {address}")
            }
            Self::InvalidName => f.write_str("a part of the NAME is out of range"),
            Self::TooLong => f.write_str("the message is too long"),
            Self::InvalidAssurance => f.write_str("the assurance data have the wrong size"),
            Self::InvalidFault => f.write_str("a part of the fault code is out of range"),
            Self::InvalidParameter(pid) => {
                write!(
                    f,
                    "parameter {pid} doesn't exist, or its data has the wrong length"
                )
            }
            Self::NoAddress => f.write_str("the node has no address"),
            Self::AddressLost => f.write_str("another node took the address"),
            Self::Timeout => f.write_str("the other node didn't go on in time"),
            Self::Aborted(reason) => write!(f, "the other node gave up: {reason}"),
            Self::Lost => f.write_str("a part of the message was lost"),
            Self::UnexpectedRequest => {
                f.write_str("the other node asked for data at the wrong time or too often")
            }
            Self::Interrupted => f.write_str("a new message started before the end of this one"),
        }
    }
}

impl core::error::Error for J1939Error {}

impl From<J1939Error> for Error {
    fn from(e: J1939Error) -> Self {
        let kind = match e {
            J1939Error::InvalidPgn(_)
            | J1939Error::InvalidPriority(_)
            | J1939Error::InvalidDestination(_)
            | J1939Error::InvalidName
            | J1939Error::InvalidAssurance
            | J1939Error::InvalidFault
            | J1939Error::InvalidParameter(_)
            | J1939Error::TooLong => ErrorKind::InvalidInput,
            J1939Error::Timeout => ErrorKind::Timeout,
            _ => ErrorKind::Operation,
        };
        Self::new(kind, alloc::format!("{e}")).with_source(e)
    }
}

/// Why a node gave up a long message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AbortReason(pub u8);

impl AbortReason {
    pub(crate) const BUSY: Self = Self(1);
    pub(crate) const RESOURCES: Self = Self(2);
    pub(crate) const TIMEOUT: Self = Self(3);
    pub(crate) const REQUEST_WHILE_SENDING: Self = Self(4);
    pub(crate) const TOO_MANY_REQUESTS: Self = Self(5);
    pub(crate) const TOO_LONG: Self = Self(9);
    pub(crate) const TOO_MANY_PACKETS: Self = Self(11);
    pub(crate) const WRONG_OFFSET: Self = Self(12);
    pub(crate) const OTHER: Self = Self(250);
}

impl fmt::Display for AbortReason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self.0 {
            1 => "it is busy with another message",
            2 => "it needs its resources for something else",
            3 => "it waited too long",
            4 => "data was asked for while it was sent",
            5 => "data was asked for too many times",
            6 => "data came unexpectedly",
            7 => "a sequence number was wrong",
            8 => "a sequence number came twice",
            9 => "the message is too long",
            10 => "the packets were announced for another message",
            11 => "more packets were announced than asked for",
            12 => "the packets were announced with a wrong offset",
            14 => "data was asked for of another message",
            15 => "more data was asked for than there is",
            other => return write!(f, "reason {other}"),
        })
    }
}
