//! [`IsoTpError`]: why a message was not transferred.

use core::fmt;

use canbus_core::{Error, ErrorKind};

/// Why a message could not be sent or received.
///
/// [`IsoTp`](crate::IsoTp) returns it as the source of an [`Error`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum IsoTpError {
    /// The message to send is empty.
    Empty,
    /// The message to send is longer than the protocol allows, 4 GiB.
    TooLong,
    /// The previous message is still being sent.
    Busy,
    /// The other side didn't answer with a flow control frame in time (`N_TIMEOUT_Bs`).
    FlowControlTimeout,
    /// The other side stopped in the middle of a message (`N_TIMEOUT_Cr`).
    ConsecutiveFrameTimeout,
    /// A frame of a message was lost or out of order (`N_WRONG_SN`).
    WrongSequenceNumber {
        /// The number that should have come next, 0–15.
        expected: u8,
        /// The number that came.
        received: u8,
    },
    /// A flow control frame had an unknown status (`N_INVALID_FS`).
    InvalidFlowStatus(u8),
    /// The other side asked to wait too many times.
    TooManyWaits,
    /// The message is too long for the other side (`N_BUFFER_OVFLW`).
    Overflow,
    /// The other side started a new message before the end of this one (`N_UNEXP_PDU`).
    Interrupted,
}

impl fmt::Display for IsoTpError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Empty => f.write_str("an ISO-TP message can't be empty"),
            Self::TooLong => f.write_str("an ISO-TP message can't be longer than 4 GiB"),
            Self::Busy => f.write_str("the previous message is still being sent"),
            Self::FlowControlTimeout => f.write_str("no flow control frame came in time"),
            Self::ConsecutiveFrameTimeout => {
                f.write_str("the rest of the message didn't come in time")
            }
            Self::WrongSequenceNumber { expected, received } => write!(
                f,
                "a frame was lost: expected sequence number {expected}, received {received}"
            ),
            Self::InvalidFlowStatus(status) => {
                write!(f, "a flow control frame had the unknown status {status}")
            }
            Self::TooManyWaits => f.write_str("the receiver asked to wait too many times"),
            Self::Overflow => f.write_str("the message is too long for the receiver"),
            Self::Interrupted => f.write_str("a new message started before the end of this one"),
        }
    }
}

impl core::error::Error for IsoTpError {}

impl From<IsoTpError> for Error {
    fn from(e: IsoTpError) -> Self {
        let kind = match e {
            IsoTpError::Empty | IsoTpError::TooLong => ErrorKind::InvalidInput,
            IsoTpError::FlowControlTimeout | IsoTpError::ConsecutiveFrameTimeout => {
                ErrorKind::Timeout
            }
            _ => ErrorKind::Operation,
        };
        Self::new(kind, alloc::format!("{e}")).with_source(e)
    }
}
