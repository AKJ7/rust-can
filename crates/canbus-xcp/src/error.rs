//! [`XcpError`]: why something didn't work.

use std::fmt;

use canbus_core::{Error, ErrorKind};

use crate::ccp;
use crate::codes::{Command, ErrorCode, Resources};

/// Why something didn't work.
///
/// It can be turned into an [`Error`] with `?`, for programs that also use buses.
#[derive(Debug)]
#[non_exhaustive]
pub enum XcpError {
    /// The slave refused a command.
    Refused {
        /// The command.
        command: Command,
        /// Why.
        code: ErrorCode,
    },
    /// The slave refused a command of CCP.
    Ccp {
        /// The command.
        command: ccp::Command,
        /// Why.
        code: ccp::ReturnCode,
    },
    /// The slave needs a key for this, and there is none, or it was wrong.
    Locked(Resources),
    /// The slave didn't answer in time.
    Timeout,
    /// An answer was not as the standard says.
    Malformed(String),
    /// The slave can't do this, or the values are impossible.
    Invalid(String),
    /// Sending or receiving failed.
    Transport(Error),
}

/// The result of XCP functions.
pub type Result<T, E = XcpError> = std::result::Result<T, E>;

impl XcpError {
    /// Why the slave refused a command of XCP, if it did.
    pub const fn code(&self) -> Option<ErrorCode> {
        match self {
            Self::Refused { code, .. } => Some(*code),
            _ => None,
        }
    }

    pub(crate) fn malformed(what: impl Into<String>) -> Self {
        Self::Malformed(what.into())
    }

    pub(crate) fn invalid(what: impl Into<String>) -> Self {
        Self::Invalid(what.into())
    }

    pub(crate) fn io(what: &str, e: std::io::Error) -> Self {
        Self::Transport(Error::new(ErrorKind::Operation, format!("{what}: {e}")).with_source(e))
    }
}

impl fmt::Display for XcpError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Refused { command, code } => write!(f, "{command} was refused: {code}"),
            Self::Ccp { command, code } => write!(f, "{command} was refused: {code}"),
            Self::Locked(resources) => {
                write!(f, "a key is needed for ")?;
                bitflags::parser::to_writer(resources, f)
            }
            Self::Timeout => f.write_str("the slave didn't answer in time"),
            Self::Malformed(what) | Self::Invalid(what) => f.write_str(what),
            Self::Transport(e) => f.write_str(e.message()),
        }
    }
}

impl std::error::Error for XcpError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Transport(e) => Some(e),
            _ => None,
        }
    }
}

impl From<Error> for XcpError {
    fn from(e: Error) -> Self {
        Self::Transport(e)
    }
}

impl From<XcpError> for Error {
    fn from(e: XcpError) -> Self {
        let kind = match e {
            XcpError::Transport(e) => return e,
            XcpError::Timeout => ErrorKind::Timeout,
            XcpError::Invalid(_) => ErrorKind::InvalidInput,
            _ => ErrorKind::Operation,
        };
        Self::new(kind, e.to_string()).with_source(e)
    }
}
