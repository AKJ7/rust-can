//! [`DoipError`]: what went wrong.

use std::{fmt, io};

use canbus_core::{Error, ErrorKind};
use canbus_uds::UdsError;

use crate::codes::{ActivationCode, DiagnosticNackCode, NackCode};

/// Why something didn't work.
///
/// It can be turned into an [`Error`] or a [`UdsError`] with `?`.
#[derive(Debug)]
#[non_exhaustive]
pub enum DoipError {
    /// The vehicle didn't activate routing.
    NotActivated(ActivationCode),
    /// A diagnostic message didn't get to its control unit.
    Diagnostic {
        /// The control unit's address.
        target: u16,
        /// Why not.
        code: DiagnosticNackCode,
    },
    /// The other side refused a message as a whole.
    Nack(NackCode),
    /// No answer came in time. This is what was waited for.
    Timeout(&'static str),
    /// A message was not as the standard says.
    Malformed(String),
    /// The connection couldn't be opened, or was lost.
    Transport(Error),
}

/// The result of DoIP functions.
pub type Result<T, E = DoipError> = std::result::Result<T, E>;

impl DoipError {
    pub(crate) fn io(what: &str, e: io::Error) -> Self {
        let kind = match e.kind() {
            io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock => ErrorKind::Timeout,
            _ => ErrorKind::Operation,
        };
        Self::Transport(Error::new(kind, format!("{what}: {e}")).with_source(e))
    }

    pub(crate) fn closed(why: &str) -> Self {
        Self::Transport(Error::new(ErrorKind::Closed, why))
    }
}

impl fmt::Display for DoipError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotActivated(code) => write!(f, "routing was not activated: {code}"),
            Self::Diagnostic { target, code } => {
                write!(f, "a message to 0x{target:04X} was refused: {code}")
            }
            Self::Nack(code) => write!(f, "a message was refused: {code}"),
            Self::Timeout(what) => write!(f, "{what} didn't come in time"),
            Self::Malformed(what) => f.write_str(what),
            Self::Transport(e) => f.write_str(e.message()),
        }
    }
}

impl std::error::Error for DoipError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Transport(e) => Some(e),
            _ => None,
        }
    }
}

impl From<DoipError> for Error {
    fn from(e: DoipError) -> Self {
        let kind = match e {
            DoipError::Transport(e) => return e,
            DoipError::Timeout(_) => ErrorKind::Timeout,
            DoipError::NotActivated(_) => ErrorKind::Initialization,
            _ => ErrorKind::Operation,
        };
        Self::new(kind, e.to_string()).with_source(e)
    }
}

impl From<DoipError> for UdsError {
    fn from(e: DoipError) -> Self {
        Self::Transport(e.into())
    }
}
