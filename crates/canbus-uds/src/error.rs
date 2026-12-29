//! [`UdsError`]: why a request had no useful answer.

use alloc::format;
use alloc::string::String;
use core::fmt;

use canbus_core::{Error, ErrorKind};

use crate::service::{Nrc, Service};

/// Why a request failed.
///
/// It can be turned into an [`Error`] with `?`, for programs that also use buses.
#[derive(Debug)]
#[non_exhaustive]
pub enum UdsError {
    /// The control unit refused the request.
    Negative {
        /// The service that was asked for.
        service: Service,
        /// Why it refused.
        code: Nrc,
    },
    /// No answer came in time.
    Timeout,
    /// An answer, or a request to a server, was not as the standard says.
    Malformed(String),
    /// A request can't be made with these values, or an answer doesn't fit what was asked.
    Invalid(String),
    /// Sending or receiving failed.
    Transport(Error),
}

/// The result of UDS functions.
pub type Result<T, E = UdsError> = core::result::Result<T, E>;

impl UdsError {
    /// Why the control unit refused the request, if it did.
    pub fn code(&self) -> Option<Nrc> {
        match self {
            Self::Negative { code, .. } => Some(*code),
            _ => None,
        }
    }

    pub(crate) fn malformed(what: impl Into<String>) -> Self {
        Self::Malformed(what.into())
    }

    pub(crate) fn invalid(what: impl Into<String>) -> Self {
        Self::Invalid(what.into())
    }
}

impl fmt::Display for UdsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Negative { service, code } => write!(f, "{service} was refused: {code}"),
            Self::Timeout => f.write_str("the control unit didn't answer in time"),
            Self::Malformed(what) | Self::Invalid(what) => f.write_str(what),
            Self::Transport(e) => write!(f, "{}", e.message()),
        }
    }
}

impl core::error::Error for UdsError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Transport(e) => Some(e),
            _ => None,
        }
    }
}

impl From<Error> for UdsError {
    fn from(e: Error) -> Self {
        Self::Transport(e)
    }
}

impl From<UdsError> for Error {
    fn from(e: UdsError) -> Self {
        let kind = match e {
            UdsError::Transport(e) => return e,
            UdsError::Timeout => ErrorKind::Timeout,
            UdsError::Invalid(_) => ErrorKind::InvalidInput,
            UdsError::Negative { .. } | UdsError::Malformed(_) => ErrorKind::Operation,
        };
        Self::new(kind, format!("{e}")).with_source(e)
    }
}
