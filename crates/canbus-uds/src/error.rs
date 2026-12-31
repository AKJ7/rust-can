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
    /// The control unit refused a KWP2000 request.
    #[cfg(feature = "kwp")]
    Kwp {
        /// The service that was asked for.
        service: crate::kwp::Service,
        /// Why it refused.
        code: crate::kwp::Nrc,
    },
    /// The control unit refused a GMLAN request.
    #[cfg(feature = "gmlan")]
    Gmlan {
        /// The service that was asked for.
        service: crate::gmlan::Service,
        /// Why it refused.
        code: crate::gmlan::Nrc,
    },
    /// The module refused a KW1281 request. It doesn't say why.
    #[cfg(feature = "kw1281")]
    Kw1281(crate::kw1281::Title),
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
    /// Why the control unit refused the request, if it did. Only for UDS, as other protocols
    /// have codes of their own.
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
            #[cfg(feature = "kwp")]
            Self::Kwp { service, code } => write!(f, "{service} was refused: {code}"),
            #[cfg(feature = "gmlan")]
            Self::Gmlan { service, code } => write!(f, "{service} was refused: {code}"),
            #[cfg(feature = "kw1281")]
            Self::Kw1281(title) => write!(f, "{title} was refused"),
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
            // Refusals and malformed answers.
            _ => ErrorKind::Operation,
        };
        Self::new(kind, format!("{e}")).with_source(e)
    }
}
