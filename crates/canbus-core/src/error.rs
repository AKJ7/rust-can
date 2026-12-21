//! The error type of bus operations.

use alloc::boxed::Box;
use alloc::string::String;
use core::fmt;

use crate::bit_timing::BitTimingError;
use crate::frame::FrameError;

/// What kind of failure an [`Error`] is.
///
/// The first four correspond to python-can's exceptions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ErrorKind {
    /// The backend can't be used here: built without its feature, or its driver
    /// library is missing. python-can's `CanInterfaceNotImplementedError`.
    Unavailable,
    /// The bus could not be opened or configured. `CanInitializationError`.
    Initialization,
    /// An operation on an open bus failed. `CanOperationError`.
    Operation,
    /// A send did not complete in time. `CanTimeoutError`.
    Timeout,
    /// The bus can't do this, such as setting a state it doesn't support.
    Unsupported,
    /// The input was invalid, such as an FD frame on a classic bus.
    InvalidInput,
    /// The bus was closed.
    Closed,
}

impl fmt::Display for ErrorKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Unavailable => "unavailable",
            Self::Initialization => "initialization failed",
            Self::Operation => "operation failed",
            Self::Timeout => "timed out",
            Self::Unsupported => "unsupported",
            Self::InvalidInput => "invalid input",
            Self::Closed => "closed",
        })
    }
}

/// An error from a bus: its kind, a message, and the driver's own error code when
/// there is one.
#[derive(Debug)]
pub struct Error {
    kind: ErrorKind,
    message: String,
    code: Option<i64>,
    source: Option<Box<dyn core::error::Error + Send + Sync>>,
}

impl Error {
    /// An error of the given kind.
    pub fn new(kind: ErrorKind, message: impl Into<String>) -> Self {
        Self {
            kind,
            message: message.into(),
            code: None,
            source: None,
        }
    }

    /// With the driver's error code.
    #[must_use]
    pub fn with_code(mut self, code: i64) -> Self {
        self.code = Some(code);
        self
    }

    /// With the underlying error.
    #[must_use]
    pub fn with_source(mut self, source: impl core::error::Error + Send + Sync + 'static) -> Self {
        self.source = Some(Box::new(source));
        self
    }

    /// The kind of failure.
    pub fn kind(&self) -> ErrorKind {
        self.kind
    }

    /// The message, without the kind.
    pub fn message(&self) -> &str {
        &self.message
    }

    /// The driver's error code.
    pub fn code(&self) -> Option<i64> {
        self.code
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.kind, self.message)?;
        if let Some(code) = self.code {
            write!(f, " (code {code:#X})")?;
        }
        Ok(())
    }
}

impl core::error::Error for Error {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        self.source
            .as_deref()
            .map(|e| e as &(dyn core::error::Error + 'static))
    }
}

impl From<FrameError> for Error {
    fn from(e: FrameError) -> Self {
        Self::new(ErrorKind::InvalidInput, alloc::format!("{e}")).with_source(e)
    }
}

impl From<BitTimingError> for Error {
    fn from(e: BitTimingError) -> Self {
        Self::new(ErrorKind::InvalidInput, alloc::format!("{e}")).with_source(e)
    }
}

/// The result of a bus operation.
pub type Result<T, E = Error> = core::result::Result<T, E>;

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::string::ToString;

    #[test]
    fn display() {
        let e = Error::new(ErrorKind::Operation, "bus is off").with_code(0x10);
        assert_eq!(e.to_string(), "operation failed: bus is off (code 0x10)");
        let e: Error = FrameError::InvalidDlc(9).into();
        assert_eq!(e.kind(), ErrorKind::InvalidInput);
        assert!(core::error::Error::source(&e).is_some());
    }
}
