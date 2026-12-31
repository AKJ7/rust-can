//! [`A2lError`] and [`Problem`]: what is wrong with a file, a name or a value.

use std::fmt;
use std::io;

use canbus_core::{Error, ErrorKind};

/// Something in a file that isn't as it should be. It is left out, and reading goes on.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Problem {
    /// The file, if it is another one that was included.
    pub file: Option<String>,
    /// The line, counted from 1.
    pub line: usize,
    /// What is wrong.
    pub text: String,
}

impl fmt::Display for Problem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(file) = &self.file {
            write!(f, "{file}, ")?;
        }
        write!(f, "line {}: {}", self.line, self.text)
    }
}

/// Why something didn't work.
///
/// It can be turned into an [`Error`] with `?`, for programs that also use buses.
#[derive(Debug)]
#[non_exhaustive]
pub enum A2lError {
    /// Reading or writing the file failed.
    Io(io::Error),
    /// The file isn't what it should be.
    Invalid(String),
    /// Nothing has this name.
    Unknown(String),
    /// Something that this crate can't do.
    Unsupported(String),
    /// A value that can't be converted, or is outside of its limits.
    Value(String),
    /// The memory couldn't be read or written.
    Memory(Box<dyn std::error::Error + Send + Sync>),
}

/// The result of functions on A2L files.
pub type Result<T, E = A2lError> = std::result::Result<T, E>;

impl fmt::Display for A2lError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::Unknown(name) => write!(f, "nothing is called `{name}`"),
            Self::Invalid(what) | Self::Unsupported(what) | Self::Value(what) => f.write_str(what),
            Self::Memory(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for A2lError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            Self::Memory(e) => Some(&**e),
            _ => None,
        }
    }
}

impl From<io::Error> for A2lError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

impl From<A2lError> for Error {
    fn from(e: A2lError) -> Self {
        let kind = match e {
            A2lError::Io(_) | A2lError::Memory(_) => ErrorKind::Operation,
            A2lError::Unsupported(_) => ErrorKind::Unsupported,
            _ => ErrorKind::InvalidInput,
        };
        Self::new(kind, e.to_string()).with_source(e)
    }
}
