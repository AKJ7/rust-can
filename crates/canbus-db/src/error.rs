//! [`DbError`] and [`Problem`]: what is wrong with a file, a name or a value.

use std::fmt;
use std::io;

use canbus_core::{Error, ErrorKind, FrameError};

/// Something in a file that isn't as it should be.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Problem {
    /// The line in the file, counted from 1, if it is known.
    pub line: Option<usize>,
    /// What is wrong.
    pub text: String,
}

impl Problem {
    pub(crate) fn new(line: impl Into<Option<usize>>, text: impl Into<String>) -> Self {
        Self {
            line: line.into(),
            text: text.into(),
        }
    }
}

impl fmt::Display for Problem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.line {
            Some(line) => write!(f, "line {line}: {}", self.text),
            None => f.write_str(&self.text),
        }
    }
}

/// Why a database could not be read or used.
///
/// It can be turned into an [`Error`] with `?`, for programs that also use buses.
#[derive(Debug)]
#[non_exhaustive]
pub enum DbError {
    /// Reading or writing the file failed.
    Io(io::Error),
    /// The file has a mistake.
    Invalid(Problem),
    /// Neither the options nor the extension say which format a file has.
    UnknownFormat(String),
    /// There is no text encoding of this name.
    UnknownEncoding(String),
    /// No message has this name.
    UnknownMessage(String),
    /// No signal has this name.
    UnknownSignal(String),
    /// No schedule has this name.
    UnknownSchedule(String),
    /// No message has the identifier of this frame, or it is not a data frame.
    NoMessage,
    /// A value does not fit into a signal, or is outside of the limits in the file.
    OutOfRange {
        /// The signal.
        signal: String,
        /// The value.
        value: String,
    },
    /// The value table of a signal does not have this text.
    UnknownChoice {
        /// The signal.
        signal: String,
        /// The text.
        choice: String,
    },
    /// The message does not have this signal with the present values of its multiplexers.
    Inactive(String),
    /// The message can't be used like this, such as one that contains others.
    Unsupported(String),
    /// The message can't be a frame.
    Frame(FrameError),
}

/// The result of functions on databases.
pub type Result<T, E = DbError> = std::result::Result<T, E>;

impl fmt::Display for DbError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::Invalid(problem) => write!(f, "{problem}"),
            Self::UnknownFormat(name) => write!(
                f,
                "can't tell the format of `{name}`: it should end in .dbc, .arxml, .kcd, .sym, .dbf or .ldf"
            ),
            Self::UnknownEncoding(name) => write!(f, "unknown text encoding `{name}`"),
            Self::UnknownMessage(name) => write!(f, "there is no message `{name}`"),
            Self::UnknownSignal(name) => write!(f, "there is no signal `{name}`"),
            Self::UnknownSchedule(name) => write!(f, "there is no schedule `{name}`"),
            Self::NoMessage => f.write_str("the database has no message for this frame"),
            Self::OutOfRange { signal, value } => {
                write!(f, "{value} is out of range for the signal `{signal}`")
            }
            Self::UnknownChoice { signal, choice } => {
                write!(f, "the signal `{signal}` has no value called `{choice}`")
            }
            Self::Inactive(signal) => write!(
                f,
                "the multiplexer has a value with which the signal `{signal}` isn't there"
            ),
            Self::Unsupported(why) => f.write_str(why),
            Self::Frame(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for DbError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            Self::Frame(e) => Some(e),
            _ => None,
        }
    }
}

impl From<io::Error> for DbError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

impl From<FrameError> for DbError {
    fn from(e: FrameError) -> Self {
        Self::Frame(e)
    }
}

impl From<DbError> for Error {
    fn from(e: DbError) -> Self {
        let kind = match e {
            DbError::Io(_) => ErrorKind::Operation,
            _ => ErrorKind::InvalidInput,
        };
        Self::new(kind, e.to_string()).with_source(e)
    }
}

/// Collects what is wrong with a file. In strict mode, the first mistake ends reading it.
#[derive(Debug, Default)]
pub(crate) struct Report {
    pub(crate) strict: bool,
    pub(crate) warnings: Vec<Problem>,
}

impl Report {
    /// Something that doesn't change what the messages mean.
    pub(crate) fn warn(&mut self, line: impl Into<Option<usize>>, text: impl Into<String>) {
        self.warnings.push(Problem::new(line, text));
    }

    /// Something that does.
    pub(crate) fn mistake(&mut self, problem: Problem) -> Result<()> {
        if self.strict {
            return Err(DbError::Invalid(problem));
        }
        self.warnings.push(problem);
        Ok(())
    }

    /// The value, or nothing after a mistake that is tolerated.
    pub(crate) fn tolerate<T>(&mut self, result: Result<T, Problem>) -> Result<Option<T>> {
        match result {
            Ok(value) => Ok(Some(value)),
            Err(problem) => self.mistake(problem).map(|()| None),
        }
    }
}
