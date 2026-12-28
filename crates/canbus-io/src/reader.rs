//! [`LogReader`]: the messages of a log file.

use std::fmt;
use std::fs::File;
use std::io::{self, BufRead, BufReader, Read};
use std::path::Path;

use canbus_core::{Error, ErrorKind, Message, Result};

use crate::Format;
use crate::text::{Decoder, LineError};
use crate::{asc, candump, csv, trc};

/// The longest line that is read, in bytes. The longest messages take a few hundred.
const MAX_LINE: u64 = 64 * 1024;

/// The messages of a log file, as an iterator that reads the file as it goes.
///
/// Lines that are malformed are skipped, logged as warnings with their numbers, and
/// counted in [`LogReader::skipped_lines`]. An error means that reading failed, and ends
/// the iterator.
pub struct LogReader {
    input: Box<dyn BufRead + Send>,
    decoder: Box<dyn Decoder>,
    /// What messages about it call the file.
    name: String,
    line: Vec<u8>,
    line_number: u64,
    skipped: u64,
    done: bool,
}

impl fmt::Debug for LogReader {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LogReader")
            .field("name", &self.name)
            .field("line_number", &self.line_number)
            .field("skipped", &self.skipped)
            .finish_non_exhaustive()
    }
}

impl LogReader {
    /// Opens a file. The extension says the format.
    ///
    /// # Errors
    ///
    /// Those of [`read`](crate::read).
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let (format, compressed) = Format::from_path(path)?;
        let name = path.display().to_string();
        let file = File::open(path).map_err(|e| failed(&name, "can't open it", e))?;
        let input: Box<dyn Read + Send> = if compressed {
            decompress(file)?
        } else {
            Box::new(file)
        };
        Self::with_name(format, input, name)
    }

    /// Reads messages from anything that has bytes.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`] for a format that can't be read.
    pub fn new(format: Format, input: impl Read + Send + 'static) -> Result<Self> {
        Self::with_name(format, input, "the log".to_owned())
    }

    fn with_name(format: Format, input: impl Read + Send + 'static, name: String) -> Result<Self> {
        let decoder: Box<dyn Decoder> = match format {
            Format::Asc => Box::<asc::Reader>::default(),
            Format::Candump => Box::new(candump::Reader),
            Format::Trc => Box::<trc::Reader>::default(),
            Format::Csv => Box::<csv::Reader>::default(),
            Format::Printer => {
                return Err(Error::new(
                    ErrorKind::Unsupported,
                    format!("{name}: files of printed messages can't be read"),
                ));
            }
        };
        Ok(Self {
            input: Box::new(BufReader::new(input)),
            decoder,
            name,
            line: Vec::new(),
            line_number: 0,
            skipped: 0,
            done: false,
        })
    }

    /// How many lines were skipped so far because they are malformed.
    pub fn skipped_lines(&self) -> u64 {
        self.skipped
    }

    /// Reads the next line, or the start of one that is too long. `false` at the end.
    fn read_line(&mut self) -> io::Result<bool> {
        self.line.clear();
        self.line_number += 1;
        let mut limited = (&mut self.input).take(MAX_LINE);
        let n = limited.read_until(b'\n', &mut self.line)?;
        if n as u64 == MAX_LINE && self.line.last() != Some(&b'\n') {
            self.input.skip_until(b'\n')?;
        }
        Ok(n > 0)
    }
}

impl Iterator for LogReader {
    type Item = Result<Message>;

    fn next(&mut self) -> Option<Self::Item> {
        while !self.done {
            match self.read_line() {
                Ok(true) => {}
                Ok(false) => {
                    self.done = true;
                    break;
                }
                Err(e) => {
                    self.done = true;
                    return Some(Err(failed(&self.name, "reading failed", e)));
                }
            }
            // Dates may contain umlauts in any encoding. All else is ASCII.
            let line = String::from_utf8_lossy(&self.line);
            let line = line.trim_start_matches('\u{FEFF}').trim();
            if line.is_empty() {
                continue;
            }
            match self.decoder.line(line) {
                Ok(Some(msg)) => return Some(Ok(msg)),
                Ok(None) => {}
                Err(LineError::Skip(why)) => {
                    self.skipped += 1;
                    let (name, number) = (&self.name, self.line_number);
                    log::warn!("{name}, line {number}: skipped, as {why}");
                }
                Err(LineError::Fatal(e)) => {
                    self.done = true;
                    let message = format!("{}: {}", self.name, e.message());
                    return Some(Err(Error::new(e.kind(), message)));
                }
            }
        }
        None
    }
}

impl std::iter::FusedIterator for LogReader {}

/// An error from the operating system about a file.
pub(crate) fn failed(name: &str, what: &str, e: io::Error) -> Error {
    let error = Error::new(ErrorKind::Operation, format!("{name}: {what}: {e}"));
    match e.raw_os_error() {
        Some(code) => error.with_code(code.into()),
        None => error,
    }
    .with_source(e)
}

#[cfg(feature = "gz")]
#[allow(clippy::unnecessary_wraps)] // as without the feature
fn decompress(file: File) -> Result<Box<dyn Read + Send>> {
    // python-can appends to a compressed file by adding another gzip stream.
    let file = BufReader::new(file);
    Ok(Box::new(flate2::bufread::MultiGzDecoder::new(file)))
}

#[cfg(not(feature = "gz"))]
fn decompress(_: File) -> Result<Box<dyn Read + Send>> {
    Err(crate::writer::no_gz())
}
