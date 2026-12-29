//! [`LogReader`]: the messages of a log file.

use std::fmt;
use std::fs::File;
use std::io::{self, BufRead, BufReader, Read};
use std::path::Path;

use canbus_core::{Error, ErrorKind, FrameBatch, Message, Result, Timestamp, TimestampSource};

use crate::Format;
use crate::text::{Decoder, LineError};
use crate::{asc, candump, csv, trc};

/// The longest line that is read, in bytes. The longest messages take a few hundred.
const MAX_LINE: u64 = 64 * 1024;

/// The messages of a log file, as an iterator that reads the file as it goes.
///
/// Lines that are malformed are skipped, logged as warnings with their numbers, and
/// counted in [`LogReader::skipped_lines`], as are the damaged parts of BLF files. An error
/// means that reading failed, and ends the iterator.
pub struct LogReader {
    source: Source,
    /// What messages about it call the file.
    name: String,
    skipped: u64,
    other_objects: u64,
    done: bool,
}

enum Source {
    Text(Lines),
    #[cfg(feature = "blf")]
    Blf(Box<crate::blf::Reader>),
    #[cfg(feature = "mf4")]
    Mf4(Box<crate::mf4::Reader>),
    #[cfg(feature = "sqlite")]
    Sqlite(Box<crate::sqlite::Reader>),
}

struct Lines {
    input: Box<dyn BufRead + Send>,
    decoder: Box<dyn Decoder>,
    line: Vec<u8>,
    line_number: u64,
}

impl fmt::Debug for LogReader {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LogReader")
            .field("name", &self.name)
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
        Self::open_file(path, format, compressed)
    }

    /// Opens a file of this format, whatever its extension. It is compressed if that is
    /// `gz`.
    ///
    /// # Errors
    ///
    /// Those of [`read`](crate::read).
    pub fn open_as(path: impl AsRef<Path>, format: Format) -> Result<Self> {
        let path = path.as_ref();
        Self::open_file(path, format, crate::is_gz(path))
    }

    fn open_file(path: &Path, format: Format, compressed: bool) -> Result<Self> {
        crate::writer::check_format(format)?;
        let name = path.display().to_string();
        let file = File::open(path).map_err(|e| failed(&name, "can't open it", e))?;
        #[cfg(feature = "mf4")]
        if format == Format::Mf4 && !compressed && file.metadata().is_ok_and(|m| m.is_file()) {
            let reader = crate::mf4::Reader::new(Box::new(BufReader::new(file)), name.clone())?;
            return Ok(Self::with_source(Source::Mf4(Box::new(reader)), name));
        }
        #[cfg(feature = "sqlite")]
        if format == Format::Sqlite && !compressed {
            let reader = crate::sqlite::Reader::open(path, &name)?;
            return Ok(Self::with_source(Source::Sqlite(Box::new(reader)), name));
        }
        let input: Box<dyn Read + Send> = if compressed {
            decompress(file)?
        } else {
            Box::new(file)
        };
        Self::with_name(format, input, name)
    }

    /// Reads messages from anything that has bytes. The start of a BLF file is read at
    /// once, and all of an MF4 file.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`] for a format that can't be read, or `SQLite`, which needs
    /// a file, [`ErrorKind::InvalidInput`] if BLF or MF4 was asked for but is not there, and
    /// [`ErrorKind::Operation`] if reading fails.
    pub fn new(format: Format, input: impl Read + Send + 'static) -> Result<Self> {
        Self::with_name(format, input, "the log".to_owned())
    }

    fn with_name(format: Format, input: impl Read + Send + 'static, name: String) -> Result<Self> {
        crate::writer::check_format(format)?;
        let decoder: Box<dyn Decoder> = match format {
            Format::Asc => Box::<asc::Reader>::default(),
            Format::Candump => Box::new(candump::Reader),
            Format::Trc => Box::<trc::Reader>::default(),
            Format::Csv => Box::<csv::Reader>::default(),
            #[cfg(feature = "blf")]
            Format::Blf => {
                let reader = crate::blf::Reader::with_name(input, name.clone())?;
                return Ok(Self::with_source(Source::Blf(Box::new(reader)), name));
            }
            #[cfg(feature = "mf4")]
            Format::Mf4 => {
                let (mut input, mut bytes) = (input, Vec::new());
                input
                    .read_to_end(&mut bytes)
                    .map_err(|e| failed(&name, "reading failed", e))?;
                let input = Box::new(io::Cursor::new(bytes));
                let reader = crate::mf4::Reader::new(input, name.clone())?;
                return Ok(Self::with_source(Source::Mf4(Box::new(reader)), name));
            }
            // Those without their feature were refused already.
            #[allow(unreachable_patterns)]
            Format::Blf | Format::Mf4 | Format::Sqlite => return Err(crate::writer::needs_file()),
            Format::Printer => {
                return Err(Error::new(
                    ErrorKind::Unsupported,
                    format!("{name}: files of printed messages can't be read"),
                ));
            }
        };
        let lines = Lines {
            input: Box::new(BufReader::new(input)),
            decoder,
            line: Vec::new(),
            line_number: 0,
        };
        Ok(Self::with_source(Source::Text(lines), name))
    }

    fn with_source(source: Source, name: String) -> Self {
        Self {
            source,
            name,
            skipped: 0,
            other_objects: 0,
            done: false,
        }
    }

    /// When the recording started, if what was read of the file so far tells. Messages'
    /// times are later than this by what the file has as their time.
    ///
    /// Always `None` for the formats whose times count from no start, which are candump, CSV
    /// and `SQLite`.
    pub fn start(&self) -> Option<Timestamp> {
        match &self.source {
            Source::Text(lines) => Some(lines.decoder.start())
                .filter(|start| *start != 0)
                .map(|start| Timestamp::from_nanos(start, TimestampSource::Unknown)),
            #[cfg(feature = "blf")]
            Source::Blf(reader) => reader.header().start,
            #[cfg(feature = "mf4")]
            Source::Mf4(reader) => Some(reader.start())
                .filter(|start| *start != 0)
                .map(|start| Timestamp::from_nanos(start, TimestampSource::Unknown)),
            #[cfg(feature = "sqlite")]
            Source::Sqlite(_) => None,
        }
    }

    /// How many lines were skipped so far because they are malformed. In a BLF file, how
    /// many messages, and other places where it is damaged; the same in MF4 files. In an
    /// `SQLite` file, how many rows.
    pub fn skipped_lines(&self) -> u64 {
        match &self.source {
            Source::Text(_) => self.skipped,
            #[cfg(feature = "blf")]
            Source::Blf(reader) => self.skipped + reader.damaged(),
            #[cfg(feature = "mf4")]
            Source::Mf4(reader) => reader.damaged(),
            #[cfg(feature = "sqlite")]
            Source::Sqlite(_) => self.skipped,
        }
    }

    /// Reads up to `max` messages, and adds them to the end of a batch. Returns how many there
    /// were; 0 means that the file has ended.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if reading fails. What was read before that has been added to
    /// the batch, and nothing follows.
    pub fn read_batch(&mut self, batch: &mut FrameBatch, max: usize) -> Result<usize> {
        for count in 0..max {
            match self.next() {
                Some(msg) => batch.push(&msg?),
                None => return Ok(count),
            }
        }
        Ok(max)
    }

    /// How many objects of a BLF file were passed over so far because they are no CAN
    /// messages, but such as LIN messages or comments. `blf::Reader` has them.
    pub fn other_objects(&self) -> u64 {
        self.other_objects
    }
}

impl Lines {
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

impl LogReader {
    /// The next message, or `None` at the end.
    fn advance(&mut self) -> Result<Option<Message>> {
        match &mut self.source {
            Source::Text(lines) => lines.next_message(&self.name, &mut self.skipped),
            #[cfg(feature = "blf")]
            Source::Blf(reader) => {
                while let Some(object) = reader.next_object()? {
                    match object.message() {
                        Some(Ok(msg)) => return Ok(Some(msg)),
                        Some(Err(e)) => {
                            self.skipped += 1;
                            log::warn!("{}: skipped, as {}", self.name, e.message());
                        }
                        None => self.other_objects += 1,
                    }
                }
                Ok(None)
            }
            #[cfg(feature = "mf4")]
            Source::Mf4(reader) => reader.next_message(),
            #[cfg(feature = "sqlite")]
            Source::Sqlite(reader) => reader.next_message(&self.name, &mut self.skipped),
        }
    }
}

impl Lines {
    fn next_message(&mut self, name: &str, skipped: &mut u64) -> Result<Option<Message>> {
        while self
            .read_line()
            .map_err(|e| failed(name, "reading failed", e))?
        {
            // Dates may contain umlauts in any encoding. All else is ASCII.
            let line = String::from_utf8_lossy(&self.line);
            let line = line.trim_start_matches('\u{FEFF}').trim();
            if line.is_empty() {
                continue;
            }
            match self.decoder.line(line) {
                Ok(Some(msg)) => return Ok(Some(msg)),
                Ok(None) => {}
                Err(LineError::Skip(why)) => {
                    *skipped += 1;
                    log::warn!("{name}, line {}: skipped, as {why}", self.line_number);
                }
                Err(LineError::Fatal(e)) => {
                    return Err(Error::new(e.kind(), format!("{name}: {}", e.message())));
                }
            }
        }
        Ok(None)
    }
}

impl Iterator for LogReader {
    type Item = Result<Message>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        let result = self.advance().transpose();
        self.done = !matches!(result, Some(Ok(_)));
        result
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
