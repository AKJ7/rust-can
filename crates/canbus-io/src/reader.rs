//! [`LogReader`]: the messages of a log file.

use std::fmt;
use std::fs::File;
use std::io::{self, BufRead, BufReader, Read, Seek as _, SeekFrom};
use std::path::{Path, PathBuf};

use canbus_core::{Error, ErrorKind, FrameBatch, Message, Result, Timestamp, TimestampSource};

use crate::text::{Decoder, LineError};
use crate::{Entry, Format};
use crate::{asc, candump, csv, pcap, trc};

/// The longest line that is read, in bytes. The longest messages take a few hundred.
const MAX_LINE: u64 = 64 * 1024;
/// How much messages may be out of order for [`LogReader::seek`] to find all, in nanoseconds.
const DISORDER: u64 = 1_000_000_000;
/// Closer than this many bytes, the place in a text file is not looked for, but read.
const CLOSE: u64 = 64 * 1024;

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
    /// Where it was opened, to start again.
    file: Option<(PathBuf, Format, bool)>,
    /// Earlier messages are passed over.
    from: Option<Timestamp>,
}

enum Source {
    Text(Lines),
    Pcap(Box<pcap::Reader>),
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
    /// Not known after a jump.
    line_number: Option<u64>,
    /// How many bytes were read.
    position: u64,
    /// The same file as `input`, if it is one that has a length.
    file: Option<File>,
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
        let mut reader = Self::open_source(path, format, compressed)?;
        reader.file = Some((path.to_owned(), format, compressed));
        Ok(reader)
    }

    fn open_source(path: &Path, format: Format, compressed: bool) -> Result<Self> {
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
        if compressed {
            return Self::with_name(format, decompress(file)?, name);
        }
        let same = file
            .metadata()
            .is_ok_and(|m| m.is_file())
            .then(|| file.try_clone().ok())
            .flatten();
        let mut reader = Self::with_name(format, file, name)?;
        #[allow(irrefutable_let_patterns)] // depends on the features
        if let Source::Text(lines) = &mut reader.source {
            lines.file = same;
        }
        Ok(reader)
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
            Format::Pcap | Format::PcapNg => {
                let reader = Box::new(pcap::Reader::new(input, name.clone())?);
                return Ok(Self::with_source(Source::Pcap(reader), name));
            }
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
            line_number: Some(0),
            position: 0,
            file: None,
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
            file: None,
            from: None,
        }
    }

    /// When the recording started, if what was read of the file so far tells. Messages'
    /// times are later than this by what the file has as their time.
    ///
    /// Always `None` for the formats whose times count from no start, which are candump, CSV,
    /// pcap, pcapng and `SQLite`.
    pub fn start(&self) -> Option<Timestamp> {
        match &self.source {
            Source::Text(lines) => Some(lines.decoder.start())
                .filter(|start| *start != 0)
                .map(|start| Timestamp::from_nanos(start, TimestampSource::Unknown)),
            Source::Pcap(_) => None,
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
    /// many messages, and other places where it is damaged; the same in MF4, pcap and pcapng
    /// files. In an
    /// `SQLite` file, how many rows.
    pub fn skipped_lines(&self) -> u64 {
        match &self.source {
            Source::Text(_) => self.skipped,
            Source::Pcap(reader) => reader.damaged(),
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

    /// The next message, also of a LIN bus, which the iterator passes over. `None` at the end.
    ///
    /// ```no_run
    /// use canbus_io::Entry;
    ///
    /// let mut log = canbus_io::read("drive.blf")?;
    /// while let Some(entry) = log.next_entry() {
    ///     match entry? {
    ///         Entry::Can(msg) => println!("{:?}", msg.frame),
    ///         Entry::Lin(msg) => println!("{:?}", msg.frame),
    ///         _ => {}
    ///     }
    /// }
    /// # Ok::<(), canbus_core::Error>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Those of the iterator.
    pub fn next_entry(&mut self) -> Option<Result<Entry>> {
        while !self.done {
            let result = self.advance().transpose();
            self.done = !matches!(result, Some(Ok(_)));
            match (&result, self.from) {
                (Some(Ok(entry)), Some(from)) if entry.timestamp() < from => {}
                _ => return result,
            }
        }
        None
    }

    /// Goes on with the first message that is not earlier than this, also backwards. Those
    /// after it that are earlier are passed over.
    ///
    /// Candump, CSV, TRC, BLF, MF4 and `SQLite` files are not read up to there, unless they
    /// are compressed as `.gz`, so this takes no longer in a large file. This relies on their
    /// order: messages that are more than a second out of it may be missing. Other formats
    /// are read from the start. If the reader was not made from a path, it can only go
    /// forwards.
    ///
    /// The counts of what was skipped start again.
    ///
    /// # Errors
    ///
    /// Those of [`LogReader::open`], and [`ErrorKind::Operation`] if reading fails.
    pub fn seek(&mut self, time: Timestamp) -> Result<()> {
        if let Some((path, format, compressed)) = self.file.clone() {
            *self = Self::open_file(&path, format, compressed)?;
            if !self.jump(time)? {
                *self = Self::open_file(&path, format, compressed)?;
            }
        }
        self.from = Some(time);
        Ok(())
    }

    /// Goes to some place before this time, but close to it. `false` if it is not better than
    /// the start, where the reader is not any more.
    fn jump(&mut self, time: Timestamp) -> Result<bool> {
        let target = time.as_nanos().saturating_sub(DISORDER);
        match &mut self.source {
            Source::Text(lines) => lines.jump(&self.name, target),
            Source::Pcap(_) => Ok(false),
            #[cfg(feature = "blf")]
            Source::Blf(reader) => {
                let Some((path, ..)) = &self.file else {
                    return Ok(false);
                };
                let near = crate::blf::Reader::open_near(path, &self.name, target)?;
                let found = near.is_some();
                if let Some(near) = near {
                    **reader = near;
                }
                Ok(found)
            }
            #[cfg(feature = "mf4")]
            Source::Mf4(reader) => reader.jump(target).map(|()| true),
            #[cfg(feature = "sqlite")]
            Source::Sqlite(reader) => reader.jump(&self.name, time).map(|()| true),
        }
    }

    /// How many objects of a BLF file, or packets of a pcap or pcapng file, were passed over
    /// so far because they are something else than messages, such as comments. `blf::Reader`
    /// has them. The iterator also counts LIN messages here, of any format.
    pub fn other_objects(&self) -> u64 {
        match &self.source {
            Source::Pcap(reader) => self.other_objects + reader.other(),
            #[allow(unreachable_patterns)] // depends on the features
            _ => self.other_objects,
        }
    }
}

impl Lines {
    /// Reads the next line, or the start of one that is too long. `false` at the end.
    fn read_line(&mut self) -> io::Result<bool> {
        self.line.clear();
        if let Some(number) = &mut self.line_number {
            *number += 1;
        }
        let mut limited = (&mut self.input).take(MAX_LINE);
        let n = limited.read_until(b'\n', &mut self.line)?;
        self.position += n as u64;
        if n as u64 == MAX_LINE && self.line.last() != Some(&b'\n') {
            self.position += self.input.skip_until(b'\n')? as u64;
        }
        Ok(n > 0)
    }
}

impl LogReader {
    /// The next message, or `None` at the end.
    fn advance(&mut self) -> Result<Option<Entry>> {
        match &mut self.source {
            Source::Text(lines) => lines.next_entry(&self.name, Some(&mut self.skipped)),
            Source::Pcap(reader) => reader.next_entry(),
            #[cfg(feature = "blf")]
            Source::Blf(reader) => {
                while let Some(object) = reader.next_object()? {
                    let entry = match object.message() {
                        Some(msg) => Some(msg.map(Entry::from)),
                        None => object.lin_message().map(|msg| msg.map(Entry::from)),
                    };
                    match entry {
                        Some(Ok(entry)) => return Ok(Some(entry)),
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
            Source::Mf4(reader) => reader.next_entry(),
            #[cfg(feature = "sqlite")]
            Source::Sqlite(reader) => {
                let msg = reader.next_message(&self.name, &mut self.skipped)?;
                Ok(msg.map(Entry::from))
            }
        }
    }
}

impl Lines {
    /// Without a count, what is malformed is passed over silently.
    fn next_entry(&mut self, name: &str, mut skipped: Option<&mut u64>) -> Result<Option<Entry>> {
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
                    if let Some(skipped) = &mut skipped {
                        **skipped += 1;
                        match self.line_number {
                            Some(line) => log::warn!("{name}, line {line}: skipped, as {why}"),
                            None => log::warn!("{name}: skipped a line, as {why}"),
                        }
                    }
                }
                Err(LineError::Fatal(e)) => {
                    return Err(Error::new(e.kind(), format!("{name}: {}", e.message())));
                }
            }
        }
        Ok(None)
    }

    /// Goes to a line that is close to the first one with a message of this time, but not
    /// after it. `false` if there is no such place after the first message.
    fn jump(&mut self, name: &str, target: u64) -> Result<bool> {
        if !self.decoder.can_jump() || self.file.is_none() {
            return Ok(false);
        }
        // What is before the first message says how to read the rest.
        let first = self.next_entry(name, None)?;
        if first.is_none_or(|first| first.timestamp().as_nanos() >= target) {
            return Ok(false);
        }
        let failed = |e| failed(name, "reading failed", e);
        let size = self
            .file
            .as_ref()
            .map_or(Ok(0), |f| f.metadata().map(|m| m.len()));
        let (mut low, mut high) = (self.position, size.map_err(failed)?);
        while high.saturating_sub(low) > CLOSE {
            let middle = low + (high - low) / 2;
            self.go_to(middle).map_err(failed)?;
            match self.next_entry(name, None)? {
                Some(entry) if entry.timestamp().as_nanos() < target => low = middle,
                _ => high = middle,
            }
        }
        self.go_to(low).map_err(failed)?;
        Ok(true)
    }

    /// Goes to the first line that starts at this position or after it.
    fn go_to(&mut self, position: u64) -> io::Result<()> {
        let Some(file) = &self.file else {
            return Ok(());
        };
        let mut file = file.try_clone()?;
        // The byte before may be the end of a line.
        file.seek(SeekFrom::Start(position.saturating_sub(1)))?;
        let mut input = BufReader::new(file);
        input.skip_until(b'\n')?;
        self.input = Box::new(input);
        self.line_number = None;
        Ok(())
    }
}

impl Iterator for LogReader {
    type Item = Result<Message>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            match self.next_entry()? {
                Ok(Entry::Can(msg)) => return Some(Ok(msg)),
                Ok(_) => self.other_objects += 1,
                Err(e) => return Some(Err(e)),
            }
        }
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
