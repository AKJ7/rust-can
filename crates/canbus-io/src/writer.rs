//! [`LogWriter`]: writes messages to a log file.

use std::fmt;
use std::fs::File;
use std::io::{self, BufWriter, Read as _, Seek as _, SeekFrom, Write};
use std::path::Path;

use canbus_core::lin::LinMessage;
use canbus_core::{Channel, Error, ErrorKind, Listener, Message, Result, Timestamp};

use crate::reader::failed;
use crate::text::Encoder;
#[cfg(feature = "sqlite")]
use crate::text::NO_LIN;
use crate::{Entry, Format, TrcVersion};
use crate::{asc, candump, csv, pcap, printer, trc};

/// How to write a log file.
#[derive(Debug, Clone, Default)]
pub struct WriteOptions {
    channels: Vec<(Channel, u32)>,
    level: Option<u32>,
    pub(crate) trc_version: TrcVersion,
}

impl WriteOptions {
    /// The defaults.
    pub fn new() -> Self {
        Self::default()
    }

    /// How much to compress BLF, MF4 and `.gz` files, from 0 (not at all) to 9 (slowly). The
    /// default is 6.
    #[must_use]
    pub fn compression(mut self, level: u32) -> Self {
        self.level = Some(level.min(9));
        self
    }

    /// The version of TRC files. The default is 2.1.
    #[must_use]
    pub fn trc_version(mut self, version: TrcVersion) -> Self {
        self.trc_version = version;
        self
    }

    #[cfg(any(feature = "gz", feature = "blf", feature = "mf4"))]
    pub(crate) fn level(&self) -> flate2::Compression {
        self.level
            .map_or_else(Default::default, flate2::Compression::new)
    }

    /// Writes a channel as this number in formats that number their channels, which are
    /// ASC, BLF, MF4 and TRC. They usually count from 1, but MF4 files from 0 here.
    #[must_use]
    pub fn channel(mut self, channel: impl Into<Channel>, number: u32) -> Self {
        self.channels.push((channel.into(), number));
        self
    }

    /// The number of a message's channel: the one that was set, or that at the end of its
    /// name plus one, or 1.
    pub(crate) fn number(&self, channel: Option<&Channel>) -> u32 {
        self.chosen(channel)
            .unwrap_or_else(|| index(channel).saturating_add(1))
    }

    /// The number of a message's channel in a format that counts from 0.
    #[cfg(feature = "mf4")]
    pub(crate) fn index(&self, channel: Option<&Channel>) -> u8 {
        let number = self.chosen(channel).unwrap_or_else(|| index(channel));
        u8::try_from(number).unwrap_or(u8::MAX)
    }

    fn chosen(&self, channel: Option<&Channel>) -> Option<u32> {
        // The last one counts.
        let mut channels = self.channels.iter().rev();
        let (_, number) = channels.find(|(c, _)| Some(c) == channel)?;
        Some(*number)
    }
}

/// The number at the end of a channel's name, or 0.
fn index(channel: Option<&Channel>) -> u32 {
    match channel {
        None => 0,
        Some(Channel::Index(index)) => *index,
        Some(Channel::Name(name)) => {
            let digits = name.trim_end_matches(|c: char| c.is_ascii_digit()).len();
            name[digits..].parse().unwrap_or(0)
        }
    }
}

/// Where the bytes go.
enum Sink {
    /// Nowhere, as SQLite writes the file.
    #[cfg(feature = "sqlite")]
    Nothing,
    File(BufWriter<File>),
    Plain(BufWriter<Box<dyn Write + Send>>),
    #[cfg(feature = "gz")]
    Gz(BufWriter<flate2::write::GzEncoder<File>>),
}

impl Sink {
    fn write_all(&mut self, bytes: &[u8]) -> io::Result<()> {
        match self {
            #[cfg(feature = "sqlite")]
            Self::Nothing => Ok(()),
            Self::File(w) => w.write_all(bytes),
            Self::Plain(w) => w.write_all(bytes),
            #[cfg(feature = "gz")]
            Self::Gz(w) => w.write_all(bytes),
        }
    }

    fn finish(&mut self) -> io::Result<()> {
        match self {
            #[cfg(feature = "sqlite")]
            Self::Nothing => Ok(()),
            Self::File(w) => w.flush(),
            Self::Plain(w) => w.flush(),
            #[cfg(feature = "gz")]
            Self::Gz(w) => {
                w.flush()?;
                w.get_mut().try_finish()
            }
        }
    }

    /// Replaces the start of the output, if it is a file.
    #[cfg(any(feature = "blf", feature = "mf4"))]
    fn replace_start(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.replace(0, bytes)
    }

    /// Replaces a part of the output, if it is a file.
    #[cfg(any(feature = "blf", feature = "mf4"))]
    fn replace(&mut self, at: u64, bytes: &[u8]) -> io::Result<()> {
        if let Self::File(w) = self {
            w.seek(SeekFrom::Start(at))?;
            w.write_all(bytes)?;
            w.seek(SeekFrom::End(0))?;
        }
        Ok(())
    }
}

/// What turns messages into bytes.
enum Body {
    Text {
        encoder: Box<dyn Encoder>,
        header_written: bool,
    },
    Pcap(pcap::Writer),
    #[cfg(feature = "blf")]
    Blf(Box<crate::blf::Writer>),
    #[cfg(feature = "mf4")]
    Mf4(Box<crate::mf4::Writer>),
    #[cfg(feature = "sqlite")]
    Sqlite(Box<crate::sqlite::Writer>),
}

/// Writes messages to a log file.
///
/// Call [`LogWriter::finish`] at the end, which reports errors. Dropping the writer
/// finishes the file too, but can only log them.
///
/// As a [`Listener`], it leaves out messages that the format can't hold, and after an
/// error stops writing and returns the error from [`Listener::stop`].
pub struct LogWriter {
    sink: Sink,
    body: Body,
    /// What messages about it call the file.
    name: String,
    /// What is written next.
    out: Vec<u8>,
    written: u64,
    finished: bool,
    left_out: u64,
    /// While listening, there is nobody to return it to.
    error: Option<Error>,
}

impl fmt::Debug for LogWriter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LogWriter")
            .field("name", &self.name)
            .field("finished", &self.finished)
            .field("left_out", &self.left_out)
            .finish_non_exhaustive()
    }
}

impl LogWriter {
    /// Creates a file, replacing one that exists. The extension says the format.
    ///
    /// # Errors
    ///
    /// Those of [`create`](crate::create).
    pub fn create(path: impl AsRef<Path>, options: WriteOptions) -> Result<Self> {
        let path = path.as_ref();
        let (format, compressed) = Format::from_path(path)?;
        Self::create_file(path, format, compressed, options)
    }

    /// Creates a file of this format, whatever its extension, replacing one that exists. It
    /// is compressed if the extension is `gz`.
    ///
    /// # Errors
    ///
    /// Those of [`create`](crate::create).
    pub fn create_as(
        path: impl AsRef<Path>,
        format: Format,
        options: WriteOptions,
    ) -> Result<Self> {
        let path = path.as_ref();
        Self::create_file(path, format, crate::is_gz(path), options)
    }

    /// Goes on with a file, or creates it if it doesn't exist or is empty. The extension says
    /// the format, which can be candump, CSV, the printer's, BLF or `SQLite`.
    ///
    /// Messages in a BLF file have times since its start, so earlier ones get the time of
    /// the start.
    ///
    /// # Errors
    ///
    /// Those of [`create`](crate::create), [`ErrorKind::Unsupported`] for other formats, and
    /// [`ErrorKind::InvalidInput`] if the file is no BLF file although its extension says so.
    pub fn append(path: impl AsRef<Path>, options: WriteOptions) -> Result<Self> {
        let path = path.as_ref();
        let (format, compressed) = Format::from_path(path)?;
        Self::append_file(path, format, compressed, options)
    }

    /// Goes on with a file of this format, whatever its extension. It is compressed if the
    /// extension is `gz`.
    ///
    /// # Errors
    ///
    /// Those of [`LogWriter::append`].
    pub fn append_as(
        path: impl AsRef<Path>,
        format: Format,
        options: WriteOptions,
    ) -> Result<Self> {
        let path = path.as_ref();
        Self::append_file(path, format, crate::is_gz(path), options)
    }

    fn append_file(
        path: &Path,
        format: Format,
        compressed: bool,
        options: WriteOptions,
    ) -> Result<Self> {
        check_file(format, compressed)?;
        #[cfg(feature = "sqlite")]
        if format == Format::Sqlite {
            let name = path.display().to_string();
            let writer = Box::new(crate::sqlite::Writer::open(path, &name)?);
            return Ok(Self::with_body(Body::Sqlite(writer), Sink::Nothing, name));
        }
        if !matches!(
            format,
            Format::Candump | Format::Csv | Format::Printer | Format::Blf
        ) {
            return Err(Error::new(
                ErrorKind::Unsupported,
                format!(
                    "{format:?} files can't be continued, only candump, CSV, text, BLF and SQLite"
                ),
            ));
        }
        let size = std::fs::metadata(path).map_or(0, |m| m.len());
        if size == 0 {
            return Self::create_file(path, format, compressed, options);
        }
        let name = path.display().to_string();
        let failed = |e| failed(&name, "can't continue it", e);
        // Not in the append mode of the system, which can't replace a header.
        let mut file = File::options()
            .read(true)
            .write(true)
            .open(path)
            .map_err(failed)?;
        #[cfg(feature = "blf")]
        if format == Format::Blf {
            let writer = continue_blf(&mut file, size, options).map_err(failed)?;
            let writer = writer.ok_or_else(|| {
                Error::new(
                    ErrorKind::InvalidInput,
                    format!("{name}: can't continue it, as its header is not that of a BLF file"),
                )
            })?;
            let sink = Sink::File(BufWriter::new(file));
            let mut writer = Self::with_body(Body::Blf(Box::new(writer)), sink, name);
            writer.written = size;
            return Ok(writer);
        }
        let mut last = *b"\n";
        if !compressed {
            file.seek(SeekFrom::End(-1)).map_err(failed)?;
            file.read_exact(&mut last).map_err(failed)?;
        }
        file.seek(SeekFrom::End(0)).map_err(failed)?;
        let sink = Self::file_sink(file, compressed, &options);
        let mut writer = Self::with_name(format, sink, options, name)?;
        #[allow(irrefutable_let_patterns)] // depends on the features
        if let Body::Text { header_written, .. } = &mut writer.body {
            *header_written = true;
        }
        if last != *b"\n" {
            // The last line is not complete. The next one is not to be a part of it.
            writer.out.push(b'\n');
        }
        writer.written = size;
        Ok(writer)
    }

    fn file_sink(file: File, compressed: bool, options: &WriteOptions) -> Sink {
        #[cfg(feature = "gz")]
        if compressed {
            let encoder = flate2::write::GzEncoder::new(file, options.level());
            return Sink::Gz(BufWriter::new(encoder));
        }
        // Not used without gz.
        let _ = (compressed, options);
        Sink::File(BufWriter::new(file))
    }

    fn create_file(
        path: &Path,
        format: Format,
        compressed: bool,
        options: WriteOptions,
    ) -> Result<Self> {
        // Before a file that exists is replaced.
        check_file(format, compressed)?;
        let name = path.display().to_string();
        #[cfg(feature = "sqlite")]
        if format == Format::Sqlite {
            let writer = Box::new(crate::sqlite::Writer::create(path, &name)?);
            return Ok(Self::with_body(Body::Sqlite(writer), Sink::Nothing, name));
        }
        let file = File::create(path).map_err(|e| failed(&name, "can't create it", e))?;
        let sink = Self::file_sink(file, compressed, &options);
        Self::with_name(format, sink, options, name)
    }

    /// Writes messages to anything that takes bytes. They are buffered; see [`Printer`]
    /// for showing messages as they come.
    ///
    /// The header of a BLF file is only complete at the end, and can't be changed here. It
    /// has the start time, but no end time or number of objects, which readers can do
    /// without. An MF4 file stays marked as unfinished, which readers of such files
    /// understand.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`] for a format without its feature, and for `SQLite`, which
    /// needs a file.
    ///
    /// [`Printer`]: crate::Printer
    pub fn new(
        format: Format,
        output: impl Write + Send + 'static,
        options: WriteOptions,
    ) -> Result<Self> {
        let sink = Sink::Plain(BufWriter::new(Box::new(output)));
        Self::with_name(format, sink, options, "the log".to_owned())
    }

    fn with_name(format: Format, sink: Sink, options: WriteOptions, name: String) -> Result<Self> {
        check_format(format)?;
        let encoder: Box<dyn Encoder> = match format {
            Format::Asc => Box::new(asc::Writer::new(options)),
            Format::Candump => Box::new(candump::Writer),
            Format::Trc => Box::new(trc::Writer::new(options)),
            Format::Csv => Box::<csv::Writer>::default(),
            Format::Printer => Box::new(printer::Writer),
            Format::Pcap | Format::PcapNg => {
                let writer = pcap::Writer::new(format == Format::PcapNg);
                return Ok(Self::with_body(Body::Pcap(writer), sink, name));
            }
            #[cfg(feature = "blf")]
            Format::Blf => {
                let writer = Box::new(crate::blf::Writer::new(options));
                return Ok(Self::with_body(Body::Blf(writer), sink, name));
            }
            #[cfg(feature = "mf4")]
            Format::Mf4 => {
                let writer = Box::new(crate::mf4::Writer::new(
                    options,
                    matches!(sink, Sink::File(_)),
                ));
                return Ok(Self::with_body(Body::Mf4(writer), sink, name));
            }
            // Those without their feature were refused already.
            #[allow(unreachable_patterns)]
            Format::Blf | Format::Mf4 | Format::Sqlite => return Err(needs_file()),
        };
        let body = Body::Text {
            encoder,
            header_written: false,
        };
        Ok(Self::with_body(body, sink, name))
    }

    fn with_body(body: Body, sink: Sink, name: String) -> Self {
        Self {
            sink,
            body,
            name,
            out: Vec::new(),
            written: 0,
            finished: false,
            left_out: 0,
            error: None,
        }
    }

    /// Writes a message.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`] if the format can't hold this message, after which
    /// others can still be written, and [`ErrorKind::Operation`] if writing fails.
    pub fn write(&mut self, msg: &Message) -> Result<()> {
        let result = match &mut self.body {
            Body::Text {
                encoder,
                header_written,
            } => {
                // The header first, as it sets what times are relative to. It is only kept
                // if the message is.
                let mut text = String::new();
                if !*header_written {
                    encoder.header(&mut text, Some(msg.timestamp.as_nanos()));
                }
                encoder.message(&mut text, msg).map(|()| {
                    *header_written = true;
                    self.out.extend_from_slice(text.as_bytes());
                })
            }
            Body::Pcap(writer) => writer.message(&mut self.out, msg),
            #[cfg(feature = "blf")]
            Body::Blf(writer) => writer.message(&mut self.out, msg),
            #[cfg(feature = "mf4")]
            Body::Mf4(writer) => writer.message(&mut self.out, msg),
            #[cfg(feature = "sqlite")]
            Body::Sqlite(writer) => match writer.message(msg) {
                Ok(done) => done,
                Err(e) => return Err(crate::sqlite::failed(&self.name, "writing failed", e)),
            },
        };
        self.put_result(result)
    }

    /// Writes a message of either kind.
    ///
    /// # Errors
    ///
    /// Those of [`LogWriter::write`].
    pub fn write_entry(&mut self, entry: &Entry) -> Result<()> {
        match entry {
            Entry::Can(msg) => self.write(msg),
            Entry::Lin(msg) => self.write_lin(msg),
        }
    }

    /// Writes a LIN message. ASC, BLF, MF4 and pcapng files can hold them, along with CAN
    /// messages, and a pcap file either those or CAN messages. What is kept of errors differs;
    /// see [the crate](crate#what-the-formats-keep).
    ///
    /// # Errors
    ///
    /// Those of [`LogWriter::write`].
    pub fn write_lin(&mut self, msg: &LinMessage) -> Result<()> {
        let result = match &mut self.body {
            Body::Text {
                encoder,
                header_written,
            } => {
                let mut text = String::new();
                if !*header_written {
                    encoder.header(&mut text, Some(msg.timestamp.as_nanos()));
                }
                encoder.lin_message(&mut text, msg).map(|()| {
                    *header_written = true;
                    self.out.extend_from_slice(text.as_bytes());
                })
            }
            Body::Pcap(writer) => writer.lin_message(&mut self.out, msg),
            #[cfg(feature = "blf")]
            Body::Blf(writer) => writer.lin_message(&mut self.out, msg),
            #[cfg(feature = "mf4")]
            Body::Mf4(writer) => writer.lin_message(&mut self.out, msg),
            #[cfg(feature = "sqlite")]
            Body::Sqlite(_) => Err(NO_LIN),
        };
        self.put_result(result)
    }

    /// Writes text that is no message, such as what the user did. ASC files have it as a
    /// line, and BLF files as a marker, in UTF-8. Text that looks like a message is read as
    /// one from an ASC file.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`] for other formats, and [`ErrorKind::Operation`] if writing
    /// fails.
    pub fn write_event(&mut self, text: &str, time: Timestamp) -> Result<()> {
        let result = match &mut self.body {
            Body::Text {
                encoder,
                header_written,
            } => {
                let mut line = String::new();
                if !*header_written {
                    encoder.header(&mut line, Some(time.as_nanos()));
                }
                encoder.event(&mut line, time.as_nanos(), text).map(|()| {
                    *header_written = true;
                    self.out.extend_from_slice(line.as_bytes());
                })
            }
            #[cfg(feature = "blf")]
            Body::Blf(writer) => {
                writer.event(&mut self.out, time, text);
                Ok(())
            }
            #[allow(unreachable_patterns)] // depends on the features
            _ => Err("only ASC and BLF files hold events"),
        };
        self.put_result(result)
    }

    fn put_result(&mut self, result: Result<(), &'static str>) -> Result<()> {
        result
            .map_err(|why| Error::new(ErrorKind::Unsupported, format!("{}: {why}", self.name)))?;
        self.put()
    }

    /// Writes what is in `out`.
    fn put(&mut self) -> Result<()> {
        let result = self.sink.write_all(&self.out);
        self.written += self.out.len() as u64;
        self.out.clear();
        #[cfg(feature = "mf4")]
        let result = result.and_then(|()| match &mut self.body {
            Body::Mf4(writer) => match writer.take_change() {
                Some((at, link)) => self.sink.replace(at, &link.to_le_bytes()),
                None => Ok(()),
            },
            _ => Ok(()),
        });
        result.map_err(|e| failed(&self.name, "writing failed", e))
    }

    /// Writes what is in `out`, and then the start of the file again.
    #[cfg(any(feature = "blf", feature = "mf4"))]
    fn put_with_start(&mut self, start: &[u8]) -> Result<()> {
        self.put()?;
        self.sink
            .replace_start(start)
            .map_err(|e| failed(&self.name, "writing failed", e))
    }

    /// About how large the file is so far, in bytes. For a `.gz` file, before compression.
    pub fn size(&self) -> u64 {
        match &self.body {
            Body::Text { .. } | Body::Pcap(_) => self.written,
            #[cfg(feature = "blf")]
            Body::Blf(writer) => self.written + writer.pending() as u64,
            #[cfg(feature = "mf4")]
            Body::Mf4(writer) => self.written + writer.pending() as u64,
            #[cfg(feature = "sqlite")]
            Body::Sqlite(writer) => writer.size(),
        }
    }

    /// How many messages were left out while listening, because the format can't hold
    /// them.
    pub fn left_out(&self) -> u64 {
        self.left_out
    }

    /// Completes the file.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if writing fails.
    pub fn finish(mut self) -> Result<()> {
        self.close()
    }

    fn close(&mut self) -> Result<()> {
        if std::mem::replace(&mut self.finished, true) {
            return Ok(());
        }
        let result = match &mut self.body {
            Body::Text {
                encoder,
                header_written,
            } => {
                let mut text = String::new();
                if !*header_written {
                    encoder.header(&mut text, None);
                }
                encoder.footer(&mut text);
                self.out.extend_from_slice(text.as_bytes());
                self.put()
            }
            Body::Pcap(writer) => {
                writer.finish(&mut self.out);
                self.put()
            }
            #[cfg(feature = "blf")]
            Body::Blf(writer) => {
                let header = writer.finish(&mut self.out);
                self.put_with_start(&header)
            }
            #[cfg(feature = "mf4")]
            Body::Mf4(writer) => {
                let header = writer.finish(&mut self.out);
                self.put_with_start(&header)
            }
            #[cfg(feature = "sqlite")]
            Body::Sqlite(writer) => writer
                .finish()
                .map_err(|e| crate::sqlite::failed(&self.name, "writing failed", e)),
        };
        result?;
        self.sink
            .finish()
            .map_err(|e| failed(&self.name, "writing failed", e))
    }
}

impl Drop for LogWriter {
    fn drop(&mut self) {
        if let Err(e) = self.close() {
            log::error!("{e}");
        }
    }
}

impl Listener for LogWriter {
    fn on_message(&mut self, msg: &Message) {
        if self.error.is_some() || self.finished {
            return;
        }
        match self.write(msg) {
            Ok(()) => {}
            Err(e) if e.kind() == ErrorKind::Unsupported => {
                if self.left_out == 0 {
                    log::warn!("left out a message: {e}");
                }
                self.left_out += 1;
            }
            Err(e) => {
                log::error!("{e}");
                self.error = Some(e);
            }
        }
    }

    fn stop(&mut self) -> Result<()> {
        let closed = self.close();
        match self.error.take() {
            Some(e) => Err(e),
            None => closed,
        }
    }
}

/// The error for compressed files without the feature.
pub(crate) fn no_gz() -> Error {
    Error::new(
        ErrorKind::Unsupported,
        "compressed files need the `gz` feature of rust-can-io",
    )
}

/// Refuses a file that can't be written.
pub(crate) fn check_file(format: Format, compressed: bool) -> Result<()> {
    if compressed && !cfg!(feature = "gz") {
        return Err(no_gz());
    }
    check_format(format)?;
    if compressed && matches!(format, Format::Blf | Format::Mf4 | Format::Sqlite) {
        return Err(Error::new(
            ErrorKind::Unsupported,
            format!("{format:?} files can't be written as .gz"),
        ));
    }
    Ok(())
}

/// A writer for the end of this file, which is at its end then. `None` if it is no BLF file.
#[cfg(feature = "blf")]
fn continue_blf(
    file: &mut File,
    size: u64,
    options: WriteOptions,
) -> io::Result<Option<crate::blf::Writer>> {
    let mut header = [0; 144];
    if size < header.len() as u64 {
        return Ok(None);
    }
    file.read_exact(&mut header)?;
    file.seek(SeekFrom::End(0))?;
    Ok(crate::blf::Writer::append(options, &header, size))
}

/// Refuses a format whose feature is not there.
pub(crate) fn check_format(format: Format) -> Result<()> {
    let (there, feature) = match format {
        Format::Blf => (cfg!(feature = "blf"), "blf"),
        Format::Mf4 => (cfg!(feature = "mf4"), "mf4"),
        Format::Sqlite => (cfg!(feature = "sqlite"), "sqlite"),
        _ => return Ok(()),
    };
    if there {
        return Ok(());
    }
    Err(Error::new(
        ErrorKind::Unsupported,
        format!("{format:?} files need the `{feature}` feature of rust-can-io"),
    ))
}

/// The error for `SQLite` without a file.
pub(crate) fn needs_file() -> Error {
    Error::new(
        ErrorKind::Unsupported,
        "SQLite only reads and writes files by their path, and not as .gz",
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channels_have_numbers() {
        let options = WriteOptions::new().channel("left", 7).channel("can3", 1);
        let number = |c: &str| options.number(Some(&c.into()));
        assert_eq!(options.number(None), 1);
        assert_eq!(options.number(Some(&Channel::Index(0))), 1);
        assert_eq!(options.number(Some(&Channel::Index(u32::MAX))), u32::MAX);
        assert_eq!(number("can0"), 1);
        assert_eq!(number("PCAN_USBBUS2"), 3);
        assert_eq!(number("right"), 1);
        assert_eq!(number("left"), 7);
        assert_eq!(number("can3"), 1);
        assert_eq!(number("x99999999999"), 1);
    }
}
