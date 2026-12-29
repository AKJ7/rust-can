//! [`LogWriter`]: writes messages to a log file.

use std::fmt;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

use canbus_core::lin::LinMessage;
use canbus_core::{Channel, Error, ErrorKind, Listener, Message, Result};

use crate::Format;
use crate::reader::failed;
use crate::text::Encoder;
use crate::{asc, candump, csv, printer, trc};

/// How to write a log file.
#[derive(Debug, Clone, Default)]
pub struct WriteOptions {
    channels: Vec<(Channel, u32)>,
    level: Option<u32>,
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
        use io::{Seek as _, SeekFrom};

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

    fn create_file(
        path: &Path,
        format: Format,
        compressed: bool,
        options: WriteOptions,
    ) -> Result<Self> {
        if compressed && !cfg!(feature = "gz") {
            return Err(no_gz());
        }
        // Before a file that exists is replaced.
        check_format(format)?;
        if compressed && matches!(format, Format::Blf | Format::Mf4 | Format::Sqlite) {
            return Err(Error::new(
                ErrorKind::Unsupported,
                format!("{format:?} files can't be written as .gz"),
            ));
        }
        let name = path.display().to_string();
        #[cfg(feature = "sqlite")]
        if format == Format::Sqlite {
            let writer = Box::new(crate::sqlite::Writer::create(path, &name)?);
            return Ok(Self::with_body(Body::Sqlite(writer), Sink::Nothing, name));
        }
        let file = File::create(path).map_err(|e| failed(&name, "can't create it", e))?;
        let sink = match compressed {
            #[cfg(feature = "gz")]
            true => Sink::Gz(BufWriter::new(flate2::write::GzEncoder::new(
                file,
                options.level(),
            ))),
            _ => Sink::File(BufWriter::new(file)),
        };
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

    /// Writes a LIN message. Only BLF files can hold them, along with CAN messages.
    ///
    /// # Errors
    ///
    /// Those of [`LogWriter::write`].
    pub fn write_lin(&mut self, msg: &LinMessage) -> Result<()> {
        let result = match &mut self.body {
            #[cfg(feature = "blf")]
            Body::Blf(writer) => writer.lin_message(&mut self.out, msg),
            #[allow(unreachable_patterns)] // depends on the features
            _ => Err("only BLF files hold LIN messages"),
        };
        // Not used without BLF.
        let _ = msg;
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
            Body::Text { .. } => self.written,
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
