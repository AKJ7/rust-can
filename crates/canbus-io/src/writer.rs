//! [`LogWriter`]: writes messages to a log file.

use std::fmt;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

use canbus_core::{Channel, Error, ErrorKind, Listener, Message, Result};

use crate::Format;
use crate::reader::failed;
use crate::text::Encoder;
use crate::{asc, candump, csv, printer, trc};

/// How to write a log file.
#[derive(Debug, Clone, Default)]
pub struct WriteOptions {
    channels: Vec<(Channel, u32)>,
}

impl WriteOptions {
    /// The defaults.
    pub fn new() -> Self {
        Self::default()
    }

    /// Writes a channel as this number in formats that number their channels, which are
    /// ASC and TRC. They usually count from 1.
    #[must_use]
    pub fn channel(mut self, channel: impl Into<Channel>, number: u32) -> Self {
        self.channels.push((channel.into(), number));
        self
    }

    /// The number of a message's channel: the one that was set, or that at the end of its
    /// name plus one, or 1.
    pub(crate) fn number(&self, channel: Option<&Channel>) -> u32 {
        let Some(channel) = channel else {
            return 1;
        };
        // The last one counts.
        if let Some((_, number)) = self.channels.iter().rev().find(|(c, _)| c == channel) {
            return *number;
        }
        let index = match channel {
            Channel::Index(index) => Some(*index),
            Channel::Name(name) => {
                let digits = name.trim_end_matches(|c: char| c.is_ascii_digit()).len();
                name[digits..].parse().ok()
            }
        };
        index.map_or(1, |i: u32| i.saturating_add(1))
    }
}

/// Where the bytes go.
enum Sink {
    Plain(BufWriter<Box<dyn Write + Send>>),
    #[cfg(feature = "gz")]
    Gz(BufWriter<flate2::write::GzEncoder<File>>),
}

impl Sink {
    fn write_all(&mut self, bytes: &[u8]) -> io::Result<()> {
        match self {
            Self::Plain(w) => w.write_all(bytes),
            #[cfg(feature = "gz")]
            Self::Gz(w) => w.write_all(bytes),
        }
    }

    fn finish(&mut self) -> io::Result<()> {
        match self {
            Self::Plain(w) => w.flush(),
            #[cfg(feature = "gz")]
            Self::Gz(w) => {
                w.flush()?;
                w.get_mut().try_finish()
            }
        }
    }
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
    encoder: Box<dyn Encoder>,
    /// What messages about it call the file.
    name: String,
    text: String,
    header_written: bool,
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
        if compressed && !cfg!(feature = "gz") {
            return Err(no_gz());
        }
        let name = path.display().to_string();
        let file = File::create(path).map_err(|e| failed(&name, "can't create it", e))?;
        let sink = match compressed {
            #[cfg(feature = "gz")]
            true => Sink::Gz(BufWriter::new(flate2::write::GzEncoder::new(
                file,
                flate2::Compression::default(),
            ))),
            _ => Sink::Plain(BufWriter::new(Box::new(file))),
        };
        Ok(Self::with_name(format, sink, options, name))
    }

    /// Writes messages to anything that takes bytes. They are buffered; see [`Printer`]
    /// for showing messages as they come.
    ///
    /// [`Printer`]: crate::Printer
    pub fn new(format: Format, output: impl Write + Send + 'static, options: WriteOptions) -> Self {
        let sink = Sink::Plain(BufWriter::new(Box::new(output)));
        Self::with_name(format, sink, options, "the log".to_owned())
    }

    fn with_name(format: Format, sink: Sink, options: WriteOptions, name: String) -> Self {
        let encoder: Box<dyn Encoder> = match format {
            Format::Asc => Box::new(asc::Writer::new(options)),
            Format::Candump => Box::new(candump::Writer),
            Format::Trc => Box::new(trc::Writer::new(options)),
            Format::Csv => Box::<csv::Writer>::default(),
            Format::Printer => Box::new(printer::Writer),
        };
        Self {
            sink,
            encoder,
            name,
            text: String::new(),
            header_written: false,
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
        self.text.clear();
        let mut line = String::new();
        // The header first, as it sets what times are relative to. It is only kept if the
        // message is.
        if !self.header_written {
            let start = Some(msg.timestamp.as_nanos());
            self.encoder.header(&mut self.text, start);
        }
        self.encoder
            .message(&mut line, msg)
            .map_err(|why| Error::new(ErrorKind::Unsupported, format!("{}: {why}", self.name)))?;
        self.header_written = true;
        self.text.push_str(&line);
        self.put()
    }

    /// Writes what is in `text`.
    fn put(&mut self) -> Result<()> {
        self.sink
            .write_all(self.text.as_bytes())
            .map_err(|e| failed(&self.name, "writing failed", e))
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
        self.text.clear();
        if !self.header_written {
            self.encoder.header(&mut self.text, None);
        }
        self.encoder.footer(&mut self.text);
        self.put()?;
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
