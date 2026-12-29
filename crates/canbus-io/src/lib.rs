//! Reading and writing files of CAN messages, in the formats python-can has.
//!
//! ```
//! use canbus_core::{DataFrame, Message, Timestamp, TimestampSource, id};
//!
//! # let dir = std::env::temp_dir().join(format!("canbus-io-doc-{}", std::process::id()));
//! # std::fs::create_dir_all(&dir)?;
//! # let path = dir.join("out.log");
//! let frame = DataFrame::new(id::standard(0x123)?, &[0xDE, 0xAD])?;
//! let time = Timestamp::from_nanos(1_436_509_052_249_713_000, TimestampSource::Unknown);
//!
//! let mut log = canbus_io::create(&path)?; // the extension says the format
//! log.write(&Message::new(frame.into(), time).with_channel("can0"))?;
//! log.finish()?;
//!
//! assert_eq!(std::fs::read_to_string(&path)?, "(1436509052.249713) can0 123#DEAD R\n");
//! for msg in canbus_io::read(&path)? {
//!     assert_eq!(msg?.frame, frame.into());
//! }
//! # std::fs::remove_dir_all(&dir)?;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! | [`Format`] | Extension | |
//! | --- | --- | --- |
//! | [`Asc`](Format::Asc) | `.asc` | Vector's text format (`CANoe`, `CANalyzer`) |
//! | [`Candump`](Format::Candump) | `.log` | what `candump -l` writes |
//! | [`Blf`](Format::Blf) | `.blf` | Vector's binary format; see [`blf`] for its other objects |
//! | [`Trc`](Format::Trc) | `.trc` | PEAK's format: reads 1.0, 1.1, 1.3, 2.0 and 2.1, writes 2.1 |
//! | [`Csv`](Format::Csv) | `.csv` | python-can's columns |
//! | [`Mf4`](Format::Mf4) | `.mf4` | ASAM MDF 4: only the frames in it, no decoded signals |
//! | [`Sqlite`](Format::Sqlite) | `.db` | python-can's `SQLite` table |
//! | [`Printer`](Format::Printer) | `.txt` | python-can's human-readable lines; writing only |
//!
//! Any of them can be compressed, with `.gz` after the extension (feature `gz`, on by
//! default), except that BLF and MF4 are compressed already and only read this way, and
//! `SQLite` files not at all. BLF is the feature `blf`, also on by default. MF4 is the
//! feature `mf4` and `SQLite`, which is compiled in, the feature `sqlite`.
//!
//! # What the formats keep
//!
//! - **Timestamps** are written in microseconds. BLF, MF4 and `CSV` keep all digits. In MF4
//!   files times never decrease: a message that is earlier than the one before gets its time. A file that
//!   doesn't say when it starts gives times since its start. ASC files have the local
//!   time of the computer that wrote them, and it is read as local time here.
//! - **Channels:** ASC, BLF and TRC number channels from 1, and [`Channel::Index`] counts from
//!   0, so channel 1 of a file is `Index(0)`. A named channel is written as the number it
//!   ends in, plus one: `can0` is 1. [`WriteOptions::channel`] chooses other numbers. MF4
//!   files have the numbers as they are, which is what python-can does. CSV and `SQLite` have
//!   no channels.
//! - **CAN FD:** CSV and `SQLite` have no column for it. Frames of up to 8 bytes become classic ones, and
//!   longer ones lose their flags.
//! - **Error frames:** candump logs keep the details, ASC and CSV only that there was one, as BLF does here,
//!   and TRC files here have none.
//!   MF4 files have the kind of bus error, and `SQLite` files keep nothing but that there was one.
//! - **CAN XL:** only candump logs hold these frames. They can also be printed.
//! - **LIN:** only BLF files, with [`LogWriter::write_lin`] and
//!   [`blf::Object::lin_message`]. [`read`] passes over LIN messages.
//!
//! # Listening
//!
//! [`LogWriter`] and [`Printer`] are [`Listener`]s, so a `canbus::Notifier` can record a
//! bus with them. [`RotatingWriter`] starts a new file now and then.
//!
//! # Replaying
//!
//! [`Pacer`] says when to send each message of a log.
//!
//! [`Channel::Index`]: canbus_core::Channel::Index
//! [`Listener`]: canbus_core::Listener

#![cfg_attr(docsrs, feature(doc_cfg))]
#![forbid(unsafe_code)]

mod asc;
#[cfg(feature = "blf")]
pub mod blf;
mod candump;
mod csv;
#[cfg(feature = "mf4")]
mod mf4;
mod pacer;
mod printer;
mod reader;
mod rotating;
#[cfg(feature = "sqlite")]
mod sqlite;
mod text;
mod trc;
mod writer;

use std::path::Path;

use canbus_core::{Error, ErrorKind, Result};

pub use candump::parse_frame;
pub use pacer::Pacer;
pub use printer::{Printer, display};
pub use reader::LogReader;
pub use rotating::RotatingWriter;
pub use writer::{LogWriter, WriteOptions};

/// A format of log files.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Format {
    /// Vector's text format.
    Asc,
    /// Vector's binary format.
    Blf,
    /// What `candump -l` writes.
    Candump,
    /// PEAK's trace files.
    Trc,
    /// python-can's comma-separated values.
    Csv,
    /// The frames in ASAM MDF 4 files.
    Mf4,
    /// python-can's `SQLite` database, with the table `messages`.
    Sqlite,
    /// python-can's human-readable lines. Can't be read.
    Printer,
}

impl Format {
    /// The format that a file's extension stands for, and whether it is compressed.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if the extension is of no known format.
    pub fn from_path(path: impl AsRef<Path>) -> Result<(Self, bool)> {
        let path = path.as_ref();
        let extension = |path: &Path| {
            let extension = path.extension().unwrap_or_default();
            extension.to_string_lossy().to_ascii_lowercase()
        };
        let compressed = extension(path) == "gz";
        let name = if compressed {
            extension(Path::new(path.file_stem().unwrap_or_default()))
        } else {
            extension(path)
        };
        let format = match name.as_str() {
            "asc" => Self::Asc,
            "blf" => Self::Blf,
            "log" => Self::Candump,
            "trc" => Self::Trc,
            "csv" => Self::Csv,
            "mf4" => Self::Mf4,
            "db" => Self::Sqlite,
            "txt" => Self::Printer,
            _ => {
                return Err(Error::new(
                    ErrorKind::InvalidInput,
                    format!(
                        "{}: the extension must be asc, blf, log, trc, csv, mf4, db or txt, or \
                         one of them and gz",
                        path.display()
                    ),
                ));
            }
        };
        Ok((format, compressed))
    }
}

fn is_gz(path: &Path) -> bool {
    path.extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("gz"))
}

/// Opens a log file to read its messages. The extension says the format.
///
/// # Errors
///
/// Those of [`Format::from_path`], [`ErrorKind::Unsupported`] for a format that can't be
/// read, and [`ErrorKind::Operation`] if the file can't be opened.
pub fn read(path: impl AsRef<Path>) -> Result<LogReader> {
    LogReader::open(path)
}

/// Creates a log file, replacing one that exists. The extension says the format.
///
/// # Errors
///
/// Those of [`Format::from_path`], and [`ErrorKind::Operation`] if the file can't be
/// created.
pub fn create(path: impl AsRef<Path>) -> Result<LogWriter> {
    LogWriter::create(path, WriteOptions::new())
}

/// What [`convert`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Converted {
    /// How many messages were written.
    pub messages: u64,
    /// How many messages the new format can't hold.
    pub left_out: u64,
    /// How many lines of the input were not understood, or places in a BLF file.
    pub skipped_lines: u64,
}

/// Converts a log file to another format, which the extensions say.
///
/// # Errors
///
/// Those of [`read`] and [`create`], [`ErrorKind::InvalidInput`] if both paths are the
/// same file, and [`ErrorKind::Operation`] if reading or writing fails.
pub fn convert(from: impl AsRef<Path>, to: impl AsRef<Path>) -> Result<Converted> {
    convert_with(from, to, WriteOptions::new())
}

/// Converts a log file as [`convert`] does, with options for the new file.
///
/// # Errors
///
/// Those of [`convert`].
pub fn convert_with(
    from: impl AsRef<Path>,
    to: impl AsRef<Path>,
    options: WriteOptions,
) -> Result<Converted> {
    let (from, to) = (from.as_ref(), to.as_ref());
    let mut input = read(from)?;
    // Creating the output would empty the input.
    if let (Ok(a), Ok(b)) = (from.canonicalize(), to.canonicalize()) {
        if a == b {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                format!("can't convert {} to itself", from.display()),
            ));
        }
    }
    let mut output = LogWriter::create(to, options)?;
    let (mut messages, mut left_out) = (0, 0);
    for msg in &mut input {
        match output.write(&msg?) {
            Ok(()) => messages += 1,
            Err(e) if e.kind() == ErrorKind::Unsupported => left_out += 1,
            Err(e) => return Err(e),
        }
    }
    output.finish()?;
    Ok(Converted {
        messages,
        left_out,
        skipped_lines: input.skipped_lines(),
    })
}
