//! [`Format`] and [`LoadOptions`]: how to read a file.

use std::borrow::Cow;
use std::fs;
use std::path::Path;

use encoding_rs::{Encoding, UTF_8, WINDOWS_1252};

use crate::database::Database;
use crate::error::{DbError, Report, Result};
use crate::{arxml, dbc, dbf, kcd, ldf, sym};

/// The formats of files.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Format {
    /// Vector's, which most tools know.
    Dbc,
    /// AUTOSAR's system descriptions, of the versions 3 and 4. Only what is about CAN is read.
    Arxml,
    /// Kayak's.
    Kcd,
    /// PEAK's symbol files, from version 6.0 on.
    Sym,
    /// BUSMASTER's.
    Dbf,
    /// Descriptions of LIN networks: see [`Ldf`](crate::Ldf), which has all that is in them.
    ///
    /// The messages have the identifiers of LIN, from 0 to 63. A signal with several scales is
    /// not scaled at all, and one that is an array of bytes is a number whose highest byte is
    /// the first.
    Ldf,
}

impl Format {
    /// The format that an extension stands for.
    pub fn from_path(path: impl AsRef<Path>) -> Option<Self> {
        let extension = path.as_ref().extension()?.to_str()?;
        Some(match extension.to_ascii_lowercase().as_str() {
            "dbc" => Self::Dbc,
            "arxml" => Self::Arxml,
            "kcd" => Self::Kcd,
            "sym" => Self::Sym,
            "dbf" => Self::Dbf,
            "ldf" => Self::Ldf,
            _ => return None,
        })
    }
}

/// How to read a file, for those that are not as they should be.
///
/// ```no_run
/// use canbus_db::LoadOptions;
///
/// let db = LoadOptions::new().with_lenient(true).open("old.dbc")?;
/// for problem in db.warnings() {
///     eprintln!("{problem}");
/// }
/// # Ok::<(), canbus_db::DbError>(())
/// ```
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct LoadOptions {
    /// Leave out what has a mistake, and go on. [`Database::warnings`] says what it was.
    pub lenient: bool,
    /// The format, if the extension doesn't say it.
    pub format: Option<Format>,
    /// The encoding of the text, such as `gb18030` or `shift_jis`, by the names that web
    /// pages use. Without it, a byte order mark or the head of an XML file says so. Others
    /// are UTF-8 if they can be, and else Windows-1252.
    pub encoding: Option<String>,
    /// Take all messages with extended identifiers for J1939, for files that don't say so.
    pub j1939: bool,
}

impl LoadOptions {
    /// The first mistake is an error, and the file says the rest.
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets [`LoadOptions::lenient`].
    #[must_use]
    pub fn with_lenient(mut self, lenient: bool) -> Self {
        self.lenient = lenient;
        self
    }

    /// Sets [`LoadOptions::format`].
    #[must_use]
    pub fn with_format(mut self, format: Format) -> Self {
        self.format = Some(format);
        self
    }

    /// Sets [`LoadOptions::encoding`].
    #[must_use]
    pub fn with_encoding(mut self, encoding: impl Into<String>) -> Self {
        self.encoding = Some(encoding.into());
        self
    }

    /// Sets [`LoadOptions::j1939`].
    #[must_use]
    pub fn with_j1939(mut self, j1939: bool) -> Self {
        self.j1939 = j1939;
        self
    }

    /// Reads a file.
    ///
    /// # Errors
    ///
    /// Those of [`Database::open`], and [`DbError::UnknownEncoding`].
    pub fn open(&self, path: impl AsRef<Path>) -> Result<Database> {
        let path = path.as_ref();
        let format = self.format.or_else(|| Format::from_path(path));
        let format = format.ok_or_else(|| DbError::UnknownFormat(path.display().to_string()))?;
        let bytes = fs::read(path)?;
        let text = self.decode(&bytes)?;
        self.parse(&text, format)
    }

    pub(crate) fn decode<'a>(&self, bytes: &'a [u8]) -> Result<Cow<'a, str>> {
        let given = match &self.encoding {
            Some(name) => Some(
                Encoding::for_label(name.as_bytes())
                    .ok_or_else(|| DbError::UnknownEncoding(name.clone()))?,
            ),
            None => declared_encoding(bytes),
        };
        let fallback = || {
            if std::str::from_utf8(bytes).is_ok() {
                UTF_8
            } else {
                WINDOWS_1252
            }
        };
        // A byte order mark counts more, and is taken away.
        Ok(given.unwrap_or_else(fallback).decode(bytes).0)
    }

    /// Reads the text of a file.
    ///
    /// # Errors
    ///
    /// [`DbError::Invalid`] if it has a mistake.
    pub fn parse(&self, text: &str, format: Format) -> Result<Database> {
        let mut report = Report {
            strict: !self.lenient,
            warnings: Vec::new(),
        };
        let mut contents = match format {
            Format::Dbc => dbc::read(text, &mut report)?,
            Format::Arxml => arxml::read(text, &mut report)?,
            Format::Kcd => kcd::read(text, &mut report)?,
            Format::Sym => sym::read(text, &mut report)?,
            Format::Dbf => dbf::read(text, &mut report)?,
            Format::Ldf => ldf::contents(&ldf::read(text, &mut report)?, &mut report)?,
        };
        if self.j1939 {
            for message in &mut contents.messages {
                message.is_j1939 |= message.key().1;
            }
        }
        if self.lenient {
            Ok(Database::lenient(contents, report.warnings))
        } else {
            Database::strict(contents, report.warnings)
        }
    }
}

/// What the head of an XML file says.
fn declared_encoding(bytes: &[u8]) -> Option<&'static Encoding> {
    let head = &bytes[..bytes.len().min(200)];
    let head = String::from_utf8_lossy(head);
    let declaration = head.strip_prefix("<?xml")?.split_once("?>")?.0;
    let value = declaration.split_once("encoding")?.1.trim_start();
    let value = value.strip_prefix('=')?.trim_start();
    let quote = value.chars().next().filter(|c| matches!(c, '"' | '\''))?;
    let name = value[1..].split_once(quote)?.0;
    Encoding::for_label(name.as_bytes())
}
