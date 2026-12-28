//! [`RotatingWriter`]: starts a new file when one gets too large or too old.

use std::path::{Path, PathBuf};
use std::time::Duration;

use canbus_core::{Error, ErrorKind, Listener, Message, Result, Timestamp};
use chrono::Local;

use crate::reader::failed;
use crate::{Format, LogWriter, WriteOptions};

/// Writes messages to a file, which it renames when it gets too large or too old, and then
/// starts again. python-can's `SizedRotatingLogger` does the same.
///
/// The files that are complete have the time and a number in their names, such as
/// `drive_2026-03-01T120000_#000.blf`. The one that is being written is `drive.blf`.
///
/// Call [`RotatingWriter::finish`] at the end. As a [`Listener`], it treats messages and
/// errors as [`LogWriter`] does.
#[derive(Debug)]
pub struct RotatingWriter {
    path: PathBuf,
    options: WriteOptions,
    max_size: Option<u64>,
    max_age: Option<Duration>,
    /// `None` after an error.
    writer: Option<LogWriter>,
    /// The time of the first message in the current file.
    first: Option<Timestamp>,
    count: u32,
    left_out: u64,
    error: Option<Error>,
}

impl RotatingWriter {
    /// Creates the first file, replacing one that exists. The extension says the format.
    /// Without a limit, there will only be this one.
    ///
    /// # Errors
    ///
    /// Those of [`create`](crate::create).
    pub fn create(path: impl AsRef<Path>, options: WriteOptions) -> Result<Self> {
        let path = path.as_ref().to_owned();
        Ok(Self {
            writer: Some(LogWriter::create(&path, options.clone())?),
            path,
            options,
            max_size: None,
            max_age: None,
            first: None,
            count: 0,
            left_out: 0,
            error: None,
        })
    }

    /// Starts a new file when one has about this many bytes; see [`LogWriter::size`].
    #[must_use]
    pub fn max_size(mut self, bytes: u64) -> Self {
        self.max_size = Some(bytes);
        self
    }

    /// Starts a new file with the first message that is this much later than the first one
    /// in the file.
    #[must_use]
    pub fn max_age(mut self, age: Duration) -> Self {
        self.max_age = Some(age);
        self
    }

    /// How many files were completed so far.
    pub fn completed(&self) -> u32 {
        self.count
    }

    /// How many messages were left out while listening, because the format can't hold
    /// them.
    pub fn left_out(&self) -> u64 {
        self.left_out + self.writer.as_ref().map_or(0, LogWriter::left_out)
    }

    /// Writes a message, to a new file if it is time for one.
    ///
    /// # Errors
    ///
    /// Those of [`LogWriter::write`], and [`ErrorKind::Operation`] if a file can't be
    /// renamed or created. Nothing can be written after that.
    pub fn write(&mut self, msg: &Message) -> Result<()> {
        if self.is_full(msg) {
            self.rotate()?;
        }
        let writer = self.writer.as_mut().ok_or_else(|| {
            Error::new(
                ErrorKind::Closed,
                format!("{}: an earlier error ended the log", self.path.display()),
            )
        })?;
        writer.write(msg)?;
        self.first.get_or_insert(msg.timestamp);
        Ok(())
    }

    fn is_full(&self, msg: &Message) -> bool {
        // Every file has at least one message.
        let (Some(first), Some(writer)) = (self.first, &self.writer) else {
            return false;
        };
        let age = msg.timestamp.duration_since(first).unwrap_or_default();
        self.max_size.is_some_and(|max| writer.size() >= max)
            || self.max_age.is_some_and(|max| age >= max)
    }

    fn rotate(&mut self) -> Result<()> {
        if let Some(writer) = self.writer.take() {
            self.left_out += writer.left_out();
            writer.finish()?;
        }
        let (target, count) = self.free_name();
        std::fs::rename(&self.path, &target).map_err(|e| {
            let name = self.path.display().to_string();
            failed(
                &name,
                &format!("can't rename it to {}", target.display()),
                e,
            )
        })?;
        self.count = count + 1;
        self.first = None;
        self.writer = Some(LogWriter::create(&self.path, self.options.clone())?);
        Ok(())
    }

    /// A name that no file has, and its number.
    fn free_name(&self) -> (PathBuf, u32) {
        let name = self.path.file_name().unwrap_or_default().to_string_lossy();
        // The part from the format's extension on, which .gz can follow.
        let compressed = Format::from_path(&self.path).is_ok_and(|(_, compressed)| compressed);
        let (stem, extension) = if compressed {
            let inner = &name[..name.len() - 3];
            name.split_at(inner.rfind('.').unwrap_or(inner.len()))
        } else {
            name.split_at(name.rfind('.').unwrap_or(name.len()))
        };
        let time = Local::now().format("%Y-%m-%dT%H%M%S");
        let mut number = self.count;
        loop {
            let name = format!("{stem}_{time}_#{number:03}{extension}");
            let path = self.path.with_file_name(name);
            if !path.exists() {
                return (path, number);
            }
            number += 1;
        }
    }

    /// Completes the last file, which keeps its name.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if writing fails.
    pub fn finish(mut self) -> Result<()> {
        self.close()
    }

    fn close(&mut self) -> Result<()> {
        match self.writer.take() {
            Some(writer) => {
                self.left_out += writer.left_out();
                writer.finish()
            }
            None => Ok(()),
        }
    }
}

impl Listener for RotatingWriter {
    fn on_message(&mut self, msg: &Message) {
        if self.error.is_some() {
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
