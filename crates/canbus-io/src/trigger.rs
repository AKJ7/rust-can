//! [`TriggeredWriter`]: records only what surrounds the moments that matter.

use std::collections::VecDeque;
use std::fmt;
use std::path::{Path, PathBuf};
use std::time::Duration;

use canbus_core::{Error, ErrorKind, Listener, Message, Result, Timestamp};

use crate::rotating::free_name;
use crate::{Format, LogWriter, WriteOptions};

/// How many messages are kept in memory at most, unless
/// [`TriggeredWriter::max_messages`] says otherwise.
const MAX_MESSAGES: usize = 1_000_000;

type Condition = Box<dyn FnMut(&Message) -> bool + Send>;

/// Keeps the last seconds in memory, and writes them to a file when a message or
/// [`TriggeredWriter::trigger`] says so, along with what follows.
///
/// Each time gives a file of its own, with the time and a number in its name, such as
/// `drive_2026-03-01T120000_#000.blf`. A trigger while a file is being written makes that one
/// longer. No message is in two files.
///
/// ```
/// use std::time::Duration;
/// use canbus_core::{IdExt, Message};
///
/// # let dir = std::env::temp_dir().join(format!("canbus-io-trigger-{}", std::process::id()));
/// # std::fs::create_dir_all(&dir)?;
/// # let path = dir.join("fault.log");
/// // Ten seconds before each frame 7E8, and five after it
/// let mut log = canbus_io::TriggeredWriter::create(&path, canbus_io::WriteOptions::new())?
///     .before(Duration::from_secs(10))
///     .after(Duration::from_secs(5))
///     .when(|msg: &Message| msg.frame.id().is_some_and(|id| id.as_raw() == 0x7E8));
/// # let time = canbus_core::Timestamp::now();
/// # let frame = canbus_core::DataFrame::new(canbus_core::id::standard(0x7E8)?, &[1])?;
/// # let msg = Message::new(frame.into(), time);
/// log.write(&msg)?;
/// log.finish()?;
/// # assert_eq!(std::fs::read_dir(&dir)?.count(), 1);
/// # std::fs::remove_dir_all(&dir)?;
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// All times are those of the messages. Call [`TriggeredWriter::finish`] at the end. As a
/// [`Listener`], it treats messages and errors as [`LogWriter`] does.
pub struct TriggeredWriter {
    path: PathBuf,
    options: WriteOptions,
    before: Duration,
    after: Option<Duration>,
    max_messages: usize,
    condition: Option<Condition>,
    /// What came last, while no file is being written.
    kept: VecDeque<Message>,
    writer: Option<LogWriter>,
    /// The last trigger. `None` if it is to be the next message.
    since: Option<Timestamp>,
    last_file: Option<PathBuf>,
    count: u32,
    triggers: u32,
    left_out: u64,
    error: Option<Error>,
}

impl fmt::Debug for TriggeredWriter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("TriggeredWriter")
            .field("path", &self.path)
            .field("kept", &self.kept.len())
            .field("triggers", &self.triggers)
            .finish_non_exhaustive()
    }
}

impl TriggeredWriter {
    /// Gets ready. The names of the files are made from this path, and the extension says the
    /// format. Without further settings, files start with the trigger and end with
    /// [`TriggeredWriter::finish`].
    ///
    /// # Errors
    ///
    /// Those of [`Format::from_path`], and [`ErrorKind::Unsupported`] for a format that can't
    /// be written. No file is created yet.
    pub fn create(path: impl AsRef<Path>, options: WriteOptions) -> Result<Self> {
        let path = path.as_ref().to_owned();
        let (format, compressed) = Format::from_path(&path)?;
        crate::writer::check_file(format, compressed)?;
        Ok(Self {
            path,
            options,
            before: Duration::ZERO,
            after: None,
            max_messages: MAX_MESSAGES,
            condition: None,
            kept: VecDeque::new(),
            writer: None,
            since: None,
            last_file: None,
            count: 0,
            triggers: 0,
            left_out: 0,
            error: None,
        })
    }

    /// Writes also what came up to this long before a trigger.
    #[must_use]
    pub fn before(mut self, time: Duration) -> Self {
        self.before = time;
        self
    }

    /// Ends a file this long after the last trigger.
    #[must_use]
    pub fn after(mut self, time: Duration) -> Self {
        self.after = Some(time);
        self
    }

    /// How many messages are kept in memory at most, whatever [`TriggeredWriter::before`]
    /// says. The default is a million.
    #[must_use]
    pub fn max_messages(mut self, messages: usize) -> Self {
        self.max_messages = messages;
        self
    }

    /// Triggers with each message for which this returns `true`. It is asked about every
    /// message, so it can remember earlier ones, to look for a change, say.
    #[must_use]
    pub fn when(mut self, condition: impl FnMut(&Message) -> bool + Send + 'static) -> Self {
        self.condition = Some(Box::new(condition));
        self
    }

    /// Starts a file with what is in memory, or makes the one that is being written longer.
    ///
    /// # Errors
    ///
    /// Those of [`create`](crate::create).
    pub fn trigger(&mut self) -> Result<()> {
        // Until the next message, what the time is on the bus is not known.
        self.start(None)
    }

    fn start(&mut self, time: Option<Timestamp>) -> Result<()> {
        self.triggers += 1;
        self.since = time;
        if self.writer.is_some() {
            return Ok(());
        }
        let (path, number) = free_name(&self.path, self.count);
        self.count = number + 1;
        let writer = LogWriter::create(&path, self.options.clone())?;
        self.writer = Some(writer);
        self.last_file = Some(path);
        for msg in std::mem::take(&mut self.kept) {
            self.put(&msg)?;
        }
        Ok(())
    }

    /// Writes a message to the file, if the format can hold it.
    fn put(&mut self, msg: &Message) -> Result<()> {
        let Some(writer) = &mut self.writer else {
            return Ok(());
        };
        match writer.write(msg) {
            Err(e) if e.kind() == ErrorKind::Unsupported => {
                if self.left_out == 0 {
                    log::warn!("left out a message: {e}");
                }
                self.left_out += 1;
                Ok(())
            }
            result => result,
        }
    }

    /// Takes a message, which is kept in memory or written. Those that the format can't hold
    /// are counted in [`TriggeredWriter::left_out`].
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if a file can't be created or written.
    pub fn write(&mut self, msg: &Message) -> Result<()> {
        let triggers = self.condition.as_mut().is_some_and(|when| when(msg));
        if self.writer.is_some() {
            let since = *self.since.get_or_insert(msg.timestamp);
            let passed = msg.timestamp.duration_since(since).unwrap_or_default();
            if self.after.is_some_and(|after| passed > after) {
                self.end_file()?;
            }
        }
        if self.writer.is_none() {
            self.forget(msg.timestamp);
        }
        if triggers {
            self.start(Some(msg.timestamp))?;
        }
        if self.writer.is_some() {
            return self.put(msg);
        }
        if self.max_messages > 0 && !self.before.is_zero() {
            if self.kept.len() >= self.max_messages {
                self.kept.pop_front();
            }
            self.kept.push_back(msg.clone());
        }
        Ok(())
    }

    /// Drops what is too old by now.
    fn forget(&mut self, now: Timestamp) {
        while let Some(first) = self.kept.front() {
            let age = now.duration_since(first.timestamp).unwrap_or_default();
            if age <= self.before {
                break;
            }
            self.kept.pop_front();
        }
    }

    /// Whether a file is being written.
    pub fn is_recording(&self) -> bool {
        self.writer.is_some()
    }

    /// How often it was triggered so far.
    pub fn triggers(&self) -> u32 {
        self.triggers
    }

    /// The file that was started last.
    pub fn last_file(&self) -> Option<&Path> {
        self.last_file.as_deref()
    }

    /// How many messages were left out because the format can't hold them.
    pub fn left_out(&self) -> u64 {
        self.left_out
    }

    fn end_file(&mut self) -> Result<()> {
        self.since = None;
        self.writer.take().map_or(Ok(()), LogWriter::finish)
    }

    /// Completes the file that is being written, if there is one. What is only in memory is
    /// dropped.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if writing fails.
    pub fn finish(mut self) -> Result<()> {
        self.end_file()
    }
}

impl Listener for TriggeredWriter {
    fn on_message(&mut self, msg: &Message) {
        if self.error.is_some() {
            return;
        }
        if let Err(e) = self.write(msg) {
            log::error!("{e}");
            self.error = Some(e);
        }
    }

    fn stop(&mut self) -> Result<()> {
        let closed = self.end_file();
        match self.error.take() {
            Some(e) => Err(e),
            None => closed,
        }
    }
}
