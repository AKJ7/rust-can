//! python-can's `SQLite` files: the table `messages` with the columns `ts`,
//! `arbitration_id`, `extended`, `remote`, `error`, `dlc` and `data`.

use std::collections::VecDeque;
use std::path::Path;
use std::time::{Duration, Instant};

use canbus_core::{
    DataFrame, Error, ErrorClass, ErrorFrame, ErrorKind, FdFrame, Frame, Message, RemoteFrame,
    Result, Timestamp, TimestampSource,
};
use rusqlite::{Connection, OpenFlags, params};

use crate::text::{LineError, make_id, micros, raw_id};

const CREATE: &str = "CREATE TABLE IF NOT EXISTS messages (ts REAL, arbitration_id INTEGER, extended INTEGER, \
                      remote INTEGER, error INTEGER, dlc INTEGER, data BLOB)";
const INSERT: &str = "INSERT INTO messages VALUES (?, ?, ?, ?, ?, ?, ?)";
const SELECT: &str = "SELECT rowid, ts, arbitration_id, extended, remote, error, dlc, data \
                      FROM messages WHERE rowid > ? ORDER BY rowid LIMIT ?";
/// How many rows are read or written at once.
const BATCH: usize = 1000;
/// How long rows may wait to be written, as long as there are others.
const MAX_AGE: Duration = Duration::from_secs(1);

/// An error of `SQLite` about a file.
pub(crate) fn failed(name: &str, what: &str, e: rusqlite::Error) -> Error {
    let kind = match e.sqlite_error_code() {
        Some(rusqlite::ErrorCode::NotADatabase) => ErrorKind::InvalidInput,
        _ => ErrorKind::Operation,
    };
    let error = Error::new(kind, format!("{name}: {what}: {e}"));
    match e.sqlite_error() {
        Some(code) => error.with_code(code.extended_code.into()),
        None => error,
    }
    .with_source(e)
}

pub(crate) struct Writer {
    connection: Connection,
    /// The rows since the last commit, and when they started.
    pending: usize,
    since: Instant,
    /// The size of the file after the last commit.
    size: u64,
    warned: bool,
}

impl Writer {
    pub(crate) fn create(path: &Path, name: &str) -> Result<Self> {
        // SQLite would add to a file that exists, and take what a crash left next to it for a
        // part of the new one.
        for suffix in ["", "-journal", "-wal", "-shm"] {
            let mut file = path.as_os_str().to_owned();
            file.push(suffix);
            match std::fs::remove_file(&file) {
                Err(e) if e.kind() != std::io::ErrorKind::NotFound => {
                    return Err(crate::reader::failed(name, "can't replace it", e));
                }
                _ => {}
            }
        }
        Self::open(path, name)
    }

    /// Goes on with a database, or creates it.
    pub(crate) fn open(path: &Path, name: &str) -> Result<Self> {
        let flags = OpenFlags::SQLITE_OPEN_READ_WRITE | OpenFlags::SQLITE_OPEN_CREATE;
        let create = || {
            let connection = Connection::open_with_flags(path, flags)?;
            connection.execute(CREATE, [])?;
            Ok(connection)
        };
        Ok(Self {
            connection: create().map_err(|e| failed(name, "can't open it", e))?,
            pending: 0,
            since: Instant::now(),
            size: 0,
            warned: false,
        })
    }

    /// Adds a message, unless the table can't hold it: then the inner error says why.
    pub(crate) fn message(
        &mut self,
        msg: &Message,
    ) -> rusqlite::Result<std::result::Result<(), &'static str>> {
        let (raw, extended) = raw_id(&msg.frame);
        let mut dlc = msg.frame.len();
        let (mut remote, mut error) = (false, false);
        match &msg.frame {
            Frame::Data(_) => {}
            Frame::Remote(f) => (remote, dlc) = (true, f.dlc().into()),
            Frame::Fd(_) => {
                if !std::mem::replace(&mut self.warned, true) {
                    log::warn!("SQLite files don't say that frames are CAN FD, nor their flags");
                }
            }
            Frame::Error(_) => error = true,
            _ => return Ok(Err("SQLite files can't hold CAN XL frames")),
        }
        #[allow(clippy::cast_precision_loss)] // which the format has
        let time = micros(msg.timestamp.as_nanos()) as f64 / 1e6;
        if self.pending == 0 {
            self.connection.execute_batch("BEGIN")?;
            self.since = Instant::now();
        }
        self.pending += 1;
        self.connection.prepare_cached(INSERT)?.execute(params![
            time,
            raw,
            extended,
            remote,
            error,
            u32::try_from(dlc).unwrap_or(0),
            msg.frame.data()
        ])?;
        if self.pending >= BATCH || self.since.elapsed() >= MAX_AGE {
            self.finish()?;
        }
        Ok(Ok(()))
    }

    /// Writes the rows that wait.
    pub(crate) fn finish(&mut self) -> rusqlite::Result<()> {
        if self.pending > 0 {
            self.connection.execute_batch("COMMIT")?;
            self.pending = 0;
            let pages = "SELECT page_count * page_size FROM pragma_page_count, pragma_page_size";
            let size: i64 = self.connection.query_row(pages, [], |row| row.get(0))?;
            self.size = size.try_into().unwrap_or(0);
        }
        Ok(())
    }

    pub(crate) fn size(&self) -> u64 {
        // About what a row takes
        self.size + self.pending as u64 * 32
    }
}

pub(crate) struct Reader {
    connection: Connection,
    /// The number of the last row that was read.
    last: i64,
    rows: VecDeque<rusqlite::Result<Row>>,
}

struct Row {
    number: i64,
    time: f64,
    id: i64,
    extended: bool,
    remote: bool,
    error: bool,
    dlc: i64,
    data: Vec<u8>,
}

impl Reader {
    pub(crate) fn open(path: &Path, name: &str) -> Result<Self> {
        let open = || {
            let connection = Connection::open_with_flags(path, OpenFlags::SQLITE_OPEN_READ_ONLY)?;
            // A program that is writing the file locks it now and then.
            connection.busy_timeout(Duration::from_secs(5))?;
            // Fails if this is no database, or one without this table.
            connection.prepare_cached(SELECT)?;
            Ok(connection)
        };
        Ok(Self {
            connection: open().map_err(|e| failed(name, "can't read it", e))?,
            last: i64::MIN,
            rows: VecDeque::new(),
        })
    }

    pub(crate) fn next_message(
        &mut self,
        name: &str,
        skipped: &mut u64,
    ) -> Result<Option<Message>> {
        loop {
            if self.rows.is_empty() {
                self.read_rows()
                    .map_err(|e| failed(name, "reading failed", e))?;
            }
            let Some(row) = self.rows.pop_front() else {
                return Ok(None);
            };
            let (number, why) = match row {
                Ok(row) => match row.message() {
                    Ok(msg) => return Ok(Some(msg)),
                    Err(LineError::Skip(why)) => (row.number, why.into_owned()),
                    Err(LineError::Fatal(e)) => return Err(e),
                },
                Err(e) => (self.last, e.to_string()),
            };
            *skipped += 1;
            log::warn!("{name}, row {number}: skipped, as {why}");
        }
    }

    /// Goes to the first row that is not earlier than this.
    pub(crate) fn jump(&mut self, name: &str, time: Timestamp) -> Result<()> {
        const FIRST: &str = "SELECT MIN(rowid) FROM messages WHERE ts >= ?";
        #[allow(clippy::cast_precision_loss)] // which the format has
        let seconds = time.as_nanos() as f64 / 1e9;
        // The numbers are not exact.
        let first = self
            .connection
            .query_row(FIRST, [seconds - 1e-5], |row| row.get::<_, Option<i64>>(0))
            .map_err(|e| failed(name, "reading failed", e))?;
        self.rows.clear();
        self.last = first.map_or(i64::MAX, |first| first.saturating_sub(1));
        Ok(())
    }

    fn read_rows(&mut self) -> rusqlite::Result<()> {
        let mut statement = self.connection.prepare_cached(SELECT)?;
        let mut rows = statement.query(params![self.last, i64::try_from(BATCH).unwrap_or(1)])?;
        while let Some(row) = rows.next()? {
            self.last = row.get(0)?;
            // A column of any type can hold values of another one.
            self.rows.push_back(Row::read(row));
        }
        Ok(())
    }
}

impl Row {
    fn read(row: &rusqlite::Row<'_>) -> rusqlite::Result<Self> {
        Ok(Self {
            number: row.get(0)?,
            time: row.get(1)?,
            id: row.get(2)?,
            extended: row.get(3)?,
            remote: row.get(4)?,
            error: row.get(5)?,
            dlc: row.get(6)?,
            data: row.get::<_, Option<Vec<u8>>>(7)?.unwrap_or_default(),
        })
    }

    fn message(&self) -> std::result::Result<Message, LineError> {
        // Today's times can't be told apart any further.
        let micros = (self.time * 1e6).round();
        if !(0.0..1e16).contains(&micros) {
            return Err("its time is malformed".into());
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // checked
        let time = Timestamp::from_nanos(micros as u64 * 1000, TimestampSource::Unknown);
        let frame: Frame = if self.error {
            ErrorFrame::new(ErrorClass::BUS_ERROR).into()
        } else {
            let raw = u32::try_from(self.id).map_err(|_| "its identifier is malformed")?;
            let id = make_id(raw, self.extended)?;
            if self.remote {
                let dlc = u8::try_from(self.dlc).map_err(|_| "its DLC is malformed")?;
                RemoteFrame::new(id, dlc)?.into()
            } else if self.data.len() > 8 {
                FdFrame::new(id, &self.data)?.into()
            } else {
                DataFrame::new(id, &self.data)?.into()
            }
        };
        Ok(Message::new(frame, time))
    }
}
