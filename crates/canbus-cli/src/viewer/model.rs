//! What the viewer shows, without how.

use std::collections::{HashMap, VecDeque};
use std::time::{Duration, Instant};

use canbus::{Channel, Direction, Frame, IdExt as _, Message, Timestamp};
use canbus_db::Database;

/// How many messages the list keeps.
const TRACE: usize = 10_000;
/// How long a changed byte stands out.
const HIGHLIGHT: Duration = Duration::from_millis(1000);

/// What gets a row of its own, in the order of the table.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(super) enum Name {
    Id {
        extended: bool,
        id: u32,
    },
    /// Priority and VCID.
    Xl(u16, u8),
    Error,
}

impl Name {
    fn of(frame: &Frame) -> Self {
        match (frame, frame.id()) {
            (Frame::Xl(f), _) => Self::Xl(f.priority(), f.vcid()),
            (_, Some(id)) => Self::Id {
                extended: id.is_extended(),
                id: id.as_raw(),
            },
            (_, None) => Self::Error,
        }
    }
}

type Key = (Name, Option<Channel>, bool);

pub(super) struct Row {
    key: Key,
    pub(super) count: u64,
    /// The time between the last two.
    pub(super) period: Option<Duration>,
    pub(super) last: Message,
    /// When each byte changed.
    changed: Vec<Option<Instant>>,
}

impl Row {
    pub(super) fn is_new(&self, byte: usize, now: Instant) -> bool {
        let changed = self.changed.get(byte).copied().flatten();
        changed.is_some_and(|at| now.saturating_duration_since(at) < HIGHLIGHT)
    }
}

#[allow(clippy::struct_excessive_bools)] // independent switches
pub(super) struct Model {
    pub(super) title: String,
    pub(super) total: u64,
    pub(super) dropped: u64,
    pub(super) open: bool,
    pub(super) paused: bool,
    pub(super) trace: bool,
    pub(super) db: Option<Database>,
    /// Whether to show values and not bytes, if the database has them.
    values: bool,
    /// How many characters of the values are left out.
    shift: usize,
    pub(super) start: Option<Timestamp>,
    sorted: bool,
    /// In the order they appeared.
    rows: Vec<Row>,
    index: HashMap<Key, usize>,
    messages: VecDeque<Message>,
    /// Down from the first row of the table.
    table_offset: usize,
    /// Up from the last message of the list.
    trace_offset: usize,
}

impl Model {
    pub(super) fn new(title: String) -> Self {
        Self {
            title,
            total: 0,
            dropped: 0,
            open: true,
            paused: false,
            trace: false,
            db: None,
            values: false,
            shift: 0,
            start: None,
            sorted: true,
            rows: Vec::new(),
            index: HashMap::new(),
            messages: VecDeque::new(),
            table_offset: 0,
            trace_offset: 0,
        }
    }

    pub(super) fn set_database(&mut self, db: Database) {
        self.db = Some(db);
        self.values = true;
    }

    /// What the database says about a frame, unless bytes are wanted.
    pub(super) fn decoded(&self, frame: &Frame) -> Option<String> {
        let db = self.db.as_ref().filter(|_| self.values)?;
        let text = crate::database::decode(db, frame)?.to_string();
        // Texts of a file could have some that move the cursor.
        let text = text.chars().filter(|c| !c.is_control());
        Some(text.skip(self.shift).collect())
    }

    pub(super) fn add(&mut self, msg: Message, now: Instant) {
        self.total += 1;
        self.start.get_or_insert(msg.timestamp);
        if self.paused {
            return;
        }
        let tx = msg.direction == Direction::Tx;
        let key = (Name::of(&msg.frame), msg.channel.clone(), tx);
        if let Some(row) = self.index.get(&key).and_then(|i| self.rows.get_mut(*i)) {
            row.count += 1;
            row.period = msg.timestamp.duration_since(row.last.timestamp);
            let (old, new) = (row.last.frame.data(), msg.frame.data());
            row.changed.resize(new.len(), None);
            for (i, changed) in row.changed.iter_mut().enumerate() {
                if old.get(i) != new.get(i) {
                    *changed = Some(now);
                }
            }
            row.last = msg.clone();
        } else {
            self.index.insert(key.clone(), self.rows.len());
            self.rows.push(Row {
                key,
                count: 1,
                period: None,
                changed: vec![None; msg.frame.data().len()],
                last: msg.clone(),
            });
        }
        if self.messages.len() == TRACE {
            self.messages.pop_front();
        }
        self.messages.push_back(msg);
        // What is shown stays, unless it is the end.
        if self.trace_offset > 0 {
            self.trace_offset = (self.trace_offset + 1).min(self.messages.len() - 1);
        }
    }

    pub(super) fn set_connection(&mut self, open: bool, dropped: u64) {
        self.open = open;
        self.dropped = dropped;
    }

    pub(super) fn clear(&mut self) {
        self.rows.clear();
        self.index.clear();
        self.messages.clear();
        self.total = 0;
        self.start = None;
        self.table_offset = 0;
        self.trace_offset = 0;
    }

    pub(super) fn toggle_pause(&mut self) {
        self.paused = !self.paused;
    }

    pub(super) fn toggle_sort(&mut self) {
        self.sorted = !self.sorted;
    }

    pub(super) fn toggle_values(&mut self) {
        self.values = !self.values;
    }

    /// Moves the values to the left, or back.
    pub(super) fn shift(&mut self, by: isize) {
        self.shift = self.shift.saturating_add_signed(by).min(10_000);
    }

    pub(super) fn toggle_trace(&mut self) {
        self.trace = !self.trace;
    }

    /// Scrolls down by some lines, or up.
    pub(super) fn scroll(&mut self, lines: isize) {
        if self.trace {
            let last = self.messages.len().saturating_sub(1);
            self.trace_offset = match lines {
                isize::MIN => last,
                _ => self
                    .trace_offset
                    .saturating_add_signed(lines.saturating_neg())
                    .min(last),
            };
        } else {
            let last = self.rows.len().saturating_sub(1);
            self.table_offset = self.table_offset.saturating_add_signed(lines).min(last);
        }
    }

    /// The rows that fit in so many lines.
    pub(super) fn visible_rows(&self, height: usize) -> Vec<&Row> {
        let mut rows: Vec<&Row> = self.rows.iter().collect();
        if self.sorted {
            rows.sort_by(|a, b| a.key.cmp(&b.key));
        }
        let first = self.table_offset.min(rows.len());
        rows.into_iter().skip(first).take(height).collect()
    }

    /// The messages that fit in so many lines.
    pub(super) fn visible_messages(&self, height: usize) -> impl Iterator<Item = &Message> {
        let end = self.messages.len() - self.trace_offset.min(self.messages.len());
        // A full page at the start of the list too.
        let end = end.max(height.min(self.messages.len()));
        self.messages.range(end.saturating_sub(height)..end)
    }
}
