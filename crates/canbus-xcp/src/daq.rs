//! What a measurement gives, for both XCP and CCP.

use canbus_core::Timestamp;

use crate::error::{Result, XcpError};

/// A piece of the slave's memory, to be measured or stimulated.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Signal {
    /// What it is called in the results.
    pub name: String,
    /// Where it is.
    pub address: u32,
    /// The address extension.
    pub extension: u8,
    /// Its size, in bytes.
    pub size: usize,
    /// The number of the event at which the slave takes it.
    pub event: u16,
}

impl Signal {
    /// With address extension 0, at event 0.
    pub fn new(name: impl Into<String>, address: u32, size: usize) -> Self {
        Self {
            name: name.into(),
            address,
            extension: 0,
            size,
            event: 0,
        }
    }

    /// With an address extension.
    #[must_use]
    pub const fn with_extension(mut self, extension: u8) -> Self {
        self.extension = extension;
        self
    }

    /// At another event.
    #[must_use]
    pub const fn at(mut self, event: u16) -> Self {
        self.event = event;
        self
    }
}

/// The signals of one event, measured at the same moment.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Sample {
    /// The event.
    pub event: u16,
    /// When the computer received it.
    pub timestamp: Timestamp,
    /// When it was measured, in seconds since the first sample: by the clock of the slave if it
    /// sends that, and else by the computer's.
    pub time: f64,
    /// Which signals these are, by their position in the list that was given.
    pub signals: Vec<usize>,
    /// Their bytes, as they are in the slave's memory.
    pub values: Vec<Vec<u8>>,
}

/// All samples of an event: one array for the times, and one for each signal.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Table {
    /// The event.
    pub event: u16,
    /// The time of each row, as [`Sample::time`].
    pub times: Vec<f64>,
    /// The signals.
    pub columns: Vec<Column>,
}

/// All values of a signal.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Column {
    /// The name of the signal.
    pub name: String,
    /// The size of a value, in bytes.
    pub size: usize,
    /// All values, one after the other.
    pub bytes: Vec<u8>,
}

impl Column {
    /// The bytes of each value.
    pub fn values(&self) -> std::slice::ChunksExact<'_, u8> {
        self.bytes.chunks_exact(self.size)
    }
}

/// Puts samples into tables.
#[derive(Debug, Default)]
pub(crate) struct Recorder {
    tables: Vec<Table>,
}

impl Recorder {
    pub(crate) fn new(lists: &[List], signals: &[Signal]) -> Self {
        let tables = lists.iter().map(|list| Table {
            event: list.event,
            times: Vec::new(),
            columns: list
                .signals
                .iter()
                .map(|&i| Column {
                    name: signals[i].name.clone(),
                    size: signals[i].size,
                    bytes: Vec::new(),
                })
                .collect(),
        });
        Self {
            tables: tables.collect(),
        }
    }

    pub(crate) fn push(&mut self, sample: &Sample) {
        // There is one list for each event.
        let mut tables = self.tables.iter_mut();
        if let Some(table) = tables.find(|table| table.event == sample.event) {
            table.times.push(sample.time);
            for (column, value) in table.columns.iter_mut().zip(&sample.values) {
                column.bytes.extend_from_slice(value);
            }
        }
    }

    pub(crate) fn finish(self) -> Vec<Table> {
        self.tables
    }
}

/// A part of a signal in a packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Entry {
    /// Which signal, by its position in all of them.
    pub signal: usize,
    /// Where the part starts in the signal.
    pub offset: usize,
    pub address: u32,
    pub extension: u8,
    /// May reach past the end of the signal, if the slave only has larger units.
    pub size: usize,
}

/// What fits into packets.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Room {
    /// Bytes in the first packet, which has the time.
    pub first: usize,
    /// Bytes in the others.
    pub rest: usize,
    /// The largest entry.
    pub max_entry: usize,
    /// Entries are multiples of this.
    pub granularity: usize,
    /// Bytes for each address.
    pub address_granularity: usize,
    /// Entries in a packet.
    pub max_entries: usize,
}

/// Distributes signals to packets.
pub(crate) fn pack(
    signals: &[Signal],
    chosen: &[usize],
    room: Room,
    sizes: impl Fn(usize) -> usize,
) -> Result<Vec<Vec<Entry>>> {
    let unit = room.granularity.max(room.address_granularity).max(1);
    let mut packets = vec![Vec::new()];
    let mut space = room.first;
    for &index in chosen {
        let signal = &signals[index];
        let mut offset = 0;
        while offset < signal.size {
            let wanted = (signal.size - offset).next_multiple_of(unit);
            let size = wanted.min(space).min(room.max_entry);
            let size = sizes(size - size % unit);
            let last = packets.last_mut().expect("there is one from the start");
            if size == 0 || last.len() >= room.max_entries {
                if last.is_empty() && space == room.rest {
                    return Err(XcpError::invalid("a packet can't hold any signal"));
                }
                packets.push(Vec::new());
                space = room.rest;
                continue;
            }
            let ahead = u32::try_from(offset / room.address_granularity);
            let address = ahead.ok().and_then(|n| signal.address.checked_add(n));
            last.push(Entry {
                signal: index,
                offset,
                address: address
                    .ok_or_else(|| XcpError::invalid("a signal ends after the last address"))?,
                extension: signal.extension,
                size,
            });
            offset += size;
            space -= size;
        }
    }
    Ok(packets)
}

/// The signals by event, each as positions.
pub(crate) fn by_event(signals: &[Signal]) -> Result<Vec<(u16, Vec<usize>)>> {
    let mut events: Vec<(u16, Vec<usize>)> = Vec::new();
    for (i, signal) in signals.iter().enumerate() {
        if signal.size == 0 {
            let name = &signal.name;
            return Err(XcpError::invalid(format!("the signal {name} has no size")));
        }
        match events.iter_mut().find(|(event, _)| *event == signal.event) {
            Some((_, list)) => list.push(i),
            None => events.push((signal.event, vec![i])),
        }
    }
    Ok(events)
}

/// A list of packets that the slave sends at an event.
#[derive(Debug)]
pub(crate) struct List {
    pub number: u16,
    pub event: u16,
    pub signals: Vec<usize>,
    pub packets: Vec<Vec<Entry>>,
    pub first_pid: u8,
    /// The sample being put together, and the packet that is missing next.
    values: Option<Vec<Vec<u8>>>,
    next: usize,
    ticks: Option<u32>,
}

/// A complete sample, without a time yet.
pub(crate) struct Raw {
    pub values: Vec<Vec<u8>>,
    pub ticks: Option<u32>,
}

impl List {
    pub(crate) fn new(
        number: u16,
        event: u16,
        signals: Vec<usize>,
        packets: Vec<Vec<Entry>>,
    ) -> Self {
        Self {
            number,
            event,
            signals,
            packets,
            first_pid: 0,
            values: None,
            next: 0,
            ticks: None,
        }
    }

    /// Takes a packet of this list. Samples that can't be completed are counted in `lost`.
    pub(crate) fn on_packet(
        &mut self,
        number: usize,
        ticks: Option<u32>,
        data: &[u8],
        signals: &[Signal],
        lost: &mut u64,
    ) -> Option<Raw> {
        if number == 0 {
            if self.values.is_some() {
                *lost += 1;
            }
            let empty = self.signals.iter().map(|&i| vec![0; signals[i].size]);
            self.values = Some(empty.collect());
            (self.next, self.ticks) = (0, ticks);
        }
        let entries = &self.packets[number];
        let size: usize = entries.iter().map(|entry| entry.size).sum();
        let Some(values) = &mut self.values else {
            // Counted once, whether its start or something in the middle is missing.
            if self.next == 0 {
                *lost += 1;
                self.next = 1;
            }
            if number + 1 == self.packets.len() {
                self.next = 0;
            }
            return None;
        };
        if number != self.next || data.len() < size {
            *lost += 1;
            self.values = None;
            // Something other than 0, to not count it again at the last packet.
            self.next = usize::from(number + 1 != self.packets.len());
            return None;
        }
        let mut data = data;
        for entry in entries {
            let (part, rest) = data.split_at(entry.size);
            data = rest;
            let position = self.signals.iter().position(|&i| i == entry.signal);
            if let Some(value) = position.and_then(|i| values.get_mut(i)) {
                let end = value.len().min(entry.offset + entry.size);
                value[entry.offset..end].copy_from_slice(&part[..end - entry.offset]);
            }
        }
        self.next += 1;
        if self.next < self.packets.len() {
            return None;
        }
        self.next = 0;
        self.values.take().map(|values| Raw {
            values,
            ticks: self.ticks,
        })
    }
}

/// Makes seconds of what the slave sends, which starts again at 0 after a while.
#[derive(Debug, Default)]
pub(crate) struct Clock {
    /// Bytes of a time.
    pub size: usize,
    /// Seconds of a tick.
    pub tick: f64,
    first: Option<Timestamp>,
    /// The last one: ticks as sent, ticks since the first, and when it was received.
    last: Option<(u32, i64, Timestamp)>,
}

impl Clock {
    pub(crate) fn time(&mut self, ticks: Option<u32>, received: Timestamp) -> f64 {
        let first = *self.first.get_or_insert(received);
        let Some(ticks) = ticks.filter(|_| self.tick > 0.0) else {
            return seconds_between(first, received);
        };
        let total = match self.last {
            None => 0,
            Some((last, total, at)) => {
                // Of all possible times, the one closest to what the computer's clock says.
                let range = 1_i64 << (8 * self.size);
                let ahead = i64::from(ticks) - i64::from(last);
                #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
                let turns = {
                    let expected = seconds_between(at, received) / self.tick;
                    ((expected - ahead as f64) / range as f64).round() as i64
                };
                total.saturating_add(ahead.saturating_add(turns.saturating_mul(range)))
            }
        };
        self.last = Some((ticks, total, received));
        #[allow(clippy::cast_precision_loss)]
        let ticks = total as f64;
        ticks * self.tick
    }
}

fn seconds_between(a: Timestamp, b: Timestamp) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let nanos = (i128::from(b.as_nanos()) - i128::from(a.as_nanos())) as f64;
    nanos / 1e9
}

#[cfg(test)]
mod tests {
    use canbus_core::{Timestamp, TimestampSource};

    use super::{Clock, List, Room, Signal, pack};

    const ROOM: Room = Room {
        first: 3,
        rest: 7,
        max_entry: 4,
        granularity: 1,
        address_granularity: 1,
        max_entries: 2,
    };

    #[test]
    fn signals_are_split() {
        let signals = [Signal::new("a", 0x10, 9), Signal::new("b", 0x20, 1)];
        let packets = pack(&signals, &[0, 1], ROOM, |size| size).unwrap();
        let sizes = |packets: &[Vec<super::Entry>]| -> Vec<Vec<(u32, usize)>> {
            let sizes = |p: &Vec<super::Entry>| p.iter().map(|e| (e.address, e.size)).collect();
            packets.iter().map(sizes).collect()
        };
        let expected = [vec![(0x10, 3)], vec![(0x13, 4), (0x17, 2)], vec![(0x20, 1)]];
        assert_eq!(sizes(&packets), expected);

        // With units of 4 bytes, the first packet has no room at all.
        let room = Room {
            address_granularity: 4,
            ..ROOM
        };
        let packets = pack(&signals, &[0], room, |size| size).unwrap();
        let expected = [vec![], vec![(0x10, 4)], vec![(0x11, 4)], vec![(0x12, 4)]];
        assert_eq!(sizes(&packets), expected);
        let room = Room { rest: 2, ..room };
        assert!(pack(&signals, &[0], room, |size| size).is_err());
    }

    #[test]
    fn a_missing_packet_is_one_lost_sample() {
        let signals = [Signal::new("a", 0, 12)];
        let packets = pack(&signals, &[0], ROOM, |size| size).unwrap();
        assert_eq!(packets.len(), 3);
        let mut one = List::new(0, 0, vec![0], packets);
        let mut lost = 0;
        let mut run = |numbers: &[usize]| {
            let before = lost;
            let mut complete = 0;
            for &number in numbers {
                let raw = one.on_packet(number, None, &[7; 7], &signals, &mut lost);
                complete += usize::from(raw.is_some());
            }
            (complete, lost - before)
        };
        assert_eq!(run(&[0, 1, 2]), (1, 0));
        assert_eq!(run(&[0, 2, 0, 1, 2]), (1, 1));
        assert_eq!(run(&[0, 1, 0, 1, 2]), (1, 1));
        assert_eq!(run(&[1, 2, 0, 1, 2]), (1, 1));
        assert_eq!(run(&[0, 0, 1, 2]), (1, 1));
    }

    #[test]
    fn the_slaves_clock_starts_again() {
        let mut clock = Clock {
            size: 1,
            tick: 0.001,
            ..Clock::default()
        };
        let at = |ms: u64| {
            Timestamp::from_nanos((1_000_000 + ms) * 1_000_000, TimestampSource::Software)
        };
        let mut time = |ticks, ms| {
            (clock.time(Some(ticks), at(ms)) * 1000.0)
                .round()
                .to_string()
        };
        assert_eq!(time(250, 0), "0");
        assert_eq!(time(4, 12), "10");
        // Several turns without a sample, and a packet that was received late.
        assert_eq!(time(4 + 88, 610), "610");
        assert_eq!(time(4 + 90, 700), "612");
    }
}
