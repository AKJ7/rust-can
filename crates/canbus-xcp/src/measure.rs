//! [`Daq`]: a running measurement by XCP.

use std::time::{Duration, Instant};

use crate::codes::{Command, Resources};
use crate::daq::{Clock, List, Recorder, Room, Sample, Signal, Table, by_event, pack};
use crate::error::{Result, XcpError};
use crate::transport::Transport;
use crate::xcp::{SERVICE, Xcp, array, low};

/// How to measure.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct DaqConfig {
    /// Takes only every so many events.
    pub prescaler: u8,
    /// How important it is to the slave. 0 is least.
    pub priority: u8,
    /// Lets the slave send its times, if it can.
    pub timestamps: bool,
    /// Memory that the slave takes from here at each event, see [`Daq::stimulate`].
    pub stimuli: Vec<Signal>,
}

impl Default for DaqConfig {
    fn default() -> Self {
        Self {
            prescaler: 1,
            priority: 0,
            timestamps: true,
            stimuli: Vec::new(),
        }
    }
}

impl DaqConfig {
    /// With another [`DaqConfig::prescaler`].
    #[must_use]
    pub const fn with_prescaler(mut self, prescaler: u8) -> Self {
        self.prescaler = prescaler;
        self
    }

    /// With another [`DaqConfig::priority`].
    #[must_use]
    pub const fn with_priority(mut self, priority: u8) -> Self {
        self.priority = priority;
        self
    }

    /// With or without the slave's times. Without them, there is room for more signals.
    #[must_use]
    pub const fn with_timestamps(mut self, timestamps: bool) -> Self {
        self.timestamps = timestamps;
        self
    }

    /// With signals to stimulate.
    #[must_use]
    pub fn with_stimuli(mut self, stimuli: impl IntoIterator<Item = Signal>) -> Self {
        self.stimuli.extend(stimuli);
        self
    }
}

/// An event of a slave, at which it can measure.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct EventInfo {
    /// The number, for [`Signal::at`].
    pub number: u16,
    /// Its name, which may be empty.
    pub name: String,
    /// Whether it can measure.
    pub measures: bool,
    /// Whether it can stimulate.
    pub stimulates: bool,
    /// How often it happens, or zero if not regularly.
    pub cycle: Duration,
}

/// What a slave can measure with.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct DaqInfo {
    /// Whether lists are made as needed, or the slave has fixed ones.
    pub dynamic: bool,
    /// How many lists it has.
    pub lists: u16,
    /// How many of them can't be changed. They are the first ones.
    pub predefined: u8,
    /// How many events it has.
    pub events: u16,
    /// Seconds between two ticks of its clock, if it sends times.
    pub tick: Option<f64>,
    id: IdField,
    timestamp_size: usize,
    timestamp_fixed: bool,
    /// Granularity and largest entry, for measuring and for stimulating.
    daq_entry: (usize, usize),
    stim_entry: (usize, usize),
}

/// How packets say what they are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum IdField {
    /// A number over all lists.
    Absolute,
    /// A number in the list, and the list's in one byte.
    Byte,
    /// The list's in two bytes.
    Word,
    /// The same, after an empty byte.
    Aligned,
}

impl IdField {
    pub(crate) const fn from_bits(bits: u8) -> Self {
        match bits & 3 {
            0 => Self::Absolute,
            1 => Self::Byte,
            2 => Self::Word,
            _ => Self::Aligned,
        }
    }

    pub(crate) const fn len(self) -> usize {
        match self {
            Self::Absolute => 1,
            Self::Byte => 2,
            Self::Word => 3,
            Self::Aligned => 4,
        }
    }

    pub(crate) fn encode(self, first: u8, packet: u8, list: u16, big_endian: bool) -> Vec<u8> {
        let word = if big_endian {
            list.to_be_bytes()
        } else {
            list.to_le_bytes()
        };
        match self {
            Self::Absolute => vec![first.wrapping_add(packet)],
            Self::Byte => vec![packet, low(list.into())],
            Self::Word => vec![packet, word[0], word[1]],
            Self::Aligned => vec![packet, 0, word[0], word[1]],
        }
    }

    /// The number of the packet, of its list if there is one, and the rest.
    pub(crate) fn decode(
        self,
        packet: &[u8],
        big_endian: bool,
    ) -> Option<(u8, Option<u16>, &[u8])> {
        let (id, rest) = packet.split_at_checked(self.len())?;
        let word = |a, b| {
            if big_endian {
                u16::from_be_bytes([a, b])
            } else {
                u16::from_le_bytes([a, b])
            }
        };
        let list = match *id {
            [_, list] => Some(u16::from(list)),
            [_, a, b] | [_, _, a, b] => Some(word(a, b)),
            _ => None,
        };
        Some((id[0], list, rest))
    }
}

/// What didn't arrive.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct Lost {
    /// Samples that are left out, as a part of them is missing.
    pub samples: u64,
    /// Packets, by the counter that they have on UDP and TCP. On CAN there is none, so a sample
    /// that is missing as a whole isn't noticed there.
    pub packets: u64,
}

/// A running measurement.
///
/// When it is dropped, it is stopped.
#[derive(Debug)]
pub struct Daq<'a, T: Transport> {
    xcp: &'a mut Xcp<T>,
    signals: Vec<Signal>,
    lists: Vec<List>,
    stimuli: Vec<Signal>,
    /// The values sent last, one for each stimulus.
    stim_values: Vec<Vec<u8>>,
    stim_lists: Vec<List>,
    id: IdField,
    clock: Clock,
    lost: u64,
    lost_before: u64,
    running: bool,
}

/// What a fixed list can do.
struct FixedList {
    number: u16,
    packets: usize,
    entries: usize,
    event: Option<u16>,
    measures: bool,
    stimulates: bool,
}

const DAQ: u8 = 0x04;
const STIM: u8 = 0x08;

impl<T: Transport> Xcp<T> {
    /// What the slave can measure with.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn daq_info(&mut self) -> Result<DaqInfo> {
        let answer = self.command(&[Command::GET_DAQ_PROCESSOR_INFO.0])?;
        let &[properties, l0, l1, e0, e1, predefined, key] = array(&answer)?;
        let resolution = self.command(&[Command::GET_DAQ_RESOLUTION_INFO.0])?;
        let &[daq_unit, daq_max, stim_unit, stim_max, mode, t0, t1] = array(&resolution)?;
        let has_time = properties & 0x10 != 0 && mode & 7 != 0;
        // The standard's units: nanoseconds to seconds, and then picoseconds.
        let unit = match mode >> 4 {
            n @ 0..=9 => 10_f64.powi(i32::from(n) - 9),
            n => 10_f64.powi(i32::from(n) - 22),
        };
        // The largest entry is taken as bytes. Where it means more, entries are only smaller.
        let entry = |unit: u8, max: u8| {
            let unit = usize::from(unit).max(1);
            let max = if max == 0 { 255 } else { usize::from(max) };
            (unit, max.max(unit))
        };
        Ok(DaqInfo {
            dynamic: properties & 1 != 0,
            lists: self.word([l0, l1]),
            predefined,
            events: self.word([e0, e1]),
            tick: has_time.then(|| unit * f64::from(self.word([t0, t1]).max(1))),
            id: IdField::from_bits(key >> 6),
            timestamp_size: if has_time { usize::from(mode & 7) } else { 0 },
            timestamp_fixed: has_time && mode & 8 != 0,
            daq_entry: entry(daq_unit, daq_max),
            stim_entry: entry(stim_unit, stim_max),
        })
    }

    /// The events at which the slave can measure. Some slaves only have them in their A2L file.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn daq_events(&mut self) -> Result<Vec<EventInfo>> {
        let mut events = Vec::new();
        for number in 0..self.daq_info()?.events {
            let [a, b] = self.word_bytes(number);
            let answer = self.command(&[Command::GET_DAQ_EVENT_INFO.0, 0, a, b])?;
            let &[properties, _, name, cycle, unit] = array(&answer)?;
            self.forget_pointer();
            let name = self.read_here(name.into())?;
            let cycle = u64::from(cycle);
            events.push(EventInfo {
                number,
                name: name.iter().map(|&byte| char::from(byte)).collect(),
                measures: properties & DAQ != 0,
                stimulates: properties & STIM != 0,
                cycle: match unit {
                    0..=9 => Duration::from_nanos(cycle * 10_u64.pow(unit.into())),
                    _ => Duration::ZERO,
                },
            });
        }
        Ok(events)
    }

    /// Starts to measure these signals. The slave sends each at its event, by itself.
    ///
    /// Signals of one event are measured at the same moment. How many fit depends on the slave.
    ///
    /// # Errors
    ///
    /// [`XcpError::Invalid`] if the slave has too few lists or no room for them, and those of
    /// [`Xcp::command`].
    pub fn measure(&mut self, signals: &[Signal], config: &DaqConfig) -> Result<Daq<'_, T>> {
        if signals.is_empty() && config.stimuli.is_empty() {
            return Err(XcpError::invalid("there is nothing to measure"));
        }
        if !config.stimuli.is_empty() && !self.info.resources.contains(Resources::STIM) {
            return Err(XcpError::invalid("the slave can't be stimulated"));
        }
        let info = self.daq_info()?;
        let mut clock = Clock::default();
        if config.timestamps || info.timestamp_fixed {
            clock.size = info.timestamp_size;
            clock.tick = info.tick.unwrap_or_default();
        }
        if !matches!(clock.size, 0 | 1 | 2 | 4) {
            return Err(XcpError::malformed(
                "the slave's times have an unknown size",
            ));
        }
        let (mut lists, mut stim_lists) = self.plan(signals, &config.stimuli, &info, clock.size)?;
        if info.dynamic {
            self.allocate(&lists, &stim_lists)?;
        } else {
            for list in lists.iter().chain(&stim_lists) {
                let [a, b] = self.word_bytes(list.number);
                self.command(&[Command::CLEAR_DAQ_LIST.0, 0, a, b])?;
            }
        }
        for list in lists.iter().chain(&stim_lists) {
            self.write_list(list)?;
        }
        let mut stim_values = Vec::new();
        for signal in &config.stimuli {
            // So that changing one leaves the others as they are.
            stim_values.push(self.read_at(signal.address, signal.extension, signal.size)?);
        }
        let mode = if clock.size > 0 { 0x10 } else { 0 };
        let prescaler = config.prescaler.max(1);
        for list in &mut lists {
            self.select(list, mode, prescaler, config.priority)?;
        }
        for list in &mut stim_lists {
            self.select(list, 0x02, 1, config.priority)?;
        }
        if info.id == IdField::Absolute {
            for list in lists.iter().chain(&stim_lists) {
                if usize::from(list.first_pid) + list.packets.len() > usize::from(SERVICE) {
                    return Err(XcpError::invalid(
                        "the slave has no numbers for more packets",
                    ));
                }
            }
        }
        self.packets.clear();
        self.dropped = 0;
        self.stim_timeout = false;
        self.measuring = true;
        let lost_before = self.transport.lost();
        let mut daq = Daq {
            xcp: self,
            signals: signals.to_vec(),
            lists,
            stimuli: config.stimuli.clone(),
            stim_values,
            stim_lists,
            id: info.id,
            clock,
            lost: 0,
            lost_before,
            running: true,
        };
        daq.xcp.command(&[Command::START_STOP_SYNCH.0, 1])?;
        daq.send_stimuli(None)?;
        Ok(daq)
    }

    /// Which list takes which signals.
    fn plan(
        &mut self,
        signals: &[Signal],
        stimuli: &[Signal],
        info: &DaqInfo,
        time: usize,
    ) -> Result<(Vec<List>, Vec<List>)> {
        let mut fixed = if info.dynamic {
            Vec::new()
        } else {
            self.fixed_lists(info)?
        };
        let mut next = u16::from(info.predefined);
        let mut place = |all: &[Signal], stim: bool| -> Result<Vec<List>> {
            let mut lists = Vec::new();
            let (unit, max_entry) = if stim {
                info.stim_entry
            } else {
                info.daq_entry
            };
            let rest = self.info.max_dto - info.id.len().min(self.info.max_dto);
            let mut room = Room {
                first: rest.saturating_sub(if stim { 0 } else { time }),
                rest,
                max_entry: max_entry.min(255 * self.info.granularity),
                granularity: unit,
                address_granularity: self.info.granularity,
                max_entries: 255,
            };
            if stim {
                let unit = unit.max(self.info.granularity);
                if all.iter().any(|signal| signal.size % unit != 0) {
                    let text = format!("only multiples of {unit} bytes can be stimulated");
                    return Err(XcpError::invalid(text));
                }
            }
            for (event, chosen) in by_event(all)? {
                if info.dynamic {
                    let packets = pack(all, &chosen, room, |size| size)?;
                    if packets.len() > 255 || (info.lists != 0 && next >= info.lists) {
                        return Err(XcpError::invalid("the slave can't measure so much"));
                    }
                    lists.push(List::new(next, event, chosen, packets));
                    next += 1;
                    continue;
                }
                let mut found = None;
                for (i, list) in fixed.iter().enumerate() {
                    let able = if stim { list.stimulates } else { list.measures };
                    if !able || list.event.is_some_and(|fixed| fixed != event) {
                        continue;
                    }
                    room.max_entries = list.entries.min(255);
                    if room.max_entries == 0 {
                        continue;
                    }
                    let packets = pack(all, &chosen, room, |size| size)?;
                    if packets.len() <= list.packets {
                        found = Some((i, packets));
                        break;
                    }
                }
                let Some((i, packets)) = found else {
                    let text = format!("the slave has no list that can take all of event {event}");
                    return Err(XcpError::invalid(text));
                };
                lists.push(List::new(fixed.remove(i).number, event, chosen, packets));
            }
            Ok(lists)
        };
        Ok((place(signals, false)?, place(stimuli, true)?))
    }

    fn fixed_lists(&mut self, info: &DaqInfo) -> Result<Vec<FixedList>> {
        let mut lists = Vec::new();
        for number in u16::from(info.predefined)..info.lists {
            let [a, b] = self.word_bytes(number);
            let answer = self.command(&[Command::GET_DAQ_LIST_INFO.0, 0, a, b])?;
            let &[properties, packets, entries, a, b] = array(&answer)?;
            if properties & 1 == 0 {
                lists.push(FixedList {
                    number,
                    packets: packets.into(),
                    entries: entries.into(),
                    event: (properties & 2 != 0).then(|| self.word([a, b])),
                    measures: properties & DAQ != 0,
                    stimulates: properties & STIM != 0,
                });
            }
        }
        Ok(lists)
    }

    fn allocate(&mut self, lists: &[List], stim_lists: &[List]) -> Result<()> {
        self.command(&[Command::FREE_DAQ.0])?;
        let count = u16::try_from(lists.len() + stim_lists.len());
        let [a, b] = self.word_bytes(count.unwrap_or(u16::MAX));
        self.command(&[Command::ALLOC_DAQ.0, 0, a, b])?;
        let all = || lists.iter().chain(stim_lists);
        for list in all() {
            let [a, b] = self.word_bytes(list.number);
            self.command(&[Command::ALLOC_ODT.0, 0, a, b, low(list.packets.len())])?;
        }
        for list in all() {
            let [a, b] = self.word_bytes(list.number);
            for (i, entries) in list.packets.iter().enumerate() {
                let entries = low(entries.len());
                self.command(&[Command::ALLOC_ODT_ENTRY.0, 0, a, b, low(i), entries])?;
            }
        }
        Ok(())
    }

    fn write_list(&mut self, list: &List) -> Result<()> {
        let [n0, n1] = self.word_bytes(list.number);
        for (i, entries) in list.packets.iter().enumerate() {
            for (j, entry) in entries.iter().enumerate() {
                // The slave moves on by itself, but not if a command had to be repeated.
                let (packet, entry_number) = (low(i), low(j));
                self.command(&[Command::SET_DAQ_PTR.0, 0, n0, n1, packet, entry_number])?;
                let size = low(entry.size / self.info.granularity);
                let [a, b, c, d] = self.long_bytes(entry.address);
                // 0xFF: all bits.
                let write = Command::WRITE_DAQ.0;
                self.command(&[write, 0xFF, size, entry.extension, a, b, c, d])?;
            }
        }
        Ok(())
    }

    fn select(&mut self, list: &mut List, mode: u8, prescaler: u8, priority: u8) -> Result<()> {
        let [a, b] = self.word_bytes(list.number);
        let [c, d] = self.word_bytes(list.event);
        self.command(&[
            Command::SET_DAQ_LIST_MODE.0,
            mode,
            a,
            b,
            c,
            d,
            prescaler,
            priority,
        ])?;
        let answer = self.command(&[Command::START_STOP_DAQ_LIST.0, 2, a, b])?;
        list.first_pid = answer.first().copied().unwrap_or_default();
        Ok(())
    }

    /// The slave's clock now, in ticks of [`DaqInfo::tick`].
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn daq_clock(&mut self) -> Result<u32> {
        let answer = self.command(&[Command::GET_DAQ_CLOCK.0])?;
        let &[_, _, _, a, b, c, d] = array(&answer)?;
        Ok(self.long([a, b, c, d]))
    }
}

impl<T: Transport> Daq<'_, T> {
    /// The next sample of any event, waiting at most `timeout`. `Ok(None)` means that it ran out.
    ///
    /// # Errors
    ///
    /// If receiving fails.
    pub fn next(&mut self, timeout: Duration) -> Result<Option<Sample>> {
        let start = Instant::now();
        loop {
            if std::mem::take(&mut self.xcp.stim_timeout) {
                self.send_stimuli(None)?;
            }
            let left = timeout.saturating_sub(start.elapsed());
            let (timestamp, packet) = match self.xcp.packets.pop_front() {
                Some(packet) => packet,
                None => match self.xcp.transport.recv(left)? {
                    Some(packet) => packet,
                    None => return Ok(None),
                },
            };
            if packet.first().is_none_or(|&id| id >= SERVICE) {
                self.xcp.keep(timestamp, packet);
            } else if let Some((list, raw)) = self.on_packet(&packet) {
                return Ok(Some(Sample {
                    event: self.lists[list].event,
                    timestamp,
                    time: self.clock.time(raw.ticks, timestamp),
                    signals: self.lists[list].signals.clone(),
                    values: raw.values,
                }));
            }
            // Packets of others may come without a pause.
            if left.is_zero() && self.xcp.packets.is_empty() {
                return Ok(None);
            }
        }
    }

    fn on_packet(&mut self, packet: &[u8]) -> Option<(usize, crate::daq::Raw)> {
        let big_endian = self.xcp.info.big_endian;
        let (number, list, mut data) = self.id.decode(packet, big_endian)?;
        let (index, number) = self.lists.iter().enumerate().find_map(|(i, l)| {
            let number = match list {
                Some(list) => (list == l.number).then_some(number),
                None => number.checked_sub(l.first_pid),
            }?;
            (usize::from(number) < l.packets.len()).then_some((i, usize::from(number)))
        })?;
        let mut ticks = None;
        if number == 0 && self.clock.size > 0 {
            let (time, rest) = data.split_at_checked(self.clock.size)?;
            let value = |ticks: u32, byte: &u8| ticks << 8 | u32::from(*byte);
            ticks = Some(if big_endian {
                time.iter().fold(0, value)
            } else {
                time.iter().rev().fold(0, value)
            });
            data = rest;
        }
        let list = &mut self.lists[index];
        let raw = list.on_packet(number, ticks, data, &self.signals, &mut self.lost)?;
        Some((index, raw))
    }

    /// Measures for this long, and returns a table for each event.
    ///
    /// # Errors
    ///
    /// If receiving fails.
    pub fn record(&mut self, duration: Duration) -> Result<Vec<Table>> {
        let start = Instant::now();
        let mut recorder = Recorder::new(&self.lists, &self.signals);
        loop {
            let left = duration.saturating_sub(start.elapsed());
            if left.is_zero() {
                return Ok(recorder.finish());
            }
            if let Some(sample) = self.next(left)? {
                recorder.push(&sample);
            }
        }
    }

    /// The signals that are measured, as given to [`Xcp::measure`].
    pub fn signals(&self) -> &[Signal] {
        &self.signals
    }

    /// What didn't arrive so far.
    pub fn lost(&self) -> Lost {
        Lost {
            samples: self.lost,
            packets: self.xcp.transport.lost() - self.lost_before + self.xcp.dropped,
        }
    }

    /// The connection, to read and write while measuring. Samples that arrive meanwhile are kept.
    pub const fn xcp(&mut self) -> &mut Xcp<T> {
        self.xcp
    }

    /// Sends a new value for one of [`DaqConfig::stimuli`]. The slave takes it at the event.
    ///
    /// # Errors
    ///
    /// [`XcpError::Invalid`] if there is no such signal, or the value has another size.
    pub fn stimulate(&mut self, name: &str, value: &[u8]) -> Result<()> {
        let index = self.stimuli.iter().position(|signal| signal.name == name);
        let index = index.ok_or_else(|| XcpError::invalid(format!("{name} isn't stimulated")))?;
        let size = self.stimuli[index].size;
        if value.len() != size {
            return Err(XcpError::invalid(format!("{name} has {size} bytes")));
        }
        self.stim_values[index].copy_from_slice(value);
        self.send_stimuli(Some(index))
    }

    /// Sends the lists that have this signal, or all.
    fn send_stimuli(&mut self, signal: Option<usize>) -> Result<()> {
        for list in &self.stim_lists {
            if signal.is_some_and(|signal| !list.signals.contains(&signal)) {
                continue;
            }
            for (i, entries) in list.packets.iter().enumerate() {
                let big_endian = self.xcp.info.big_endian;
                let first = list.first_pid;
                let mut packet = self.id.encode(first, low(i), list.number, big_endian);
                for entry in entries {
                    let value = &self.stim_values[entry.signal];
                    packet.extend_from_slice(&value[entry.offset..entry.offset + entry.size]);
                }
                self.xcp.transport.send(&packet)?;
            }
        }
        Ok(())
    }

    /// Stops measuring.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn stop(mut self) -> Result<()> {
        self.end()
    }

    fn end(&mut self) -> Result<()> {
        self.running = false;
        self.xcp.measuring = false;
        self.xcp.packets.clear();
        self.xcp
            .command(&[Command::START_STOP_SYNCH.0, 0])
            .map(drop)
    }
}

impl<T: Transport> Drop for Daq<'_, T> {
    fn drop(&mut self) {
        if self.running {
            if let Err(e) = self.end() {
                log::warn!("the measurement couldn't be stopped: {e}");
            }
        }
    }
}
