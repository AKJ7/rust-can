//! Reads MF4 files: finds the records that hold frames, and turns them into messages.

use std::collections::{BTreeMap, HashSet, VecDeque};
use std::io::{self, Read, Seek, SeekFrom};

use canbus_core::lin::{Checksum, LinError, LinErrorKind, LinEvent, LinFrame, LinId, LinMessage};
use canbus_core::{
    DataFrame, Direction, Error, ErrorClass, ErrorFrame, ErrorKind, FdFrame, Frame, Message,
    ProtocolViolation, RemoteFrame, Result, Timestamp, TimestampSource, frame::dlc_to_len,
};
use chrono::{DateTime, Local, TimeZone as _};
use flate2::read::ZlibDecoder;

use super::{
    BIG_ENDIAN, BUS_EVENT, DEFLATE, FINISHED, FLOAT, FLOAT_BIG_ENDIAN, HEADER_SIZE, ID_SIZE, Kind,
    LENGTH_MISSING, LOCAL_TIME, MASTER, TRANSPOSED, UNFINISHED, VARIABLE, VARIABLE_LENGTH,
};
use crate::Entry;
use crate::reader::failed;
use crate::text::{LineError, make_id};

/// The largest block that describes something, and the largest compressed one, in bytes.
/// Real ones are a lot smaller.
const MAX_DESCRIPTION: u64 = 16 << 20;
const MAX_UNPACKED: u64 = 256 << 20;
/// How much is read at once of data that is not compressed.
const PIECE: u64 = 64 * 1024;
/// How many frames may wait for their data, which some files have in later records.
const MAX_WAITING: usize = 1 << 20;

pub(crate) trait Input: Read + Seek + Send {}
impl<T: Read + Seek + Send> Input for T {}

struct Source {
    input: Box<dyn Input>,
    size: u64,
}

/// A block without its data.
struct Block {
    kind: [u8; 4],
    links: Vec<u64>,
    data_at: u64,
    data_size: u64,
}

impl Block {
    fn link(&self, number: usize) -> u64 {
        self.links.get(number).copied().unwrap_or(0)
    }
}

impl Source {
    /// `None` if the file ends before.
    fn bytes(&mut self, at: u64, size: u64) -> io::Result<Option<Vec<u8>>> {
        if at.checked_add(size).is_none_or(|end| end > self.size) {
            return Ok(None);
        }
        let Ok(size) = usize::try_from(size) else {
            return Ok(None);
        };
        let mut bytes = vec![0; size];
        self.input.seek(SeekFrom::Start(at))?;
        self.input.read_exact(&mut bytes)?;
        Ok(Some(bytes))
    }

    /// `None` if there is no block there.
    fn block(&mut self, at: u64) -> io::Result<Option<Block>> {
        if at < ID_SIZE as u64 {
            return Ok(None);
        }
        let Some(header) = self.bytes(at, HEADER_SIZE as u64)? else {
            return Ok(None);
        };
        let kind = [header[0], header[1], header[2], header[3]];
        let count = unsigned(&header[16..24]);
        let size = count.saturating_mul(8);
        if !kind.starts_with(b"##") || size > MAX_DESCRIPTION {
            return Ok(None);
        }
        let links_at = at + HEADER_SIZE as u64;
        let Some(links) = self.bytes(links_at, size)? else {
            return Ok(None);
        };
        Ok(Some(Block {
            kind,
            links: links.chunks_exact(8).map(unsigned).collect(),
            data_at: links_at + size,
            data_size: unsigned(&header[8..16]).saturating_sub(HEADER_SIZE as u64 + size),
        }))
    }

    /// A block of this type that describes something, with its data.
    fn description(&mut self, at: u64, kind: [u8; 4]) -> io::Result<Option<(Block, Vec<u8>)>> {
        let Some(block) = self.block(at)? else {
            return Ok(None);
        };
        if block.kind != kind || block.data_size > MAX_DESCRIPTION {
            return Ok(None);
        }
        let data = self.bytes(block.data_at, block.data_size)?;
        Ok(data.map(|data| (block, data)))
    }

    fn text(&mut self, at: u64) -> io::Result<String> {
        let text = self.description(at, *b"##TX")?;
        let bytes = text.map(|(_, data)| data).unwrap_or_default();
        let end = bytes.iter().position(|b| *b == 0).unwrap_or(bytes.len());
        Ok(String::from_utf8_lossy(&bytes[..end]).into_owned())
    }
}

/// A number of up to 8 bytes, the lowest first.
fn unsigned(bytes: &[u8]) -> u64 {
    bytes.iter().rev().fold(0, |n, b| n << 8 | u64::from(*b))
}

fn u16_at(data: &[u8], at: usize) -> u16 {
    u16::try_from(number_at(data, at, 2)).unwrap_or(0)
}

/// 0 if the data ends before.
fn number_at(data: &[u8], at: usize, size: usize) -> u64 {
    data.get(at..at + size).map_or(0, unsigned)
}

/// A stretch of the data of a channel group or a signal.
#[derive(Clone, Copy)]
struct Stretch {
    /// Where it starts among all the data.
    start: u64,
    size: u64,
    /// Where it is in the file, and how much of that.
    at: u64,
    stored: u64,
    packing: Packing,
}

#[derive(Clone, Copy, PartialEq)]
enum Packing {
    None,
    Deflate,
    /// Deflated after transposing records of this many bytes.
    Transposed(usize),
}

/// The data that one or more blocks have, as if it were in one piece.
#[derive(Default)]
struct Data {
    stretches: Vec<Stretch>,
    size: u64,
    window: Vec<u8>,
    window_start: u64,
}

impl Data {
    /// Adds what a link leads to: a block of data, or a list of them. Returns whether all
    /// of it is there.
    fn add(&mut self, source: &mut Source, at: u64) -> io::Result<bool> {
        if at == 0 {
            return Ok(true);
        }
        let Some(block) = source.block(at)? else {
            return Ok(false);
        };
        let mut list = match &block.kind {
            b"##HL" => block.link(0),
            b"##DL" => at,
            _ => return self.add_block(source, &block),
        };
        let mut visited = HashSet::new();
        while list != 0 {
            let Some(block) = source.block(list)?.filter(|b| b.kind == *b"##DL") else {
                return Ok(false);
            };
            if !visited.insert(list) {
                return Ok(false);
            }
            for at in block.links.iter().skip(1).filter(|at| **at != 0) {
                let Some(block) = source.block(*at)? else {
                    return Ok(false);
                };
                if !self.add_block(source, &block)? {
                    return Ok(false);
                }
            }
            list = block.link(0);
        }
        Ok(true)
    }

    fn add_block(&mut self, source: &mut Source, block: &Block) -> io::Result<bool> {
        let mut stretch = Stretch {
            start: self.size,
            size: block.data_size,
            at: block.data_at,
            stored: block.data_size,
            packing: Packing::None,
        };
        let mut complete = true;
        match &block.kind {
            b"##DT" | b"##SD" | b"##RD" => {
                let there = source.size.saturating_sub(block.data_at);
                complete = stretch.size <= there;
                stretch.size = stretch.size.min(there);
                stretch.stored = stretch.size;
            }
            b"##DZ" => {
                let Some(head) = source.bytes(block.data_at, 24)? else {
                    return Ok(false);
                };
                stretch.packing = match head[2] {
                    DEFLATE => Packing::Deflate,
                    TRANSPOSED => {
                        Packing::Transposed(usize::try_from(unsigned(&head[4..8])).unwrap_or(0))
                    }
                    _ => return Ok(false),
                };
                stretch.size = unsigned(&head[8..16]);
                stretch.at += 24;
                stretch.stored = unsigned(&head[16..24]);
                let end = stretch.at.checked_add(stretch.stored);
                if stretch.size > MAX_UNPACKED || end.is_none_or(|end| end > source.size) {
                    return Ok(false);
                }
            }
            _ => return Ok(false),
        }
        self.size += stretch.size;
        self.stretches.push(stretch);
        Ok(complete)
    }

    fn window_end(&self) -> u64 {
        self.window_start + self.window.len() as u64
    }

    /// Some of the data. `None` if it ends before, or is damaged there.
    fn get(&mut self, source: &mut Source, at: u64, size: usize) -> io::Result<Option<&[u8]>> {
        let Some(end) = at.checked_add(size as u64).filter(|end| *end <= self.size) else {
            return Ok(None);
        };
        if at < self.window_start || at > self.window_end() {
            self.window.clear();
            self.window_start = at;
        }
        while self.window_end() < end {
            // What comes before is not needed again soon.
            let passed = usize::try_from(at.saturating_sub(self.window_start)).unwrap_or(0);
            self.window.drain(..passed.min(self.window.len()));
            self.window_start += passed as u64;
            if !self.extend_window(source)? {
                // Nothing after this can be read either.
                self.size = self.window_end();
                return Ok(None);
            }
        }
        let from = usize::try_from(at - self.window_start).unwrap_or(0);
        Ok(self.window.get(from..from + size))
    }

    fn extend_window(&mut self, source: &mut Source) -> io::Result<bool> {
        let from = self.window_end();
        let number = self.stretches.partition_point(|s| s.start + s.size <= from);
        let Some(stretch) = self.stretches.get(number).copied() else {
            return Ok(false);
        };
        let skipped = from - stretch.start;
        if stretch.packing == Packing::None {
            let size = (stretch.size - skipped).min(PIECE);
            let Some(bytes) = source.bytes(stretch.at + skipped, size)? else {
                return Ok(false);
            };
            self.window.extend(bytes);
            return Ok(true);
        }
        let Some(packed) = source.bytes(stretch.at, stretch.stored)? else {
            return Ok(false);
        };
        let mut bytes = Vec::new();
        let unpacked = ZlibDecoder::new(&packed[..])
            .take(stretch.size)
            .read_to_end(&mut bytes);
        if unpacked.is_err() || bytes.len() as u64 != stretch.size {
            return Ok(false);
        }
        if let Packing::Transposed(columns) = stretch.packing {
            bytes = transpose_back(&bytes, columns);
        }
        // The window can only start in the middle of this block when it is empty.
        self.window
            .extend_from_slice(&bytes[usize::try_from(skipped).unwrap_or(0)..]);
        Ok(true)
    }
}

/// Turns columns back into rows of this many bytes. What didn't fill a row was left as it is.
fn transpose_back(bytes: &[u8], columns: usize) -> Vec<u8> {
    let rows = bytes.len().checked_div(columns).unwrap_or(0);
    let mut result = Vec::with_capacity(bytes.len());
    for row in 0..rows {
        result.extend((0..columns).map(|column| bytes[column * rows + row]));
    }
    result.extend_from_slice(&bytes[rows * columns..]);
    result
}

/// Where a record has a value.
#[derive(Clone, Copy)]
struct Field {
    data_type: u8,
    byte: usize,
    bit: u8,
    bits: u32,
    /// The bit, counted from the start of the record, that says that the value is invalid.
    invalid_bit: Option<usize>,
}

impl Field {
    /// Its bytes, unless it is invalid.
    fn bytes<'a>(&self, record: &'a [u8]) -> Option<&'a [u8]> {
        if let Some(bit) = self.invalid_bit {
            if record.get(bit / 8)? >> (bit % 8) & 1 != 0 {
                return None;
            }
        }
        let size = (u32::from(self.bit).checked_add(self.bits)?).div_ceil(8);
        let end = self.byte.checked_add(usize::try_from(size).ok()?)?;
        record.get(self.byte..end)
    }

    fn number(&self, record: &[u8]) -> Option<u64> {
        if self.bits == 0 || self.bits > 64 || self.bit > 7 {
            return None;
        }
        let add = |n: u128, b: &u8| n << 8 | u128::from(*b);
        let bytes = self.bytes(record)?;
        let value = if self.data_type == BIG_ENDIAN || self.data_type == BIG_ENDIAN + 2 {
            bytes.iter().fold(0, add)
        } else {
            bytes.iter().rev().fold(0, add)
        };
        u64::try_from(value >> self.bit & ((1 << self.bits) - 1)).ok()
    }

    #[allow(clippy::cast_precision_loss)] // times don't need more
    fn float(&self, record: &[u8]) -> Option<f64> {
        if !matches!(self.data_type, FLOAT | FLOAT_BIG_ENDIAN) {
            return self.number(record).map(|n| n as f64);
        }
        let mut bytes = self.bytes(record)?.to_vec();
        if self.data_type == FLOAT_BIG_ENDIAN {
            bytes.reverse();
        }
        match bytes.len() {
            4 => Some(f32::from_le_bytes(bytes.try_into().ok()?).into()),
            8 => Some(f64::from_le_bytes(bytes.try_into().ok()?)),
            _ => None,
        }
    }
}

/// Where the data bytes of a frame are.
enum Payload {
    Record(Field),
    /// In data of their own, at the position that the record has.
    Signal(Field, Data),
    /// In records of another channel group, given by its place in the list.
    Group(Field, usize),
}

/// How the records of a channel group with frames look.
struct Layout {
    kind: Kind,
    time: Field,
    /// Seconds are `factor * value + offset`.
    factor: f64,
    offset: f64,
    /// By the last part of their names, such as `DLC`.
    fields: BTreeMap<String, Field>,
    payload: Option<Payload>,
}

enum Content {
    Frames(Box<Layout>),
    /// Data of the frames in another channel group, by position.
    Variable {
        waiting: BTreeMap<u64, Vec<u8>>,
        next: u64,
        used: bool,
    },
    /// Anything else, which is passed over.
    Other,
}

struct Group {
    id: u64,
    size: usize,
    content: Content,
}

/// A data group: records of one or more channel groups.
struct DataGroup {
    data: Data,
    at: u64,
    id_size: usize,
    groups: Vec<Group>,
    /// How many records are left, if the file tells.
    left: Option<u64>,
    /// Messages that wait for their data: the channel group and position that has it.
    waiting: VecDeque<(Waiting, Option<(usize, u64)>)>,
    jumped: bool,
}

/// A message without its data.
#[allow(clippy::struct_excessive_bools)] // as the format has them
struct Waiting {
    kind: Kind,
    time: Timestamp,
    id: u32,
    extended: bool,
    fd: bool,
    brs: bool,
    esi: bool,
    dlc: Option<u8>,
    size: Option<usize>,
    error: u64,
    checksum: Option<u8>,
    checksum_type: Option<u64>,
    channel: Option<u32>,
    direction: Direction,
    data: Vec<u8>,
}

pub(crate) struct Reader {
    source: Source,
    name: String,
    start: u64,
    groups: Vec<DataGroup>,
    /// The next message of each group. Files have them ordered by time only within a group.
    next: Vec<Option<Entry>>,
    damaged: u64,
}

impl Reader {
    pub(crate) fn new(mut input: Box<dyn Input>, name: String) -> Result<Self> {
        let size = input
            .seek(SeekFrom::End(0))
            .map_err(|e| failed(&name, "reading failed", e))?;
        let mut reader = Self {
            source: Source { input, size },
            name,
            start: 0,
            groups: Vec::new(),
            next: Vec::new(),
            damaged: 0,
        };
        reader.open()?;
        for number in 0..reader.groups.len() {
            let msg = reader.read_group(number)?;
            reader.next.push(msg);
        }
        Ok(reader)
    }

    pub(crate) fn start(&self) -> u64 {
        self.start
    }

    pub(crate) fn damaged(&self) -> u64 {
        self.damaged
    }

    /// The earliest message that was not returned yet.
    pub(crate) fn next_entry(&mut self) -> Result<Option<Entry>> {
        let times = self.next.iter().enumerate();
        let earliest = times
            .filter_map(|(number, msg)| Some((msg.as_ref()?.timestamp().as_nanos(), number)))
            .min();
        let Some((_, number)) = earliest else {
            return Ok(None);
        };
        let following = self.read_group(number)?;
        Ok(std::mem::replace(&mut self.next[number], following))
    }

    /// Goes to the last records before this time, where that is possible without reading what
    /// is before them.
    pub(crate) fn jump(&mut self, target: u64) -> Result<()> {
        for number in 0..self.groups.len() {
            self.groups[number]
                .jump(&mut self.source, self.start, target)
                .map_err(|e| failed(&self.name, "reading failed", e))?;
            // `None` stays if the group has ended.
            if self.groups[number].jumped {
                self.next[number] = self.read_group(number)?;
            }
        }
        Ok(())
    }

    fn read_group(&mut self, number: usize) -> Result<Option<Entry>> {
        let group = &mut self.groups[number];
        loop {
            let next = group
                .next_message(&mut self.source, self.start)
                .map_err(|e| failed(&self.name, "reading failed", e))?;
            match next {
                Next::Message(msg) => return Ok(Some(msg)),
                Next::Damaged(why) => {
                    self.damaged += 1;
                    log::warn!("{}: skipped, as {why}", self.name);
                }
                Next::End => return Ok(None),
            }
        }
    }

    fn damage(&mut self, what: &str) {
        self.damaged += 1;
        log::warn!("{}: {what}", self.name);
    }

    fn open(&mut self) -> Result<()> {
        let invalid =
            |name: &str, why: &str| Error::new(ErrorKind::InvalidInput, format!("{name}: {why}"));
        let failed = |name: &str, e| failed(name, "reading failed", e);
        let id = self
            .source
            .bytes(0, ID_SIZE as u64)
            .map_err(|e| failed(&self.name, e))?
            .filter(|id| id.starts_with(FINISHED) || id.starts_with(UNFINISHED))
            .ok_or_else(|| invalid(&self.name, "it is no MDF file"))?;
        let version = u16_at(&id, 28);
        if version < 400 {
            return Err(Error::new(
                ErrorKind::Unsupported,
                format!(
                    "{}: it is of MDF version {}.{:02}, and only 4 can be read",
                    self.name,
                    version / 100,
                    version % 100
                ),
            ));
        }
        let missing = if id.starts_with(UNFINISHED) {
            Some(u16_at(&id, 60))
        } else {
            None
        };
        let (header, data) = self
            .source
            .description(ID_SIZE as u64, *b"##HD")
            .map_err(|e| failed(&self.name, e))?
            .ok_or_else(|| invalid(&self.name, "the header is damaged"))?;
        self.start = start_time(&data);
        self.find_groups(header.link(0), missing)
            .map_err(|e| failed(&self.name, e))
    }

    fn find_groups(&mut self, first: u64, missing: Option<u16>) -> io::Result<()> {
        let mut visited = HashSet::new();
        let mut at = first;
        while at != 0 {
            let group = self.source.description(at, *b"##DG")?;
            let Some((group, data)) = group.filter(|_| visited.insert(at)) else {
                self.damage("the list of data groups is damaged");
                break;
            };
            at = group.link(0);
            let id_size = usize::from(data.first().copied().unwrap_or(0));
            let groups = self.channel_groups(group.link(1), &mut visited)?;
            let frames = |g: &(Group, u64)| matches!(g.0.content, Content::Frames(_));
            if !groups.iter().any(frames) {
                continue;
            }
            if id_size > 8 || (id_size == 0 && groups.len() > 1) {
                self.damage("the type of its records is damaged");
                continue;
            }
            let mut records = Data::default();
            let complete = records.add(&mut self.source, group.link(2))?;
            // An unfinished file doesn't say how many there are.
            let left = match (&groups[..], missing) {
                ([(_, count)], None) => Some(*count),
                _ => None,
            };
            if !complete && missing.is_none() {
                self.damage("some of the data is missing");
            }
            self.groups.push(DataGroup {
                data: records,
                at: 0,
                id_size,
                groups: groups.into_iter().map(|(group, _)| group).collect(),
                left,
                waiting: VecDeque::new(),
                jumped: false,
            });
        }
        if missing.is_some_and(|m| m & LENGTH_MISSING != 0) {
            self.extend_last();
        }
        Ok(())
    }

    /// Lets the last data block reach to the end of the file, as it says nothing useful
    /// about its length.
    fn extend_last(&mut self) {
        let last = |g: &DataGroup| g.data.stretches.last().map_or(0, |s| s.at);
        let Some(group) = self.groups.iter_mut().max_by_key(|g| last(g)) else {
            return;
        };
        if let Some(stretch) = group.data.stretches.last_mut() {
            if stretch.packing == Packing::None {
                stretch.size = self.source.size.saturating_sub(stretch.at);
                stretch.stored = stretch.size;
                group.data.size = stretch.start + stretch.size;
            }
        }
    }

    /// The channel groups of a data group, each with the number of its records.
    fn channel_groups(
        &mut self,
        first: u64,
        visited: &mut HashSet<u64>,
    ) -> io::Result<Vec<(Group, u64)>> {
        let mut groups = Vec::new();
        let mut places = Vec::new();
        let mut at = first;
        while at != 0 {
            let group = self.source.description(at, *b"##CG")?;
            let Some((block, data)) = group.filter(|_| visited.insert(at)) else {
                self.damage("the list of channel groups is damaged");
                break;
            };
            places.push(at);
            at = block.link(0);
            let flags = u16_at(&data, 16);
            let size = usize::try_from(number_at(&data, 24, 4)).unwrap_or(0);
            let invalid = usize::try_from(number_at(&data, 28, 4)).unwrap_or(0);
            let content = if flags & VARIABLE_LENGTH != 0 {
                Content::Variable {
                    waiting: BTreeMap::new(),
                    next: 0,
                    used: false,
                }
            } else if flags & BUS_EVENT != 0 {
                let mut channels = Vec::new();
                self.channels(block.link(1), size, visited, &mut channels)?;
                match self.layout(channels)? {
                    Some(layout) => Content::Frames(Box::new(layout)),
                    None => Content::Other,
                }
            } else {
                Content::Other
            };
            let group = Group {
                id: number_at(&data, 0, 8),
                size: size + invalid,
                content,
            };
            groups.push((group, number_at(&data, 8, 8)));
        }
        // Data in another channel group is linked by its position in the file.
        for number in 0..groups.len() {
            let Content::Frames(layout) = &mut groups[number].0.content else {
                continue;
            };
            let Some(Payload::Group(_, target)) = &mut layout.payload else {
                continue;
            };
            let place = places.iter().position(|at| *at == *target as u64);
            if let Some(place) = place {
                *target = place;
                if let Content::Variable { used, .. } = &mut groups[place].0.content {
                    *used = true;
                    continue;
                }
            }
            self.damage("the data of its frames is missing");
            if let Content::Frames(layout) = &mut groups[number].0.content {
                layout.payload = None;
            }
        }
        Ok(groups)
    }

    /// Collects a list of channels, with those that they consist of.
    fn channels(
        &mut self,
        first: u64,
        record_size: usize,
        visited: &mut HashSet<u64>,
        channels: &mut Vec<Channel>,
    ) -> io::Result<()> {
        let mut lists = vec![first];
        while let Some(mut at) = lists.pop() {
            while at != 0 {
                let channel = self.source.description(at, *b"##CN")?;
                let Some((block, data)) = channel.filter(|_| visited.insert(at)) else {
                    // It may consist of something else than channels.
                    break;
                };
                at = block.link(0);
                lists.push(block.link(1));
                let has_invalid_bit = number_at(&data, 12, 4) & 2 != 0;
                let invalid_bit = usize::try_from(number_at(&data, 16, 4)).unwrap_or(0);
                let field = Field {
                    data_type: data.get(2).copied().unwrap_or(0),
                    bit: data.get(3).copied().unwrap_or(0),
                    byte: usize::try_from(number_at(&data, 4, 4)).unwrap_or(0),
                    bits: u32::try_from(number_at(&data, 8, 4)).unwrap_or(0),
                    invalid_bit: has_invalid_bit
                        .then(|| record_size.saturating_mul(8).saturating_add(invalid_bit)),
                };
                channels.push(Channel {
                    name: self.source.text(block.link(2))?,
                    kind: data.first().copied().unwrap_or(0),
                    field,
                    conversion: block.link(4),
                    data: block.link(5),
                });
            }
        }
        Ok(())
    }

    /// What the channels say about the records, if they hold frames.
    fn layout(&mut self, channels: Vec<Channel>) -> io::Result<Option<Layout>> {
        let has = |kind: Kind| {
            let mut parts = channels.iter().flat_map(|c| c.name.split('.'));
            parts.any(|part| part == kind.name())
        };
        let Some(kind) = Kind::ALL.into_iter().find(|k| has(*k)) else {
            return Ok(None);
        };
        let Some(master) = channels.iter().find(|c| c.kind == MASTER) else {
            self.damage("its frames have no times");
            return Ok(None);
        };
        let (time, conversion) = (master.field, master.conversion);
        let (mut factor, mut offset) = (1.0, 0.0);
        if let Some((_, data)) = self.source.description(conversion, *b"##CC")? {
            // A linear one. Its values follow after 24 bytes.
            if data.first() == Some(&1) && data.len() >= 40 {
                offset = f64::from_bits(number_at(&data, 24, 8));
                factor = f64::from_bits(number_at(&data, 32, 8));
            }
        }
        let mut fields = BTreeMap::new();
        let mut payload = None;
        for channel in channels {
            let name = channel.name.rsplit('.').next().unwrap_or_default();
            if name != "DataBytes" {
                fields.insert(name.to_owned(), channel.field);
                continue;
            }
            payload = Some(if channel.kind != VARIABLE {
                Payload::Record(channel.field)
            } else if self
                .source
                .block(channel.data)?
                .is_some_and(|b| b.kind == *b"##CG")
            {
                Payload::Group(
                    channel.field,
                    usize::try_from(channel.data).unwrap_or(usize::MAX),
                )
            } else {
                let mut data = Data::default();
                if !data.add(&mut self.source, channel.data)? {
                    self.damage("some of the data of its frames is missing");
                }
                Payload::Signal(channel.field, data)
            });
        }
        Ok(Some(Layout {
            kind,
            time,
            factor,
            offset,
            fields,
            payload,
        }))
    }
}

struct Channel {
    name: String,
    kind: u8,
    field: Field,
    conversion: u64,
    data: u64,
}

/// When the recording started, in nanoseconds since the Unix epoch.
fn start_time(header: &[u8]) -> u64 {
    let nanos = number_at(header, 0, 8);
    let flags = header.get(12).copied().unwrap_or(0);
    if flags & LOCAL_TIME == 0 {
        return nanos;
    }
    // The local time of the computer that wrote it, which is taken as that of this one.
    let local = i64::try_from(nanos)
        .ok()
        .map(|nanos| DateTime::from_timestamp_nanos(nanos).naive_utc())
        .and_then(|time| Local.from_local_datetime(&time).earliest())
        .and_then(|time| time.timestamp_nanos_opt());
    local.and_then(|n| u64::try_from(n).ok()).unwrap_or(nanos)
}

enum Next {
    Message(Entry),
    Damaged(String),
    End,
}

impl DataGroup {
    /// The size of its records with their identifiers, if it is the same for all.
    fn stride(&self) -> Option<usize> {
        let first = self.groups.first()?.size;
        let same = |g: &Group| g.size == first && !matches!(g.content, Content::Variable { .. });
        let stride = self.id_size + first;
        (stride > 0 && self.groups.iter().all(same)).then_some(stride)
    }

    /// Goes to the last record before this time, if records can be passed over.
    fn jump(&mut self, source: &mut Source, start: u64, target: u64) -> io::Result<()> {
        /// How many records of other kinds, which have no time here, are read in a row.
        const TRIES: u64 = 1000;
        self.jumped = false;
        let Some(stride) = self.stride() else {
            return Ok(());
        };
        let stride = stride as u64;
        let total = self.left.map(|left| left + self.at / stride);
        let there = self.data.size / stride;
        let (mut low, mut high) = (0, total.unwrap_or(there).min(there));
        while high - low > 1 {
            let middle = low + (high - low) / 2;
            let mut time = None;
            for number in (middle..high).take(usize::try_from(TRIES).unwrap_or(1)) {
                time = self.time_at(source, number * stride, start)?;
                if time.is_some() {
                    break;
                }
            }
            match time {
                Some(time) if time < target => low = middle,
                // Later, or only others follow, or something is damaged.
                _ => high = middle,
            }
        }
        if low > 0 {
            self.at = low * stride;
            self.left = total.map(|total| total.saturating_sub(low));
            self.waiting.clear();
            self.jumped = true;
        }
        Ok(())
    }

    /// The time of the record at this position. `None` if it holds no frame.
    fn time_at(&mut self, source: &mut Source, at: u64, start: u64) -> io::Result<Option<u64>> {
        let Some(id) = self.data.get(source, at, self.id_size)?.map(unsigned) else {
            return Ok(None);
        };
        let group = if self.id_size == 0 {
            self.groups.first()
        } else {
            self.groups.iter().find(|g| g.id == id)
        };
        let Some(Group {
            size,
            content: Content::Frames(layout),
            ..
        }) = group
        else {
            return Ok(None);
        };
        let record = self.data.get(source, at + self.id_size as u64, *size)?;
        Ok(record.and_then(|record| layout.time(record, start)))
    }

    fn next_message(&mut self, source: &mut Source, start: u64) -> io::Result<Next> {
        loop {
            if let Some(next) = self.waited(false) {
                return Ok(next);
            }
            match self.read_record(source, start)? {
                None => {}
                Some(Next::End) => return Ok(self.waited(true).unwrap_or(Next::End)),
                Some(next) => return Ok(next),
            }
        }
    }

    /// The first message that waits, if its data is there now. At the end, it is an error
    /// if that is not so.
    fn waited(&mut self, end: bool) -> Option<Next> {
        let (_, data) = self.waiting.front()?;
        let mut found = None;
        if let Some((group, at)) = *data {
            if let Content::Variable { waiting, .. } = &mut self.groups[group].content {
                found = waiting.remove(&at);
            }
            if found.is_none() && !end && self.waiting.len() < MAX_WAITING {
                return None;
            }
        }
        let (mut msg, data) = self.waiting.pop_front()?;
        match (data, found) {
            (Some(_), None) => return Some(Next::Damaged("the data of a frame is missing".into())),
            (_, Some(found)) => msg.data = found,
            _ => {}
        }
        Some(match msg.build() {
            Ok(msg) => Next::Message(msg),
            Err(LineError::Skip(why)) => Next::Damaged(why.into_owned()),
            Err(LineError::Fatal(e)) => Next::Damaged(e.message().to_owned()),
        })
    }

    /// Reads a record. A message goes to those that wait.
    fn read_record(&mut self, source: &mut Source, start: u64) -> io::Result<Option<Next>> {
        if self.left == Some(0) {
            return Ok(Some(Next::End));
        }
        let mut number = 0;
        if self.id_size > 0 {
            let Some(id) = self.data.get(source, self.at, self.id_size)? else {
                return Ok(Some(Next::End));
            };
            let id = unsigned(id);
            let Some(group) = self.groups.iter().position(|g| g.id == id) else {
                // Where the next one starts is not known.
                self.left = Some(0);
                return Ok(Some(Next::Damaged(format!("record type {id} is unknown"))));
            };
            number = group;
            self.at += self.id_size as u64;
        }
        let group = &mut self.groups[number];
        if let Content::Variable {
            waiting,
            next,
            used,
        } = &mut group.content
        {
            let Some(size) = self.data.get(source, self.at, 4)?.map(unsigned) else {
                return Ok(Some(Next::End));
            };
            self.at += 4;
            if *used {
                let whole = usize::try_from(size).unwrap_or(usize::MAX);
                let Some(bytes) = self.data.get(source, self.at, whole)? else {
                    return Ok(Some(Next::End));
                };
                waiting.insert(*next, bytes[..whole.min(64)].to_vec());
                *next += 4 + size;
            }
            self.at += size;
            return Ok(None);
        }
        if group.size == 0 && self.id_size == 0 {
            return Ok(Some(Next::End));
        }
        let Some(record) = self.data.get(source, self.at, group.size)? else {
            return Ok(Some(Next::End));
        };
        self.at += group.size as u64;
        if let Some(left) = &mut self.left {
            *left -= 1;
        }
        let Content::Frames(layout) = &mut group.content else {
            return Ok(None);
        };
        let Some(mut msg) = layout.message(record, start) else {
            return Ok(Some(Next::Damaged(
                "the time of a frame is malformed".into(),
            )));
        };
        let mut elsewhere = None;
        match &mut layout.payload {
            None => {}
            Some(Payload::Record(field)) => {
                let bytes = field.bytes(record).unwrap_or_default();
                msg.data = bytes[..bytes.len().min(64)].to_vec();
            }
            Some(Payload::Group(field, group)) => {
                elsewhere = field.number(record).map(|at| (*group, at));
            }
            Some(Payload::Signal(field, data)) => {
                if let Some(at) = field.number(record) {
                    let size = data.get(source, at, 4)?.map(unsigned);
                    let size = size.and_then(|size| usize::try_from(size).ok());
                    let bytes = match size {
                        Some(size) => data.get(source, at.saturating_add(4), size)?,
                        None => None,
                    };
                    let Some(bytes) = bytes else {
                        let why = "the data of a frame is missing".into();
                        return Ok(Some(Next::Damaged(why)));
                    };
                    msg.data = bytes[..bytes.len().min(64)].to_vec();
                }
            }
        }
        self.waiting.push_back((msg, elsewhere));
        Ok(None)
    }
}

impl Layout {
    /// In nanoseconds since the Unix epoch.
    fn time(&self, record: &[u8], start: u64) -> Option<u64> {
        let seconds = self.time.float(record)? * self.factor + self.offset;
        let nanos = (seconds * 1e9).round();
        #[allow(clippy::cast_possible_truncation)] // checked
        let nanos = (nanos.abs() < 9e18).then_some(nanos as i64)?;
        Some(start.saturating_add_signed(nanos))
    }

    fn message(&self, record: &[u8], start: u64) -> Option<Waiting> {
        let number = |name: &str| self.fields.get(name).and_then(|f| f.number(record));
        let flag = |name: &str| number(name).is_some_and(|n| n != 0);
        let time = self.time(record, start)?;
        let raw = u32::try_from(number("ID").unwrap_or(0)).unwrap_or(0);
        let id = raw & 0x1FFF_FFFF;
        let kind = if self.kind == Kind::Data && flag("RTR") {
            Kind::Remote
        } else {
            self.kind
        };
        Some(Waiting {
            kind,
            time: Timestamp::from_nanos(time, TimestampSource::Unknown),
            id,
            extended: match number("IDE") {
                Some(ide) => ide != 0,
                None => raw > 0x7FF,
            },
            fd: flag("EDL"),
            brs: flag("BRS"),
            esi: flag("ESI"),
            dlc: number("DLC").and_then(|n| u8::try_from(n).ok()),
            size: (self.kind.is_lin().then_some("ReceivedDataByteCount"))
                .and_then(number)
                .or_else(|| number("DataLength"))
                .and_then(|n| usize::try_from(n).ok()),
            checksum: number("Checksum").and_then(|n| u8::try_from(n).ok()),
            checksum_type: number("ChecksumModel"),
            error: number("ErrorType").unwrap_or(0),
            channel: number("BusChannel").and_then(|n| u32::try_from(n).ok()),
            direction: if flag("Dir") {
                Direction::Tx
            } else {
                Direction::Rx
            },
            data: Vec::new(),
        })
    }
}

impl Waiting {
    fn build(self) -> std::result::Result<Entry, LineError> {
        if self.kind.is_lin() {
            return self.build_lin();
        }
        let from_dlc = || {
            let dlc = self.dlc?;
            if self.fd {
                dlc_to_len(dlc)
            } else {
                Some(usize::from(dlc.min(8)))
            }
        };
        let size = self
            .size
            .or_else(from_dlc)
            .unwrap_or(self.data.len())
            .min(self.data.len());
        let data = &self.data[..size];
        let frame: Frame = match self.kind {
            Kind::Error => {
                let error = |v| {
                    ErrorFrame::new(ErrorClass::BUS_ERROR | ErrorClass::PROTOCOL)
                        .with_protocol_violation(v)
                };
                match self.error {
                    1 => error(ProtocolViolation::Bit),
                    2 => error(ProtocolViolation::Form),
                    3 => error(ProtocolViolation::Stuff),
                    4 => error(ProtocolViolation::Crc),
                    5 => ErrorFrame::new(ErrorClass::BUS_ERROR | ErrorClass::NO_ACK),
                    _ => ErrorFrame::new(ErrorClass::BUS_ERROR),
                }
                .into()
            }
            Kind::Remote => {
                let id = make_id(self.id, self.extended)?;
                RemoteFrame::new(id, self.dlc.unwrap_or(0).min(8))?.into()
            }
            Kind::Data if self.fd || size > 8 => {
                let frame = FdFrame::new(make_id(self.id, self.extended)?, data)?;
                frame.with_brs(self.brs).with_esi(self.esi).into()
            }
            _ => DataFrame::new(make_id(self.id, self.extended)?, data)?.into(),
        };
        let mut msg = Message::new(frame, self.time).with_direction(self.direction);
        if let Some(channel) = self.channel {
            msg = msg.with_channel(channel);
        }
        Ok(msg.into())
    }

    fn build_lin(self) -> std::result::Result<Entry, LineError> {
        #[allow(clippy::cast_possible_truncation)] // it has 6 bits
        let id = LinId::from_low_bits(self.id as u8);
        let data = &self.data[..self.size.unwrap_or(8).min(self.data.len())];
        let error = |kind| LinError::new(kind).with_id(id).with_data(data);
        let event: LinEvent = match self.kind {
            Kind::LinNoResponse => LinEvent::NoResponse(id),
            Kind::LinChecksumError => error(LinErrorKind::Checksum).into(),
            Kind::LinReceiveError => error(LinErrorKind::Other(None)).into(),
            Kind::LinSyncError => LinError::new(LinErrorKind::Sync).into(),
            Kind::LinWakeUp => LinEvent::WakeUp,
            _ => {
                let fits = |c: &Checksum| Some(c.compute(id, data)) == self.checksum;
                let checksum = match self.checksum_type {
                    Some(0) => Checksum::Classic,
                    Some(1) => Checksum::Enhanced,
                    _ => [Checksum::Classic, Checksum::Enhanced]
                        .into_iter()
                        .find(fits)
                        .unwrap_or_default(),
                };
                LinFrame::new(id, data)?.with_checksum(checksum).into()
            }
        };
        let mut msg = LinMessage::new(event, self.time).with_direction(self.direction);
        if let Some(channel) = self.channel {
            msg = msg.with_channel(channel);
        }
        Ok(msg.into())
    }
}
