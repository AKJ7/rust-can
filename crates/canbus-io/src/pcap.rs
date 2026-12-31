//! pcap and pcapng, the files of Wireshark and tcpdump: packets with `SocketCAN`'s header, or
//! the one for LIN.
//!
//! The layouts are from the descriptions at tcpdump.org of the formats and of the link types
//! `CAN_SOCKETCAN`, `LINUX_SLL`, `LINUX_SLL2` and `LIN`. That CAN fields in the latter two of
//! Linux are in the byte order of the computer is from Wireshark's `pcap-common.c`.

use std::io::{BufReader, Read};

use canbus_core::lin::{Checksum, LinError, LinErrorKind, LinEvent, LinFrame, LinId, LinMessage};
use canbus_core::{
    Channel, DataFrame, Direction, Error, ErrorFrame, ErrorKind, FdFrame, Frame, Message,
    RemoteFrame, Result, Timestamp, TimestampSource, XlFrame,
};

use crate::Entry;
use crate::reader::failed;
use crate::text::{LineError, make_id, raw_id};

/// The start of a pcap file with times in microseconds, and in nanoseconds.
const MICROS: u32 = 0xA1B2_C3D4;
const NANOS: u32 = 0xA1B2_3C4D;
/// The largest packet, as such files usually say it.
const SNAP_LENGTH: u32 = 262_144;

// The types of blocks of a pcapng file.
const SECTION: u32 = 0x0A0D_0D0A;
const INTERFACE: u32 = 1;
const OLD_PACKET: u32 = 2;
const SIMPLE_PACKET: u32 = 3;
const PACKET: u32 = 6;
/// What a section's byte order can be told by.
const BYTE_ORDER: u32 = 0x1A2B_3C4D;

// Options of an interface, and of a packet.
const NAME: u16 = 2;
const RESOLUTION: u16 = 9;
const OFFSET: u16 = 14;
const FLAGS: u16 = 2;
const INBOUND: u32 = 1;
const OUTBOUND: u32 = 2;

// Link types.
const COOKED: u16 = 113;
const LIN: u16 = 212;
const CAN: u16 = 227;
const COOKED2: u16 = 276;

/// The largest block or packet that is read. Real ones are a lot smaller.
const MAX_SIZE: u32 = 64 << 20;
const NANOS_PER_SECOND: u64 = 1_000_000_000;

const EXTENDED: u32 = 0x8000_0000;
const REMOTE: u32 = 0x4000_0000;
const ERROR: u32 = 0x2000_0000;
const ID_MASK: u32 = 0x1FFF_FFFF;
const FD_BRS: u8 = 1;
const FD_ESI: u8 = 2;
const FD_FDF: u8 = 4;
const XL_SEC: u8 = 1;
const XL_RRS: u8 = 2;
const XL_XLF: u8 = 0x80;
/// How large a CAN FD packet of Linux is, which has no flag in older versions.
const FD_SIZE: usize = 72;

const LIN_NO_RESPONSE: u8 = 0x01;
const LIN_FRAMING: u8 = 0x02;
const LIN_PARITY: u8 = 0x04;
const LIN_CHECKSUM: u8 = 0x08;
const LIN_EVENT: u8 = 3;
const LIN_SLEEP: u32 = 0xB0B0_0001;
const LIN_SLEEP_INACTIVE: u32 = 0xB0B0_0002;
const LIN_WAKE_UP: u32 = 0xB0B0_0004;

/// The order of the bytes in a number.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Order {
    Little,
    Big,
}

impl Order {
    /// 0 if the bytes end before.
    fn number(self, bytes: &[u8], at: usize, size: usize) -> u64 {
        let bytes = bytes.get(at..at + size).unwrap_or_default();
        let add = |n: u64, b: &u8| n << 8 | u64::from(*b);
        match self {
            Self::Big => bytes.iter().fold(0, add),
            Self::Little => bytes.iter().rev().fold(0, add),
        }
    }

    #[allow(clippy::cast_possible_truncation)] // it has two bytes
    fn u16(self, bytes: &[u8], at: usize) -> u16 {
        self.number(bytes, at, 2) as u16
    }

    #[allow(clippy::cast_possible_truncation)] // it has four bytes
    fn u32(self, bytes: &[u8], at: usize) -> u32 {
        self.number(bytes, at, 4) as u32
    }
}

struct Interface {
    link: u16,
    channel: Option<Channel>,
    units_per_second: u64,
    /// In seconds.
    offset: i64,
}

enum Kind {
    Pcap { link: u16, units_per_second: u64 },
    PcapNg(Vec<Interface>),
}

pub(crate) struct Reader {
    input: BufReader<Box<dyn Read + Send>>,
    name: String,
    order: Order,
    kind: Kind,
    damaged: u64,
    other: u64,
    /// Whether nothing more can be read.
    ended: bool,
    block: Vec<u8>,
}

/// What came from the input.
enum Got {
    All,
    Nothing,
    Part,
}

/// A packet's time, direction and channel.
struct Info {
    time: u64,
    direction: Direction,
    channel: Option<Channel>,
}

enum Payload {
    Can(Frame),
    Lin(LinEvent),
}

impl Reader {
    /// Reads the start. It says which of the two formats it is, whatever the file is called.
    pub(crate) fn new(input: impl Read + Send + 'static, name: String) -> Result<Self> {
        let mut reader = Self {
            input: BufReader::with_capacity(64 * 1024, Box::new(input)),
            name,
            order: Order::Little,
            kind: Kind::PcapNg(Vec::new()),
            damaged: 0,
            other: 0,
            ended: false,
            block: Vec::new(),
        };
        let start = match reader.read(4)? {
            Got::All => reader.block.clone(),
            _ => Vec::new(),
        };
        if start == SECTION.to_be_bytes() {
            reader.section_start()?;
            return Ok(reader);
        }
        let found =
            [Order::Little, Order::Big]
                .into_iter()
                .find_map(|order| match order.u32(&start, 0) {
                    MICROS => Some((order, 1_000_000)),
                    NANOS => Some((order, NANOS_PER_SECOND)),
                    _ => None,
                });
        let invalid = |why: &str| Error::new(ErrorKind::InvalidInput, why.to_owned());
        let Some((order, units_per_second)) = found else {
            let why = format!("{}: this is no pcap or pcapng file", reader.name);
            return Err(invalid(&why));
        };
        if !matches!(reader.read(20)?, Got::All) {
            let why = format!("{}: it ends in its header", reader.name);
            return Err(invalid(&why));
        }
        reader.order = order;
        reader.kind = Kind::Pcap {
            // The upper bits say something about checksums.
            link: order.u16(&reader.block, if order == Order::Little { 16 } else { 18 }),
            units_per_second,
        };
        Ok(reader)
    }

    pub(crate) fn damaged(&self) -> u64 {
        self.damaged
    }

    /// How many packets were of other protocols.
    pub(crate) fn other(&self) -> u64 {
        self.other
    }

    /// Reads this many bytes to `block`.
    fn read(&mut self, size: usize) -> Result<Got> {
        self.block.clear();
        // Not all at once, as the size may be damaged.
        let result = (&mut self.input)
            .take(size as u64)
            .read_to_end(&mut self.block);
        match result {
            Ok(n) if n == size => Ok(Got::All),
            Ok(0) => Ok(Got::Nothing),
            Ok(_) => Ok(Got::Part),
            Err(e) => Err(failed(&self.name, "reading failed", e)),
        }
    }

    fn damage(&mut self, why: &str) {
        self.damaged += 1;
        log::warn!("{}: skipped, as {why}", self.name);
    }

    /// The same where the next packet can't be found.
    fn end(&mut self, why: &str) {
        self.damage(why);
        self.ended = true;
    }

    /// Reads what must be there.
    fn read_rest(&mut self, size: usize) -> Result<bool> {
        let all = matches!(self.read(size)?, Got::All);
        if !all {
            self.end("it ends in the middle of a packet");
        }
        Ok(all)
    }

    pub(crate) fn next_entry(&mut self) -> Result<Option<Entry>> {
        while !self.ended {
            let entry = match self.kind {
                Kind::Pcap {
                    link,
                    units_per_second,
                } => self.packet(link, units_per_second)?,
                Kind::PcapNg(_) => self.next_block()?,
            };
            if entry.is_some() {
                return Ok(entry);
            }
        }
        Ok(None)
    }

    /// Reads the start of a packet or block. `false` at the end.
    fn header(&mut self, size: usize) -> Result<bool> {
        match self.read(size)? {
            Got::All => return Ok(true),
            Got::Nothing => self.ended = true,
            Got::Part => self.end("it ends in the middle of a packet"),
        }
        Ok(false)
    }

    /// The next packet of a pcap file.
    fn packet(&mut self, link: u16, units_per_second: u64) -> Result<Option<Entry>> {
        if !self.header(16)? {
            return Ok(None);
        }
        let number = |at| self.order.u32(&self.block, at);
        let (seconds, fraction, size, full) = (number(0), number(4), number(8), number(12));
        if size > MAX_SIZE {
            self.end("a packet has an impossible size");
            return Ok(None);
        }
        if !self.read_rest(size as usize)? {
            return Ok(None);
        }
        let nanos = u64::from(fraction) * (NANOS_PER_SECOND / units_per_second);
        let info = Info {
            time: u64::from(seconds) * NANOS_PER_SECOND + nanos,
            direction: Direction::Rx,
            channel: None,
        };
        let block = std::mem::take(&mut self.block);
        let entry = self.entry(link, &block, full as usize, info);
        self.block = block;
        Ok(entry)
    }

    /// The next block of a pcapng file.
    fn next_block(&mut self) -> Result<Option<Entry>> {
        if !self.header(4)? {
            return Ok(None);
        }
        // This number is the same in both byte orders.
        if self.block == SECTION.to_be_bytes() {
            self.section_start()?;
            return Ok(None);
        }
        let kind = self.order.u32(&self.block, 0);
        if !self.read_rest(4)? {
            return Ok(None);
        }
        let size = self.order.u32(&self.block, 0);
        if !self.read_block(size, 8)? {
            return Ok(None);
        }
        let block = std::mem::take(&mut self.block);
        let entry = match kind {
            INTERFACE => {
                self.add_interface(&block);
                None
            }
            PACKET | OLD_PACKET | SIMPLE_PACKET => self.packet_block(kind, &block),
            _ => None,
        };
        self.block = block;
        Ok(entry)
    }

    /// Reads the block that starts a section, after its type. It says the byte order of all
    /// that follows, also of its own size.
    fn section_start(&mut self) -> Result<()> {
        if !self.read_rest(8)? {
            return Ok(());
        }
        let order = [Order::Little, Order::Big]
            .into_iter()
            .find(|order| order.u32(&self.block, 4) == BYTE_ORDER);
        let Some(order) = order else {
            self.end("the start of a section is malformed");
            return Ok(());
        };
        self.order = order;
        self.kind = Kind::PcapNg(Vec::new());
        self.read_block(order.u32(&self.block, 0), 12)?;
        Ok(())
    }

    /// Reads the rest of a block, of which `read` bytes were read. Leaves out the size at its
    /// end.
    fn read_block(&mut self, size: u32, read: usize) -> Result<bool> {
        let rest = (size as usize).checked_sub(read + 4);
        let Some(rest) = rest.filter(|_| size % 4 == 0 && size <= MAX_SIZE) else {
            self.end("a block has an impossible size");
            return Ok(false);
        };
        let there = self.read_rest(rest + 4)?;
        if there {
            self.block.truncate(rest);
        }
        Ok(there)
    }

    fn add_interface(&mut self, block: &[u8]) {
        let mut interface = Interface {
            link: self.order.u16(block, 0),
            channel: None,
            units_per_second: 1_000_000,
            offset: 0,
        };
        for (code, value) in options(self.order, block, 8) {
            match (code, value) {
                (NAME, name) => {
                    let name = String::from_utf8_lossy(name);
                    let name = name.trim_end_matches('\0');
                    interface.channel = (!name.is_empty()).then(|| name.into());
                }
                (RESOLUTION, [exponent]) => {
                    let base: u64 = if exponent & 0x80 == 0 { 10 } else { 2 };
                    let units = base.checked_pow(u32::from(exponent & 0x7F));
                    interface.units_per_second = units.unwrap_or(0);
                }
                (OFFSET, value) if value.len() == 8 => {
                    let bytes = self.order.number(value, 0, 8).to_ne_bytes();
                    interface.offset = i64::from_ne_bytes(bytes);
                }
                _ => {}
            }
        }
        if let Kind::PcapNg(interfaces) = &mut self.kind {
            interfaces.push(interface);
        }
    }

    fn packet_block(&mut self, kind: u32, block: &[u8]) -> Option<Entry> {
        let order = self.order;
        // Where the numbers are, and the data after them.
        let (interface, data_at): (u32, usize) = match kind {
            PACKET => (order.u32(block, 0), 20),
            OLD_PACKET => (order.u16(block, 0).into(), 20),
            _ => (0, 4),
        };
        let Kind::PcapNg(interfaces) = &self.kind else {
            return None;
        };
        let interface = interfaces.get(interface as usize);
        let Some(interface) = interface.filter(|i| i.units_per_second > 0) else {
            self.damage("a packet is of an unknown interface");
            return None;
        };
        let (link, channel) = (interface.link, interface.channel.clone());
        let (size, full, time) = if kind == SIMPLE_PACKET {
            // It has neither a time nor its captured size.
            let full = order.u32(block, 0);
            (block.len().saturating_sub(4).min(full as usize), full, 0)
        } else {
            let high = u64::from(order.u32(block, 4));
            let ticks = high << 32 | u64::from(order.u32(block, 8));
            let nanos = u128::from(ticks) * u128::from(NANOS_PER_SECOND)
                / u128::from(interface.units_per_second);
            let nanos = u64::try_from(nanos).unwrap_or(u64::MAX);
            let offset = interface.offset.saturating_mul(1_000_000_000);
            (
                order.u32(block, 12) as usize,
                order.u32(block, 16),
                nanos.saturating_add_signed(offset),
            )
        };
        let Some(data) = data_at
            .checked_add(size)
            .and_then(|end| block.get(data_at..end))
        else {
            self.damage("a packet is larger than its block");
            return None;
        };
        let mut direction = Direction::Rx;
        if kind == PACKET {
            let after = data_at + size.next_multiple_of(4);
            for (code, value) in options(order, block, after) {
                if code == FLAGS && order.u32(value, 0) & 3 == OUTBOUND {
                    direction = Direction::Tx;
                }
            }
        }
        let info = Info {
            time,
            direction,
            channel,
        };
        self.entry(link, data, full as usize, info)
    }

    /// `full` is how long the packet was, of which `data` may only be a part.
    fn entry(&mut self, link: u16, data: &[u8], full: usize, mut info: Info) -> Option<Entry> {
        let payload = match self.payload(link, data, full, &mut info) {
            Ok(Some(payload)) => payload,
            Ok(None) => {
                self.other += 1;
                return None;
            }
            Err(LineError::Skip(why)) => {
                self.damage(&why);
                return None;
            }
            Err(LineError::Fatal(e)) => {
                self.damage(e.message());
                return None;
            }
        };
        let time = Timestamp::from_nanos(info.time, TimestampSource::Unknown);
        Some(match payload {
            Payload::Can(frame) => {
                let mut msg = Message::new(frame, time).with_direction(info.direction);
                msg.channel = info.channel;
                msg.into()
            }
            Payload::Lin(event) => {
                let mut msg = LinMessage::new(event, time).with_direction(info.direction);
                msg.channel = info.channel;
                msg.into()
            }
        })
    }

    /// `None` for packets of other protocols.
    fn payload(
        &self,
        link: u16,
        data: &[u8],
        full: usize,
        info: &mut Info,
    ) -> std::result::Result<Option<Payload>, LineError> {
        const SHORT: &str = "a packet is too short";
        // Those of Linux come with a header for all kinds of networks.
        let (protocol, kind, header) = match link {
            CAN => {
                return Ok(Some(Payload::Can(can(
                    data,
                    full,
                    Order::Big,
                    Order::Little,
                )?)));
            }
            LIN => return Ok(Some(Payload::Lin(lin(data)?))),
            COOKED => (Order::Big.u16(data, 14), Order::Big.u16(data, 0), 16),
            COOKED2 => {
                let kind = data.get(10).copied().unwrap_or(0);
                (Order::Big.u16(data, 0), kind.into(), 20)
            }
            _ => return Ok(None),
        };
        // CAN, CAN FD and CAN XL.
        if !matches!(protocol, 0x0C..=0x0E) {
            return Ok(None);
        }
        if kind == 4 {
            info.direction = Direction::Tx;
        }
        let data = data.get(header..).ok_or(SHORT)?;
        let full = full.saturating_sub(header);
        Ok(Some(Payload::Can(can(data, full, self.order, self.order)?)))
    }
}

/// Goes through the options at the end of a block.
fn options(order: Order, block: &[u8], start: usize) -> impl Iterator<Item = (u16, &[u8])> {
    let mut at = start;
    std::iter::from_fn(move || {
        let code = order.u16(block.get(at..at + 4)?, 0);
        let size = usize::from(order.u16(block, at + 2));
        let value = block.get(at + 4..at + 4 + size)?;
        at += 4 + size.next_multiple_of(4);
        // 0 ends them.
        (code != 0).then_some((code, value))
    })
}

/// Reads a frame with `SocketCAN`'s header. The orders are that of the identifier, and that of
/// the other numbers.
fn can(
    data: &[u8],
    full: usize,
    order: Order,
    numbers: Order,
) -> std::result::Result<Frame, LineError> {
    const CUT: &str = "a frame is not complete";
    if data.len() < 8 {
        return Err(CUT.into());
    }
    if data[4] & XL_XLF != 0 {
        let (flags, sdt) = (data[4], data[5]);
        let payload = data.get(12..).ok_or(CUT)?;
        let size = usize::from(numbers.u16(data, 6));
        let raw = order.u32(data, 0);
        let vcid = raw.to_be_bytes()[1];
        #[allow(clippy::cast_possible_truncation)] // 11 bits
        let priority = (raw & 0x7FF) as u16;
        return Ok(XlFrame::new(priority, payload.get(..size).ok_or(CUT)?)?
            .with_vcid(vcid)
            .with_sdt(sdt)
            .with_af(numbers.u32(data, 8))
            .with_sec(flags & XL_SEC != 0)
            .with_rrs(flags & XL_RRS != 0)
            .into());
    }
    let raw = order.u32(data, 0);
    let (size, flags) = (data[4], data[5]);
    if raw & ERROR != 0 {
        let mut bytes = [0; 8];
        for (to, from) in bytes.iter_mut().zip(&data[8..]) {
            *to = *from;
        }
        return Ok(ErrorFrame::from_linux(raw & ID_MASK, bytes).into());
    }
    let id = make_id(raw & ID_MASK, raw & EXTENDED != 0)?;
    if raw & REMOTE != 0 {
        return Ok(RemoteFrame::new(id, size.min(8))?.into());
    }
    let payload = data.get(8..8 + usize::from(size)).ok_or(CUT)?;
    Ok(if flags & FD_FDF != 0 || full == FD_SIZE {
        FdFrame::new(id, payload)?
            .with_brs(flags & FD_BRS != 0)
            .with_esi(flags & FD_ESI != 0)
            .into()
    } else {
        DataFrame::new(id, payload)?.into()
    })
}

fn lin(data: &[u8]) -> std::result::Result<LinEvent, LineError> {
    let head: &[u8; 8] = data.first_chunk().ok_or("a LIN packet is too short")?;
    if head[0] != 1 {
        return Err("a LIN packet is of an unknown version".into());
    }
    let (kind, size) = (head[4] >> 2 & 3, usize::from(head[4] >> 4));
    let (pid, errors) = (head[5], head[7]);
    let payload = &data[8..];
    if kind == LIN_EVENT {
        return match Order::Big.u32(payload, 0) {
            LIN_SLEEP | LIN_SLEEP_INACTIVE => Ok(LinEvent::Sleep),
            LIN_WAKE_UP => Ok(LinEvent::WakeUp),
            _ => Err("a LIN packet has an unknown event".into()),
        };
    }
    if kind != 0 || size > 8 {
        return Err("a LIN packet is malformed".into());
    }
    let id = LinId::from_low_bits(pid);
    let data = payload.get(..size).ok_or("a LIN packet is too short")?;
    if errors == 0 {
        let checksum = match head[4] & 3 {
            1 => Checksum::Classic,
            2 => Checksum::Enhanced,
            _ => [Checksum::Classic, Checksum::Enhanced]
                .into_iter()
                .find(|c| c.compute(id, data) == head[6])
                .unwrap_or_default(),
        };
        return Ok(LinFrame::new(id, data)?.with_checksum(checksum).into());
    }
    if errors & LIN_NO_RESPONSE != 0 {
        return Ok(LinEvent::NoResponse(id));
    }
    let kind = if errors & LIN_CHECKSUM != 0 {
        LinErrorKind::Checksum
    } else if errors & LIN_PARITY != 0 {
        LinErrorKind::Parity
    } else if errors & LIN_FRAMING != 0 {
        LinErrorKind::Framing
    } else {
        LinErrorKind::Other(Some(errors.into()))
    };
    let mut error = LinError::new(kind).with_data(data);
    if id.protected() == pid {
        error = error.with_id(id);
    }
    Ok(error.into())
}

/// Turns messages into packets.
pub(crate) struct Writer {
    next_generation: bool,
    /// Whether the start of the file was written.
    started: bool,
    /// The channels so far. A pcap file has only one, without a name.
    interfaces: Vec<(Option<Channel>, u16)>,
}

impl Writer {
    pub(crate) fn new(next_generation: bool) -> Self {
        Self {
            next_generation,
            started: false,
            interfaces: Vec::new(),
        }
    }

    pub(crate) fn message(
        &mut self,
        out: &mut Vec<u8>,
        msg: &Message,
    ) -> std::result::Result<(), &'static str> {
        let packet = encode_can(&msg.frame)?;
        self.packet(out, CAN, msg, &packet)
    }

    pub(crate) fn lin_message(
        &mut self,
        out: &mut Vec<u8>,
        msg: &LinMessage,
    ) -> std::result::Result<(), &'static str> {
        let packet = encode_lin(&msg.frame)?;
        self.packet(out, LIN, msg, &packet)
    }

    /// Writes the start of the file, if there was no message.
    pub(crate) fn finish(&mut self, out: &mut Vec<u8>) {
        self.start(out, CAN);
    }

    fn start(&mut self, out: &mut Vec<u8>, link: u16) {
        if std::mem::replace(&mut self.started, true) {
            return;
        }
        if self.next_generation {
            // Version 1.0, and a section whose length is not known.
            let mut body = BYTE_ORDER.to_le_bytes().to_vec();
            body.extend([1, 0, 0, 0]);
            body.extend([0xFF; 8]);
            block(out, SECTION, &body);
            return;
        }
        out.extend(NANOS.to_le_bytes());
        // Version 2.4, and two fields that are always 0.
        out.extend([2, 0, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        out.extend(SNAP_LENGTH.to_le_bytes());
        out.extend(u32::from(link).to_le_bytes());
        self.interfaces.push((None, link));
    }

    fn packet<T>(
        &mut self,
        out: &mut Vec<u8>,
        link: u16,
        msg: &Message<T>,
        packet: &[u8],
    ) -> std::result::Result<(), &'static str> {
        let time = msg.timestamp.as_nanos();
        let size = u32::try_from(packet.len()).unwrap_or(u32::MAX);
        if !self.next_generation {
            let seconds = u32::try_from(time / NANOS_PER_SECOND);
            let seconds = seconds.map_err(|_| "pcap files can't hold times after 2106")?;
            self.start(out, link);
            if self.interfaces.first().is_some_and(|(_, l)| *l != link) {
                return Err("a pcap file holds either CAN or LIN, and pcapng files both");
            }
            #[allow(clippy::cast_possible_truncation)] // below a second
            let nanos = (time % NANOS_PER_SECOND) as u32;
            for number in [seconds, nanos, size, size] {
                out.extend(number.to_le_bytes());
            }
            out.extend(packet);
            return Ok(());
        }
        self.start(out, link);
        let interface = self.interface(out, link, msg.channel.as_ref());
        let mut body = interface.to_le_bytes().to_vec();
        #[allow(clippy::cast_possible_truncation)] // in two halves
        for half in [(time >> 32) as u32, time as u32, size, size] {
            body.extend(half.to_le_bytes());
        }
        body.extend(packet);
        body.resize(body.len().next_multiple_of(4), 0);
        let flags = match msg.direction {
            Direction::Rx => INBOUND,
            Direction::Tx => OUTBOUND,
        };
        option(&mut body, FLAGS, &flags.to_le_bytes());
        body.extend([0; 4]);
        block(out, PACKET, &body);
        Ok(())
    }

    /// The number of a channel's interface, which is described before its first packet.
    fn interface(&mut self, out: &mut Vec<u8>, link: u16, channel: Option<&Channel>) -> u32 {
        let known = self.interfaces.iter();
        let number = known
            .enumerate()
            .find(|(_, (c, l))| c.as_ref() == channel && *l == link)
            .map(|(number, _)| number);
        let number = number.unwrap_or_else(|| {
            let mut body = link.to_le_bytes().to_vec();
            // Reserved, and no limit to the size of packets.
            body.extend([0; 6]);
            let name = match channel {
                None => None,
                Some(Channel::Index(n)) if link == LIN => Some(format!("lin{n}")),
                Some(Channel::Index(n)) => Some(format!("can{n}")),
                Some(Channel::Name(name)) => Some(name.to_string()),
            };
            if let Some(name) = name {
                let mut end = name.len().min(usize::from(u16::MAX));
                while !name.is_char_boundary(end) {
                    end -= 1;
                }
                option(&mut body, NAME, &name.as_bytes()[..end]);
            }
            option(&mut body, RESOLUTION, &[9]);
            body.extend([0; 4]);
            block(out, INTERFACE, &body);
            self.interfaces.push((channel.cloned(), link));
            self.interfaces.len() - 1
        });
        u32::try_from(number).unwrap_or(u32::MAX)
    }
}

/// Adds a block, whose body is a multiple of four bytes long.
fn block(out: &mut Vec<u8>, kind: u32, body: &[u8]) {
    let size = u32::try_from(body.len() + 12).unwrap_or(u32::MAX);
    out.extend(kind.to_le_bytes());
    out.extend(size.to_le_bytes());
    out.extend(body);
    out.extend(size.to_le_bytes());
}

fn option(body: &mut Vec<u8>, code: u16, value: &[u8]) {
    let size = u16::try_from(value.len()).unwrap_or(u16::MAX);
    body.extend(code.to_le_bytes());
    body.extend(size.to_le_bytes());
    body.extend(value);
    body.resize(body.len().next_multiple_of(4), 0);
}

fn encode_can(frame: &Frame) -> std::result::Result<Vec<u8>, &'static str> {
    if let Frame::Xl(f) = frame {
        let id = u32::from(f.vcid()) << 16 | u32::from(f.priority());
        let sec = if f.sec() { XL_SEC } else { 0 };
        let rrs = if f.rrs() { XL_RRS } else { 0 };
        let mut packet = id.to_be_bytes().to_vec();
        packet.extend([XL_XLF | sec | rrs, f.sdt()]);
        packet.extend(u16::try_from(f.data().len()).unwrap_or(0).to_le_bytes());
        packet.extend(f.af().to_le_bytes());
        packet.extend(f.data());
        return Ok(packet);
    }
    let (raw, extended) = raw_id(frame);
    let mut id = raw | if extended { EXTENDED } else { 0 };
    let mut flags = 0;
    let mut data = frame.data().to_vec();
    match frame {
        Frame::Data(_) => {}
        Frame::Remote(f) => {
            id |= REMOTE;
            data = vec![0; f.dlc().into()];
        }
        Frame::Fd(f) => {
            let brs = if f.brs() { FD_BRS } else { 0 };
            let esi = if f.esi() { FD_ESI } else { 0 };
            flags = FD_FDF | brs | esi;
        }
        Frame::Error(e) => {
            let (class, bytes) = e.to_linux();
            (id, data) = (ERROR | class, bytes.to_vec());
        }
        _ => return Err("pcap files here can't hold this kind of frame"),
    }
    let mut packet = id.to_be_bytes().to_vec();
    packet.extend([u8::try_from(data.len()).unwrap_or(0), flags, 0, 0]);
    packet.extend(data);
    Ok(packet)
}

fn encode_lin(event: &LinEvent) -> std::result::Result<Vec<u8>, &'static str> {
    let pid = event.id().map_or(0, LinId::protected);
    let (mut kind, mut checksum_type, mut checksum, mut errors) = (0, 0, 0, 0);
    let code;
    let data: &[u8] = match event {
        LinEvent::Frame(f) => {
            checksum_type = match f.checksum_type() {
                Checksum::Classic => 1,
                Checksum::Enhanced => 2,
            };
            checksum = f.checksum();
            f.data()
        }
        LinEvent::NoResponse(_) => {
            errors = LIN_NO_RESPONSE;
            &[]
        }
        LinEvent::Error(e) => {
            errors = match e.kind() {
                LinErrorKind::Checksum => LIN_CHECKSUM,
                LinErrorKind::Parity => LIN_PARITY,
                // It stands for all that went wrong with the bits.
                _ => LIN_FRAMING,
            };
            e.data()
        }
        LinEvent::WakeUp | LinEvent::Sleep => {
            kind = LIN_EVENT;
            let event = if *event == LinEvent::Sleep {
                LIN_SLEEP
            } else {
                LIN_WAKE_UP
            };
            code = event.to_be_bytes();
            &code
        }
        _ => return Err("pcap files here can't hold this kind of LIN event"),
    };
    let size = u8::try_from(data.len()).unwrap_or(8);
    let mut packet = vec![1, 0, 0, 0, size << 4 | kind << 2 | checksum_type];
    packet.extend([pid, checksum, errors]);
    packet.extend(data);
    // There are always four or eight bytes.
    packet.resize(if size > 4 { 16 } else { 12 }, 0);
    Ok(packet)
}
