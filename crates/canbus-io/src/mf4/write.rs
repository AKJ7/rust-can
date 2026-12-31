//! Writes MF4 files.
//!
//! A crash leaves a file that can still be read. It says that it is unfinished until the end,
//! but all that is missing before is how many records there are: a data block is only linked
//! once it is there.

use std::io::Write as _;

use canbus_core::lin::{Checksum, LinErrorKind, LinEvent, LinId, LinMessage};
use canbus_core::{
    Channel, Direction, ErrorClass, Frame, Message, ProtocolViolation, Timestamp, frame::len_to_dlc,
};
use chrono::{Local, Offset as _, TimeZone as _};
use flate2::write::ZlibEncoder;

use super::{
    BUS_EVENT, BYTES, COUNTS_MISSING, FINISHED, FIXED, FLOAT, HEADER_SIZE, ID_SIZE, KINDS, Kind,
    LITTLE_ENDIAN, MASTER, OFFSETS_VALID, PLAIN_BUS_EVENT, TRANSPOSED, UNFINISHED,
};
use crate::WriteOptions;
use crate::text::raw_id;

/// The parts of a record after the time: name, position and size. All types of frames have
/// the same size, as only records of one length can be transposed.
const FIELDS: [(&str, usize, usize); 11] = [
    ("BusChannel", 8, 1),
    ("ID", 9, 4),
    ("IDE", 13, 1),
    ("DLC", 14, 1),
    ("DataLength", 15, 1),
    ("Dir", 16, 1),
    ("EDL", 17, 1),
    ("BRS", 18, 1),
    ("ESI", 19, 1),
    ("ErrorType", 20, 1),
    ("DataBytes", 21, 64),
];
/// The same for LIN. Not all of them are there for each type.
const LIN_FIELDS: [(&str, usize, usize); 8] = [
    ("BusChannel", 8, 1),
    ("ID", 9, 1),
    ("Dir", 10, 1),
    ("ReceivedDataByteCount", 11, 1),
    ("DataLength", 12, 1),
    ("DataBytes", 13, 8),
    ("Checksum", 21, 1),
    ("ChecksumModel", 22, 1),
];
const FRAME_AT: usize = 8;
/// Without the number of the channel group in front.
const RECORD_SIZE: usize = 85;
const STORED_SIZE: usize = RECORD_SIZE + 1;
/// The size of the list that comes before each data block.
const LIST_SIZE: usize = HEADER_SIZE + 2 * 8 + 16;
/// How many bytes of records a data block has.
const BLOCK_SIZE: usize = 1500 * STORED_SIZE;

pub(crate) struct Writer {
    options: WriteOptions,
    /// Everything before the data. Empty until the first message says when it starts.
    header: Vec<u8>,
    /// Where the header has the numbers of records.
    counts_at: [usize; KINDS],
    counts: [u64; KINDS],
    /// When the recording started, and how much later the last message was.
    start: u64,
    last: u64,
    records: Vec<u8>,
    /// How large the file is without `records`.
    size: u64,
    /// Whether what was written can be changed. Otherwise a list links to where the next one
    /// will be.
    changes: bool,
    /// Where the link of the last list to the next one is.
    open_link: Option<u64>,
    change: Option<(u64, u64)>,
}

impl Writer {
    pub(crate) fn new(options: WriteOptions, changes: bool) -> Self {
        Self {
            options,
            header: Vec::new(),
            counts_at: [0; KINDS],
            counts: [0; KINDS],
            start: 0,
            last: 0,
            records: Vec::new(),
            size: 0,
            changes,
            open_link: None,
            change: None,
        }
    }

    /// A position in the file and the link to write there, after everything else.
    pub(crate) fn take_change(&mut self) -> Option<(u64, u64)> {
        self.change.take()
    }

    /// How many bytes of records are not written yet.
    pub(crate) fn pending(&self) -> usize {
        self.records.len()
    }

    pub(crate) fn message(&mut self, out: &mut Vec<u8>, msg: &Message) -> Result<(), &'static str> {
        let (kind, fields) = fields(msg)?;
        self.record(out, kind, msg.timestamp, msg.channel.as_ref(), &fields);
        Ok(())
    }

    pub(crate) fn lin_message(
        &mut self,
        out: &mut Vec<u8>,
        msg: &LinMessage,
    ) -> Result<(), &'static str> {
        let (kind, fields) = lin_fields(msg)?;
        self.record(out, kind, msg.timestamp, msg.channel.as_ref(), &fields);
        Ok(())
    }

    fn record(
        &mut self,
        out: &mut Vec<u8>,
        kind: Kind,
        time: Timestamp,
        channel: Option<&Channel>,
        fields: &Fields,
    ) {
        if self.header.is_empty() {
            self.start = time.as_nanos();
            self.write_header(out, true);
        }
        // Only when there is another record, so that the last block is never empty.
        if self.records.len() >= BLOCK_SIZE {
            self.write_block(out, false);
        }
        // Times must not decrease.
        let time = time.as_nanos().saturating_sub(self.start);
        self.last = self.last.max(time);
        #[allow(clippy::cast_precision_loss)] // from 104 days on
        let seconds = self.last as f64 / 1e9;

        let (number, _) = Kind::ALL
            .iter()
            .enumerate()
            .find(|(_, k)| **k == kind)
            .expect("all kinds are there");
        self.counts[number] += 1;
        self.records.push(record_id(number));
        self.records.extend(seconds.to_le_bytes());
        self.records.push(self.options.index(channel));
        self.records.extend(fields);
    }

    /// Writes the rest, and returns what the start of the file has to be replaced with.
    pub(crate) fn finish(&mut self, out: &mut Vec<u8>) -> Vec<u8> {
        if self.header.is_empty() {
            self.write_header(out, false);
        } else {
            self.write_block(out, true);
        }
        let mut header = std::mem::take(&mut self.header);
        header[..8].copy_from_slice(FINISHED);
        header[60..62].fill(0);
        for (at, count) in self.counts_at.into_iter().zip(self.counts) {
            put(&mut header, at, &count.to_le_bytes());
        }
        header
    }

    fn write_header(&mut self, out: &mut Vec<u8>, has_data: bool) {
        self.header = vec![0; ID_SIZE];
        let id = &mut self.header;
        id[..8].copy_from_slice(UNFINISHED);
        id[8..16].copy_from_slice(b"4.10    ");
        id[16..24].copy_from_slice(b"rust-can");
        id[28..30].copy_from_slice(&410_u16.to_le_bytes());
        id[60..62].copy_from_slice(&COUNTS_MISSING.to_le_bytes());

        // The links to what follows are set later.
        let mut time = self.start.to_le_bytes().to_vec();
        time.extend(offset_minutes(self.start).to_le_bytes());
        time.extend([0, 0, OFFSETS_VALID]);
        let mut data = time.clone();
        data.extend([0; 19]);
        let hd = self.block(*b"##HD", &[0; 6], &data);

        let comment = self.text(
            *b"##MD",
            &format!(
                "<FHcomment><TX>created</TX><tool_id>rust-can-io</tool_id>\
                 <tool_vendor>rust-can</tool_vendor><tool_version>{}</tool_version></FHcomment>",
                env!("CARGO_PKG_VERSION")
            ),
        );
        time.extend([0; 3]);
        let history = self.block(*b"##FH", &[0, comment], &time);

        // Buses, namely CAN and LIN
        let [can, lin] = [("CAN", 2), ("LIN", 3)].map(|(name, bus)| {
            let name = self.text(*b"##TX", name);
            self.block(*b"##SI", &[name, name, 0], &[2, bus, 0, 0, 0, 0, 0, 0])
        });
        let time_name = self.text(*b"##TX", "Timestamp");
        let time_unit = self.text(*b"##MD", "<CNunit><TX>s</TX></CNunit>");

        let mut group = 0;
        for (number, kind) in Kind::ALL.into_iter().enumerate().rev() {
            let mut child = 0;
            let source = if kind.is_lin() { lin } else { can };
            let fields: &[_] = if kind.is_lin() { &LIN_FIELDS } else { &FIELDS };
            for (field, at, size) in fields.iter().copied().rev() {
                if !has_field(kind, field) {
                    continue;
                }
                let name = self.text(*b"##TX", &format!("{}.{field}", kind.name()));
                let data_type = if size > 4 { BYTES } else { LITTLE_ENDIAN };
                let data = channel(FIXED, data_type, at, size);
                child = self.block(*b"##CN", &[child, 0, name, 0, 0, 0, 0, 0], &data);
            }
            let name = self.text(*b"##TX", kind.name());
            let data = channel(FIXED, BYTES, FRAME_AT, RECORD_SIZE - FRAME_AT);
            let frame = self.block(*b"##CN", &[0, child, name, source, 0, 0, 0, 0], &data);
            let data = channel(MASTER, FLOAT, 0, FRAME_AT);
            let links = [frame, 0, time_name, 0, 0, 0, time_unit, 0];
            let time = self.block(*b"##CN", &links, &data);

            let mut data = u64::from(record_id(number)).to_le_bytes().to_vec();
            data.extend([0; 8]);
            data.extend((BUS_EVENT | PLAIN_BUS_EVENT).to_le_bytes());
            data.extend(u16::from(b'.').to_le_bytes());
            data.extend([0; 4]);
            #[allow(clippy::cast_possible_truncation)] // a constant
            data.extend((RECORD_SIZE as u32).to_le_bytes());
            data.extend([0; 4]);
            group = self.block(*b"##CG", &[group, time, name, source, 0, 0], &data);
            self.counts_at[number] = position(group) + HEADER_SIZE + 6 * 8 + 8;
        }
        let dg = self.block(*b"##DG", &[0, group, 0, 0], &[1, 0, 0, 0, 0, 0, 0, 0]);
        if has_data {
            let mut data = self.header.len() as u64;
            put(&mut self.header, link(dg, 2), &data.to_le_bytes());
            if self.is_compressed() {
                data += (HEADER_SIZE + 16) as u64;
                // Flags as in the lists: all blocks have the same length.
                self.block(*b"##HL", &[data], &[1, 0, TRANSPOSED, 0, 0, 0, 0, 0]);
            }
        }
        put(&mut self.header, link(hd, 0), &dg.to_le_bytes());
        put(&mut self.header, link(hd, 1), &history.to_le_bytes());
        out.extend_from_slice(&self.header);
        self.size = self.header.len() as u64;
    }

    fn is_compressed(&self) -> bool {
        self.options.level() != flate2::Compression::none()
    }

    /// Writes the records as a list of one data block, which links to the next list.
    fn write_block(&mut self, out: &mut Vec<u8>, last: bool) {
        let start = out.len();
        let content = if self.is_compressed() {
            let mut data = b"DT".to_vec();
            data.extend([TRANSPOSED, 0]);
            #[allow(clippy::cast_possible_truncation)] // a constant
            data.extend((STORED_SIZE as u32).to_le_bytes());
            data.extend((self.records.len() as u64).to_le_bytes());
            let mut encoder = ZlibEncoder::new(Vec::new(), self.options.level());
            let packed = encoder
                .write_all(&transpose(&self.records))
                .and_then(|()| encoder.finish())
                .expect("writing to memory can't fail");
            data.extend((packed.len() as u64).to_le_bytes());
            data.extend(packed);
            encode(*b"##DZ", &[], &data)
        } else {
            encode(*b"##DT", &[], &self.records)
        };
        self.records.clear();

        let content_at = self.size + LIST_SIZE as u64;
        let next = content_at + content.len() as u64;
        let mut data = vec![1, 0, 0, 0, 1, 0, 0, 0];
        data.extend((BLOCK_SIZE as u64).to_le_bytes());
        let links = [if last || self.changes { 0 } else { next }, content_at];
        if self.changes {
            let link = self.size + HEADER_SIZE as u64;
            self.change = self.open_link.replace(link).map(|at| (at, self.size));
        }
        out.extend(encode(*b"##DL", &links, &data));
        out.extend(content);
        self.size += (out.len() - start) as u64;
    }

    /// Adds a block to the header, and returns its position.
    fn block(&mut self, kind: [u8; 4], links: &[u64], data: &[u8]) -> u64 {
        let at = self.header.len() as u64;
        self.header.extend(encode(kind, links, data));
        at
    }

    fn text(&mut self, kind: [u8; 4], text: &str) -> u64 {
        let mut data = text.as_bytes().to_vec();
        data.push(0);
        data.resize(data.len().next_multiple_of(8), 0);
        self.block(kind, &[], &data)
    }
}

/// A block, filled up to a multiple of 8 bytes.
fn encode(kind: [u8; 4], links: &[u64], data: &[u8]) -> Vec<u8> {
    let length = HEADER_SIZE + links.len() * 8 + data.len();
    let mut block = Vec::with_capacity(length + 7);
    block.extend(kind);
    block.extend([0; 4]);
    block.extend((length as u64).to_le_bytes());
    block.extend((links.len() as u64).to_le_bytes());
    for link in links {
        block.extend(link.to_le_bytes());
    }
    block.extend_from_slice(data);
    block.resize(length.next_multiple_of(8), 0);
    block
}

/// The part of a channel block after the links.
fn channel(kind: u8, data_type: u8, at: usize, size: usize) -> Vec<u8> {
    let mut data = vec![kind, u8::from(kind == MASTER), data_type, 0];
    #[allow(clippy::cast_possible_truncation)] // constants
    for value in [at as u32, size as u32 * 8] {
        data.extend(value.to_le_bytes());
    }
    data.resize(72, 0);
    data
}

fn has_field(kind: Kind, field: &str) -> bool {
    match kind {
        Kind::LinSyncError | Kind::LinWakeUp => field == "BusChannel",
        Kind::LinNoResponse => matches!(field, "BusChannel" | "ID"),
        Kind::LinReceiveError | Kind::LinChecksumError => !field.starts_with("Checksum"),
        _ => true,
    }
}

fn position(address: u64) -> usize {
    usize::try_from(address).expect("the header is small")
}

/// Where a block has a link.
fn link(block: u64, number: usize) -> usize {
    position(block) + HEADER_SIZE + number * 8
}

fn put(header: &mut [u8], at: usize, bytes: &[u8]) {
    header[at..at + bytes.len()].copy_from_slice(bytes);
}

fn record_id(number: usize) -> u8 {
    u8::try_from(number + 1).expect("there are few")
}

/// How much later the local time is than UTC, in minutes.
fn offset_minutes(nanos: u64) -> i16 {
    let seconds = i64::try_from(nanos / 1_000_000_000).unwrap_or(0);
    let offset = Local.timestamp_opt(seconds, 0).earliest();
    offset
        .and_then(|time| i16::try_from(time.offset().fix().local_minus_utc() / 60).ok())
        .unwrap_or(0)
}

/// All first bytes of the records, then all second ones and so on, which compresses better.
fn transpose(records: &[u8]) -> Vec<u8> {
    (0..STORED_SIZE)
        .flat_map(|column| records.iter().skip(column).step_by(STORED_SIZE))
        .copied()
        .collect()
}

/// The part of a record from the identifier on.
type Fields = [u8; RECORD_SIZE - FRAME_AT - 1];

fn lin_fields(msg: &LinMessage) -> Result<(Kind, Fields), &'static str> {
    let mut record = [0; RECORD_SIZE - FRAME_AT - 1];
    record[0] = msg.frame.id().map_or(0, LinId::as_raw);
    record[1] = (msg.direction == Direction::Tx).into();
    let mut data: &[u8] = &[];
    let kind = match &msg.frame {
        LinEvent::Frame(f) => {
            data = f.data();
            record[12] = f.checksum();
            record[13] = (f.checksum_type() == Checksum::Enhanced).into();
            Kind::LinFrame
        }
        LinEvent::NoResponse(_) => Kind::LinNoResponse,
        LinEvent::Error(e) => {
            data = e.data();
            match e.kind() {
                LinErrorKind::Checksum => Kind::LinChecksumError,
                LinErrorKind::Sync => Kind::LinSyncError,
                _ => Kind::LinReceiveError,
            }
        }
        LinEvent::WakeUp => Kind::LinWakeUp,
        _ => return Err("MF4 files can't hold that a LIN bus goes to sleep"),
    };
    let len = u8::try_from(data.len()).unwrap_or(0);
    (record[2], record[3]) = (len, len);
    record[4..4 + data.len()].copy_from_slice(data);
    Ok((kind, record))
}

fn fields(msg: &Message) -> Result<(Kind, Fields), &'static str> {
    let (raw, extended) = raw_id(&msg.frame);
    let data = msg.frame.data();
    let mut dlc = u8::try_from(data.len()).unwrap_or(0);
    let (mut fd, mut brs, mut esi, mut error) = (false, false, false, 0);
    let kind = match &msg.frame {
        Frame::Data(_) => Kind::Data,
        Frame::Fd(f) => {
            dlc = len_to_dlc(data.len()).unwrap_or(15);
            (fd, brs, esi) = (true, f.brs(), f.esi());
            Kind::Data
        }
        Frame::Remote(f) => {
            dlc = f.dlc();
            Kind::Remote
        }
        Frame::Error(e) => {
            error = match e.protocol_violation {
                Some(
                    ProtocolViolation::Bit | ProtocolViolation::Bit0 | ProtocolViolation::Bit1,
                ) => 1,
                Some(ProtocolViolation::Form) => 2,
                Some(ProtocolViolation::Stuff) => 3,
                Some(ProtocolViolation::Crc) => 4,
                Some(ProtocolViolation::Ack) => 5,
                _ if e.class.contains(ErrorClass::NO_ACK) => 5,
                _ => 0,
            };
            Kind::Error
        }
        _ => return Err("MF4 files can't hold CAN XL frames"),
    };
    let mut record = [0; RECORD_SIZE - FRAME_AT - 1];
    record[..4].copy_from_slice(&raw.to_le_bytes());
    record[4] = extended.into();
    record[5] = dlc;
    record[6] = u8::try_from(data.len()).unwrap_or(0);
    record[7] = (msg.direction == Direction::Tx).into();
    record[8] = fd.into();
    record[9] = brs.into();
    record[10] = esi.into();
    record[11] = error;
    record[12..12 + data.len()].copy_from_slice(data);
    Ok((kind, record))
}
