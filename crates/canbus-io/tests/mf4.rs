//! MF4 files: those of data loggers, large ones, and what a crash leaves.
#![cfg(feature = "mf4")]

use std::io::{Cursor, Write as _};
use std::path::PathBuf;

use canbus_core::{
    Channel, DataFrame, Direction, ErrorClass, ErrorFrame, ErrorKind, FdFrame, Frame, Message,
    ProtocolViolation, Timestamp, TimestampSource, id,
};
use canbus_io::{Format, LogReader, LogWriter, WriteOptions};

/// When the recordings start, in nanoseconds.
const START: u64 = 1_700_000_000_125_000_000;

fn data(raw: u16, bytes: &[u8]) -> Frame {
    DataFrame::new(id::standard(raw).unwrap(), bytes)
        .unwrap()
        .into()
}

fn at(nanos: u64, frame: Frame) -> Message {
    let time = Timestamp::from_nanos(START + nanos, TimestampSource::Unknown);
    Message::new(frame, time).with_channel(0)
}

/// The messages in a file, and how many places are damaged.
fn parse(file: &[u8]) -> (Vec<Message>, u64) {
    let mut reader = LogReader::new(Format::Mf4, Cursor::new(file.to_vec())).unwrap();
    let messages = reader.by_ref().map(Result::unwrap).collect();
    (messages, reader.skipped_lines())
}

fn temporary(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("canbus-io-{name}-{}.mf4", std::process::id()))
}

/// Writes blocks one after another. Links to later ones are set when those are there.
struct Builder(Vec<u8>);

impl Builder {
    fn new(magic: [u8; 8], missing: u16) -> Self {
        let mut id = vec![0; 64];
        id[..8].copy_from_slice(&magic);
        id[8..16].copy_from_slice(b"4.11    ");
        id[16..24].copy_from_slice(b"test    ");
        id[28..30].copy_from_slice(&411_u16.to_le_bytes());
        id[60..62].copy_from_slice(&missing.to_le_bytes());
        let mut builder = Self(id);
        let mut data = START.to_le_bytes().to_vec();
        data.extend([0; 24]);
        builder.block(*b"##HD", &[0; 6], &data);
        // Programs may demand a history.
        let comment = b"<FHcomment><TX/><tool_id>t</tool_id><tool_vendor>t</tool_vendor>\
                        <tool_version>1</tool_version></FHcomment>\0";
        let comment = builder.block(*b"##MD", &[], comment);
        let mut time = START.to_le_bytes().to_vec();
        time.extend([0; 8]);
        let history = builder.block(*b"##FH", &[0, comment], &time);
        builder.link(64, 1, history);
        builder
    }

    fn block(&mut self, kind: [u8; 4], links: &[u64], data: &[u8]) -> u64 {
        self.0.resize(self.0.len().next_multiple_of(8), 0);
        let at = self.0.len() as u64;
        self.0.extend(kind);
        self.0.extend([0; 4]);
        let size = 24 + links.len() * 8 + data.len();
        self.0.extend((size as u64).to_le_bytes());
        self.0.extend((links.len() as u64).to_le_bytes());
        for link in links {
            self.0.extend(link.to_le_bytes());
        }
        self.0.extend(data);
        at
    }

    fn link(&mut self, block: u64, number: usize, to: u64) {
        let at = usize::try_from(block).unwrap() + 24 + number * 8;
        self.0[at..at + 8].copy_from_slice(&to.to_le_bytes());
    }

    fn text(&mut self, text: &str) -> u64 {
        self.block(*b"##TX", &[], format!("{text}\0").as_bytes())
    }

    /// `place` is the first byte, the first bit in it, and how many bits.
    #[allow(clippy::too_many_arguments)]
    fn channel(
        &mut self,
        next: u64,
        parts: u64,
        name: &str,
        kind: u8,
        data_type: u8,
        place: (u32, u8, u32),
        content: u64,
        conversion: u64,
    ) -> u64 {
        let name = self.text(name);
        let mut data = vec![kind, u8::from(kind == 2), data_type, place.1];
        data.extend(place.0.to_le_bytes());
        data.extend(place.2.to_le_bytes());
        data.resize(72, 0);
        let links = [next, parts, name, 0, conversion, content, 0, 0];
        self.block(*b"##CN", &links, &data)
    }

    fn group(&mut self, next: u64, first: u64, id: u64, flags: u16, count: u64, size: u32) -> u64 {
        let name = self.text("CAN");
        let source = self.block(*b"##SI", &[name, name, 0], &[2, 2, 0, 0, 0, 0, 0, 0]);
        let mut data = id.to_le_bytes().to_vec();
        data.extend(count.to_le_bytes());
        data.extend(flags.to_le_bytes());
        data.extend(u16::from(b'.').to_le_bytes());
        data.extend([0; 4]);
        data.extend(size.to_le_bytes());
        data.extend([0; 4]);
        // Data of variable length has no channels and no source.
        let links = if flags & 1 == 0 {
            [next, first, name, source, 0, 0]
        } else {
            [next, 0, 0, 0, 0, 0]
        };
        self.block(*b"##CG", &links, &data)
    }

    /// Frames as a data logger packs them, 13 bytes each: the time in units of 10 µs, then
    /// identifier and flags in bits, then where the data is.
    fn packed_frames(&mut self, content: u64) -> u64 {
        let mut factor = vec![1, 0, 0, 0, 0, 0, 2, 0];
        for value in [0.0, 0.0, 0.0, 1e-5_f64] {
            factor.extend(value.to_le_bytes());
        }
        let factor = self.block(*b"##CC", &[0; 4], &factor);
        let mut next = 0;
        for (name, place) in [
            ("ID", (5, 0, 29)),
            ("IDE", (8, 5, 1)),
            ("Dir", (8, 6, 1)),
            ("BusChannel", (9, 0, 2)),
            ("DLC", (9, 2, 4)),
            ("DataLength", (10, 0, 7)),
        ] {
            let name = format!("CAN_DataFrame.{name}");
            next = self.channel(next, 0, &name, 0, 0, place, 0, 0);
        }
        let name = "CAN_DataFrame.DataBytes";
        next = self.channel(next, 0, name, 1, 10, (11, 0, 16), content, 0);
        let frame = self.channel(0, next, "CAN_DataFrame", 0, 10, (5, 0, 64), 0, 0);
        self.channel(frame, 0, "Timestamp", 2, 0, (0, 0, 40), 0, factor)
    }
}

fn packed_frame(time: u64, raw: u32, extended: bool, tx: bool, size: u8, place: u16) -> Vec<u8> {
    let mut record = time.to_le_bytes()[..5].to_vec();
    let id = raw | u32::from(extended) << 29 | u32::from(tx) << 30;
    record.extend(id.to_le_bytes());
    record.push(1 | size << 2);
    record.push(size);
    record.extend(place.to_le_bytes());
    record
}

fn packed_messages() -> Vec<Message> {
    let mut messages = vec![
        at(0, data(0x123, &[1, 2, 3])),
        at(1_230_000, data(0x7FF, &[])),
        at(2_000_000, data(0x1, &[9; 8])),
    ];
    for msg in &mut messages {
        msg.channel = Some(Channel::Index(1));
    }
    messages[2].direction = Direction::Tx;
    messages
}

#[test]
fn unfinished_file_of_a_logger() {
    // The data of the frames is in records of its own, after the frame or before it.
    let mut file = Builder::new(*b"UnFinMF ", 0b10_0101);
    let bytes = file.group(0, 0, 2, 1, 0, 0);
    let time = file.packed_frames(bytes);
    let frames = file.group(bytes, time, 1, 2, 0, 13);
    let group = file.block(*b"##DG", &[0, frames, 0, 0], &[1, 0, 0, 0, 0, 0, 0, 0]);
    file.link(64, 0, group);
    let content = file.block(*b"##DT", &[], &[]);
    file.link(group, 2, content);
    let mut add = |id: u8, record: &[u8]| {
        file.0.push(id);
        file.0.extend(record);
    };
    add(1, &packed_frame(0, 0x123, false, false, 3, 0));
    add(2, &[3, 0, 0, 0, 1, 2, 3]);
    add(2, &[0, 0, 0, 0]);
    add(2, &[8, 0, 0, 0, 9, 9, 9, 9, 9, 9, 9, 9]);
    add(1, &packed_frame(123, 0x7FF, false, false, 0, 7));
    add(1, &packed_frame(200, 0x1, false, true, 8, 11));
    assert_eq!(parse(&file.0), (packed_messages(), 0));

    // The end of the last record is missing.
    let cut = &file.0[..file.0.len() - 1];
    assert_eq!(parse(cut).0, packed_messages()[..2]);
}

#[test]
fn sorted_files_with_data_elsewhere() {
    // In a signal data block, which is deflated and in a list.
    let mut file = Builder::new(*b"MDF     ", 0);
    let mut signal = Vec::new();
    signal.extend([3, 0, 0, 0, 1, 2, 3]);
    signal.extend([0; 4]);
    signal.extend([8, 0, 0, 0, 9, 9, 9, 9, 9, 9, 9, 9]);
    let mut lists = Vec::new();
    // The middle of a frame's data is between the two blocks.
    for part in [&signal[..17], &signal[17..]] {
        let mut packed =
            flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
        packed.write_all(part).unwrap();
        let packed = packed.finish().unwrap();
        let mut data = b"SD\0\0\0\0\0\0".to_vec();
        data.extend((part.len() as u64).to_le_bytes());
        data.extend((packed.len() as u64).to_le_bytes());
        data.extend(packed);
        lists.push(file.block(*b"##DZ", &[], &data));
    }
    let mut data = vec![0, 0, 0, 0, 2, 0, 0, 0];
    data.extend([0_u64, 17].iter().flat_map(|n| n.to_le_bytes()));
    let list = file.block(*b"##DL", &[0, lists[0], lists[1]], &data);
    let list = file.block(*b"##HL", &[list], &[0; 8]);

    // Two groups that take turns, and one that holds something else.
    let mut next = 0;
    let frames = [
        packed_frame(0, 0x123, false, false, 3, 0),
        packed_frame(123, 0x7FF, false, false, 0, 7),
        packed_frame(200, 0x1, false, true, 8, 11),
    ];
    for records in [[&frames[0], &frames[2]].as_slice(), &[&frames[1]]] {
        let time = file.packed_frames(list);
        let group = file.group(0, time, 0, 2, records.len() as u64, 13);
        let records: Vec<u8> = records.iter().copied().flatten().copied().collect();
        // More is there than belongs to it.
        let content = file.block(*b"##DT", &[], &[records, vec![0xFF; 13]].concat());
        next = file.block(*b"##DG", &[next, group, content, 0], &[0; 8]);
    }
    let speed = file.channel(0, 0, "speed", 0, 0, (0, 0, 8), 0, 0);
    let group = file.group(0, speed, 0, 0, 1, 1);
    let content = file.block(*b"##DT", &[], &[1]);
    next = file.block(*b"##DG", &[next, group, content, 0], &[0; 8]);
    file.link(64, 0, next);
    assert_eq!(parse(&file.0), (packed_messages(), 0));
}

/// Enough messages for several blocks.
fn many() -> Vec<Message> {
    (0..5000_u16)
        .map(|n| at(u64::from(n) * 1001, data(n % 0x800, &n.to_le_bytes())))
        .collect()
}

#[test]
fn large_files() {
    let messages = many();
    for level in [0, 1, 9] {
        let path = temporary(&format!("large-{level}"));
        let options = WriteOptions::new().compression(level);
        let mut writer = LogWriter::create(&path, options).unwrap();
        for msg in &messages {
            writer.write(msg).unwrap();
        }
        // It is about as large as it says.
        assert!(writer.size() > 10_000);

        // What is there before the end, as after a crash.
        let unfinished = std::fs::read(&path).unwrap();
        assert!(unfinished.starts_with(b"UnFinMF "));
        let (back, _) = parse(&unfinished);
        assert!(back.len() >= 1500, "{}", back.len());
        assert_eq!(back, messages[..back.len()]);

        writer.finish().unwrap();
        let finished = std::fs::read(&path).unwrap();
        assert!(finished.starts_with(b"MDF     "));
        assert_eq!(parse(&finished), (messages.clone(), 0));
        let back: Vec<Message> = canbus_io::read(&path)
            .unwrap()
            .map(Result::unwrap)
            .collect();
        assert_eq!(back, messages);
        std::fs::remove_file(&path).unwrap();
        let size = finished.len();
        assert_eq!(
            size > 5000 * 86,
            level == 0,
            "{size} bytes at level {level}"
        );
    }
}

#[test]
fn a_file_without_messages() {
    let path = temporary("empty");
    canbus_io::create(&path).unwrap().finish().unwrap();
    assert_eq!(canbus_io::read(&path).unwrap().count(), 0);
    std::fs::remove_file(&path).unwrap();
}

#[test]
fn what_is_kept() {
    let error = ErrorFrame::new(ErrorClass::BUS_ERROR | ErrorClass::PROTOCOL);
    let missing_ack = ErrorFrame::new(ErrorClass::BUS_ERROR | ErrorClass::NO_ACK);
    let fd = FdFrame::new(id::extended(0x1234).unwrap(), &[7; 48]).unwrap();
    let messages = [
        at(0, data(1, &[1])),
        at(
            1,
            error.with_protocol_violation(ProtocolViolation::Crc).into(),
        ),
        at(2, missing_ack.into()),
        at(3, fd.with_esi(true).into()).with_channel(200),
        // Earlier than the last one
        at(1, data(2, &[])),
    ];
    let path = temporary("kept");
    let mut writer = canbus_io::create(&path).unwrap();
    for msg in &messages {
        writer.write(msg).unwrap();
    }
    writer.finish().unwrap();
    let mut reader = canbus_io::read(&path).unwrap();
    assert_eq!(reader.start().unwrap().as_nanos(), START);
    let back: Vec<Message> = reader.by_ref().map(Result::unwrap).collect();
    assert_eq!(back[..4], messages[..4]);
    assert_eq!(back[4], at(3, data(2, &[])));
    drop(reader);
    std::fs::remove_file(&path).unwrap();
}

#[test]
fn files_that_can_not_be_read() {
    let kind = |bytes: &[u8]| {
        LogReader::new(Format::Mf4, Cursor::new(bytes.to_vec()))
            .unwrap_err()
            .kind()
    };
    assert_eq!(kind(b""), ErrorKind::InvalidInput);
    assert_eq!(kind(&[b'x'; 1000]), ErrorKind::InvalidInput);
    let file = Builder::new(*b"MDF     ", 0).0;
    assert_eq!(kind(&file[..64]), ErrorKind::InvalidInput);
    let mut old = file;
    old[28..30].copy_from_slice(&330_u16.to_le_bytes());
    assert_eq!(kind(&old), ErrorKind::Unsupported);
    let options = WriteOptions::new();
    let err = LogWriter::create(std::env::temp_dir().join("x.mf4.gz"), options).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Unsupported);
}
