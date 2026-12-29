//! What only BLF files have: other objects, containers, and damage inside of them.
//! `logs.rs` tests what all formats do.
#![cfg(feature = "blf")]

use std::io::{Cursor, Write as _};

use canbus_core::{
    Channel, DataFrame, Direction, ErrorClass, ErrorFrame, ErrorKind, FdFrame, Frame, Message,
    RemoteFrame, Timestamp, TimestampSource, id,
};
use canbus_io::blf::Reader;
use canbus_io::{Format, LogReader, LogWriter, WriteOptions};

/// 14 November 2023, 22:13:20.125, a Tuesday.
const START: u64 = 1_700_000_000_125_000_000;

fn time(nanos: u64) -> Timestamp {
    Timestamp::from_nanos(nanos, TimestampSource::Unknown)
}

fn file_header() -> Vec<u8> {
    let mut header = b"LOGG".to_vec();
    header.extend(144u32.to_le_bytes());
    header.resize(40, 0);
    for part in [2023u16, 11, 2, 14, 22, 13, 20, 125] {
        header.extend(part.to_le_bytes());
    }
    header.resize(144, 0);
    header
}

/// An object with a header of version 1, and `time` in nanoseconds.
fn object(kind: u32, time: u64, data: &[u8]) -> Vec<u8> {
    let mut object = b"LOBJ".to_vec();
    object.extend(32u16.to_le_bytes());
    object.extend(1u16.to_le_bytes());
    object.extend(u32::try_from(32 + data.len()).unwrap().to_le_bytes());
    object.extend(kind.to_le_bytes());
    object.extend(2u32.to_le_bytes());
    object.extend([0; 4]);
    object.extend(time.to_le_bytes());
    object.extend(data);
    object
}

fn container(method: u16, contents: &[u8]) -> Vec<u8> {
    let data = if method == 2 {
        let mut encoder =
            flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
        encoder.write_all(contents).unwrap();
        encoder.finish().unwrap()
    } else {
        contents.to_vec()
    };
    let mut container = b"LOBJ".to_vec();
    container.extend(16u16.to_le_bytes());
    container.extend(1u16.to_le_bytes());
    container.extend(u32::try_from(32 + data.len()).unwrap().to_le_bytes());
    container.extend(10u32.to_le_bytes());
    container.extend(method.to_le_bytes());
    container.extend([0; 6]);
    container.extend(u32::try_from(contents.len()).unwrap().to_le_bytes());
    container.extend([0; 4]);
    container.extend(data);
    container
}

/// A classic frame with one byte, `n`, at `n` nanoseconds.
fn numbered(n: u8) -> Vec<u8> {
    let mut data = vec![1, 0, 0, 1, 0x23, 1, 0, 0, n];
    data.resize(16, 0);
    object(1, n.into(), &data)
}

/// The messages, how many places were damaged, and how many other objects there are.
fn read(file: Vec<u8>) -> (Vec<Message>, u64, u64) {
    let mut reader = LogReader::new(Format::Blf, Cursor::new(file)).unwrap();
    let messages = reader.by_ref().map(Result::unwrap).collect();
    (messages, reader.skipped_lines(), reader.other_objects())
}

/// What [`numbered`] objects are in a file.
fn numbers(file: Vec<u8>) -> (Vec<u8>, u64) {
    let (messages, damaged, _) = read(file);
    let number = |m: Message| {
        assert_eq!(m.timestamp.as_nanos() - START, m.frame.data()[0].into());
        m.frame.data()[0]
    };
    (messages.into_iter().map(number).collect(), damaged)
}

#[test]
fn every_kind_of_object() {
    let std = |raw| id::standard(raw).unwrap();
    let ext = |raw| id::extended(raw).unwrap();
    let error = Frame::from(ErrorFrame::new(ErrorClass::BUS_ERROR));
    let mut objects = Vec::new();
    let mut expected: Vec<(Frame, Option<u32>, Direction)> = Vec::new();

    // CAN_MESSAGE2, whose data more fields follow. A DLC above 8 means 8.
    let mut data = vec![2, 0, 1, 9, 0x23, 1, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8];
    data.extend([0xFF; 8]);
    objects.push(object(86, 0, &data));
    let bytes = [1, 2, 3, 4, 5, 6, 7, 8];
    let frame = DataFrame::new(std(0x123), &bytes).unwrap();
    expected.push((frame.into(), Some(1), Direction::Tx));

    // A remote frame without a channel.
    let data = [0, 0, 0x80, 3, 5, 0, 0, 0x80, 0, 0, 0, 0, 0, 0, 0, 0];
    objects.push(object(1, 0, &data));
    let frame = RemoteFrame::new(ext(5), 3).unwrap();
    expected.push((frame.into(), None, Direction::Rx));

    // CAN_FD_MESSAGE of a classic frame.
    let mut data = vec![
        1, 0, 0, 2, 0x23, 1, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0,
    ];
    data.extend([7, 8]);
    data.resize(84, 0);
    objects.push(object(100, 0, &data));
    let frame = DataFrame::new(std(0x123), &[7, 8]).unwrap();
    expected.push((frame.into(), Some(0), Direction::Rx));

    // CAN_FD_MESSAGE_64: with 9 (12 bytes) as its DLC, fields after its 12 bytes, ...
    let fd_64 = |valid: u8, flags: u32, extra: u8, data: &[u8]| {
        let mut head = vec![3, 9, valid, 0, 0x34, 0x12, 0, 0x80, 0, 0, 0, 0];
        head.extend(flags.to_le_bytes());
        head.resize(34, 0);
        head.extend([1, extra, 0, 0, 0, 0]);
        head.extend(data);
        object(101, 0, &head)
    };
    let bytes = [9; 12];
    objects.push(fd_64(
        12,
        0x7000,
        32 + 40 + 12,
        &[[9; 12], [0xEE; 12]].concat(),
    ));
    let frame = FdFrame::new(ext(0x1234), &bytes).unwrap();
    let both = frame.with_brs(true).with_esi(true);
    expected.push((both.into(), Some(2), Direction::Tx));
    // ... with less data than it says, ...
    objects.push(fd_64(12, 0x1000, 0, &bytes[..5]));
    let short = FdFrame::new(ext(0x1234), &[9, 9, 9, 9, 9, 0, 0, 0, 0, 0, 0, 0]).unwrap();
    expected.push((short.into(), Some(2), Direction::Tx));
    // ... and remote.
    objects.push(fd_64(0, 0x10, 0, &[]));
    let frame = RemoteFrame::new(ext(0x1234), 8).unwrap();
    expected.push((frame.into(), Some(2), Direction::Tx));

    // CAN_ERROR, CAN_ERROR_EXT and CAN_FD_ERROR_64.
    objects.push(object(2, 0, &[1, 0, 0, 0]));
    objects.push(object(73, 0, &[1; 32]));
    objects.push(object(104, 0, &[4; 60]));
    expected.push((error.clone(), Some(0), Direction::Rx));
    expected.push((error.clone(), Some(0x100), Direction::Rx));
    expected.push((error, Some(3), Direction::Rx));

    let file = [file_header(), container(2, &objects.concat())].concat();
    let (messages, damaged, _) = read(file);
    assert_eq!(damaged, 0);
    let got: Vec<_> = messages
        .into_iter()
        .map(|m| (m.frame, m.channel, m.direction))
        .collect();
    let expected: Vec<_> = expected
        .into_iter()
        .map(|(frame, channel, direction)| (frame, channel.map(Channel::Index), direction))
        .collect();
    assert_eq!(got, expected);
}

#[test]
fn times() {
    // In units of 10 µs.
    let mut coarse = numbered(1);
    coarse[16] = 1;
    coarse[24] = 5;
    // A header of version 2, with the original time after the time.
    let mut second = numbered(2);
    second.splice(32..32, [0xFF; 8]);
    (second[4], second[6], second[8]) = (40, 2, 56);
    let file = [file_header(), container(2, &[coarse, second].concat())].concat();
    let (messages, damaged, _) = read(file.clone());
    let times: Vec<u64> = messages
        .iter()
        .map(|m| m.timestamp.as_nanos() - START)
        .collect();
    assert_eq!((times, damaged), (vec![50_000, 2], 0));

    // Without a start in the header, times are since the start.
    let mut file = file;
    file[40..56].fill(0);
    assert_eq!(read(file).0[1].timestamp, time(2));
}

#[test]
fn other_objects() {
    let text = object(65, 7, b"a comment");
    let contents = [numbered(1), text.clone(), vec![0; 3], numbered(2)].concat();
    let file = [file_header(), container(2, &contents)].concat();
    let (messages, damaged, others) = read(file.clone());
    assert_eq!((messages.len(), damaged, others), (2, 0, 1));

    let mut reader = Reader::new(Cursor::new(file)).unwrap();
    assert_eq!(reader.header().start, Some(time(START)));
    assert_eq!(reader.header().end, None);
    let first = reader.next_object().unwrap().unwrap();
    assert!(first.message().unwrap().is_ok());
    let second = reader.next_object().unwrap().unwrap();
    assert!(second.message().is_none());
    assert_eq!((second.kind(), second.data()), (65, &b"a comment"[..]));
    assert_eq!(second.header(), &text[..32]);
    assert_eq!(second.timestamp(), Some(time(START + 7)));
    assert!(reader.next_object().unwrap().is_some());
    assert!(reader.next_object().unwrap().is_none());
    assert!(reader.next_object().unwrap().is_none());
}

#[test]
fn objects_can_be_anywhere() {
    let objects: Vec<u8> = (0..20).flat_map(numbered).collect();
    let all: Vec<u8> = (0..20).collect();
    // Continued in the next container, whatever the split.
    for split in [1, 3, 15, 16, 31, 47, 48, 49, 100] {
        let mut file = file_header();
        for (i, part) in objects.chunks(split).enumerate() {
            file.extend(container(if i % 3 == 0 { 0 } else { 2 }, part));
        }
        assert_eq!(numbers(file), (all.clone(), 0), "{split}");
    }
    // Without a container.
    let file = [file_header(), objects].concat();
    assert_eq!(numbers(file), (all, 0));
}

#[test]
fn a_file_that_is_cut_off() {
    // One container whole, and one of which only a part is there.
    let mut noise = 1u32;
    let mut contents = |numbers: std::ops::Range<u8>| -> Vec<u8> {
        let object = |n| {
            let mut object = numbered(n);
            // So that it can't be compressed much.
            for byte in &mut object[41..48] {
                noise = noise.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                *byte = noise.to_be_bytes()[0];
            }
            object
        };
        numbers.flat_map(object).collect()
    };
    for method in [0, 2] {
        let first = [file_header(), container(method, &contents(0..10))].concat();
        let file = [first.clone(), container(method, &contents(10..100))].concat();
        let mut most = 0;
        for cut in (first.len()..file.len()).step_by(7) {
            let (got, damaged) = numbers(file[..cut].to_vec());
            let expected: Vec<u8> = (0..100).take(got.len()).collect();
            assert_eq!(got, expected);
            assert!(got.len() >= 10);
            assert!(damaged <= 1);
            assert!(damaged == 1 || cut < first.len() + 4, "{cut}");
            most = got.len();
        }
        assert!(most > 90, "{most}");
    }
}

#[test]
fn damage_in_the_middle() {
    let part = |numbers: std::ops::Range<u8>| -> Vec<u8> { numbers.flat_map(numbered).collect() };
    let good = |numbers| container(2, &part(numbers));
    let all = |numbers: &[std::ops::Range<u8>]| -> Vec<u8> {
        numbers.iter().cloned().flatten().collect()
    };

    // Garbage between containers.
    let file = [file_header(), good(0..5), vec![0xAA; 50], good(5..9)].concat();
    assert_eq!(numbers(file), (all(&[0..5, 5..9]), 1));

    // A container that can't be decompressed, or not known how.
    let mut broken = good(5..9);
    broken[32..40].fill(0xFF);
    let file = [file_header(), good(0..5), broken, good(9..12)].concat();
    assert_eq!(numbers(file), (all(&[0..5, 9..12]), 1));
    let unknown = container(7, &part(5..9));
    let file = [file_header(), good(0..5), unknown, good(9..12)].concat();
    assert_eq!(numbers(file), (all(&[0..5, 9..12]), 1));

    // An object that starts in a container and would end in the lost one.
    let objects = part(0..5);
    let cut = container(2, &objects[..objects.len() - 9]);
    let file = [file_header(), cut, container(7, &[1]), good(9..12)].concat();
    assert_eq!(numbers(file), (all(&[0..4, 9..12]), 1));

    // An object with a wrong size.
    for size in [0u32, 20, 0x00FF_FFFF, u32::MAX] {
        let mut objects = part(0..9);
        objects[5 * 48 + 8..5 * 48 + 12].copy_from_slice(&size.to_le_bytes());
        let file = [file_header(), container(2, &objects)].concat();
        assert_eq!(numbers(file), (all(&[0..5, 6..9]), 1), "{size}");
    }

    // A message that makes no sense.
    let mut objects = part(0..3);
    objects[48 + 32 + 5] = 0x08;
    let file = [file_header(), container(2, &objects)].concat();
    assert_eq!(numbers(file), (all(&[0..1, 2..3]), 1));
}

#[test]
fn what_is_no_blf_file() {
    for bytes in [vec![], b"LOGG".to_vec(), vec![b'x'; 1000]] {
        let err = LogReader::new(Format::Blf, Cursor::new(bytes)).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
    }
}

#[test]
fn a_reader_can_be_dropped_early() {
    let objects: Vec<u8> = (0..200).flat_map(numbered).collect();
    let mut file = file_header();
    for _ in 0..500 {
        file.extend(container(0, &objects));
    }
    let mut reader = LogReader::new(Format::Blf, Cursor::new(file)).unwrap();
    assert!(reader.next().is_some());
}

#[test]
fn files_that_are_written() {
    let dir = std::env::temp_dir().join(format!("canbus-io-blf-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let frame = DataFrame::new(id::standard(1).unwrap(), &[1; 8]).unwrap();
    let message = |n: u64| Message::new(Frame::from(frame), time(START + n * 100_123_457));
    let mut sizes = Vec::new();
    for level in [0, 1, 9] {
        let path = dir.join("out.blf");
        let options = WriteOptions::new().compression(level).channel("left", 7);
        let mut writer = LogWriter::create(&path, options).unwrap();
        for n in 0..10_000 {
            writer.write(&message(n).with_channel("left")).unwrap();
        }
        let estimate = writer.size();
        writer.finish().unwrap();
        let size = std::fs::metadata(&path).unwrap().len();
        assert!(size <= estimate + 64, "{size} {estimate}");
        sizes.push(size);

        let header = *Reader::open(&path).unwrap().header();
        assert_eq!(header.objects, 10_000);
        assert_eq!(header.file_size, size);
        assert_eq!(header.uncompressed_size, 144 + 480_000 + 4 * 32);
        assert_eq!(header.start, Some(time(START)));
        // Whole milliseconds.
        let end = message(9999).timestamp.as_nanos();
        assert_eq!(header.end, Some(time(end - end % 1_000_000)));

        let mut count = 0;
        for (msg, n) in canbus_io::read(&path).unwrap().zip(0..) {
            assert_eq!(msg.unwrap(), message(n).with_channel(6));
            count += 1;
        }
        assert_eq!(count, 10_000);
    }
    assert!(sizes[0] > 480_000 && sizes[1] < sizes[0] && sizes[2] <= sizes[1]);

    // Without messages.
    let path = dir.join("empty.blf");
    canbus_io::create(&path).unwrap().finish().unwrap();
    let mut reader = canbus_io::read(&path).unwrap();
    assert!(reader.next().is_none());
    assert_eq!(reader.skipped_lines(), 0);
    assert_eq!(std::fs::metadata(&path).unwrap().len(), 144);

    let err = canbus_io::create(dir.join("a.blf.gz")).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Unsupported);
    // Reading it works.
    #[cfg(feature = "gz")]
    {
        let file = std::fs::File::create(dir.join("a.blf.gz")).unwrap();
        let mut encoder = flate2::write::GzEncoder::new(file, flate2::Compression::default());
        let content = std::fs::read(dir.join("out.blf")).unwrap();
        encoder.write_all(&content).unwrap();
        encoder.finish().unwrap();
        assert_eq!(
            canbus_io::read(dir.join("a.blf.gz")).unwrap().count(),
            10_000
        );
        // Damage to the outer compression is an error, not the end.
        let whole = std::fs::read(dir.join("a.blf.gz")).unwrap();
        std::fs::write(dir.join("b.blf.gz"), &whole[..whole.len() / 2]).unwrap();
        let last = canbus_io::read(dir.join("b.blf.gz")).unwrap().last();
        assert_eq!(last.unwrap().unwrap_err().kind(), ErrorKind::Operation);
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn times_before_1990_are_kept() {
    #[derive(Clone, Default)]
    struct Shared(std::sync::Arc<std::sync::Mutex<Vec<u8>>>);
    impl std::io::Write for Shared {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().write(bytes)
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let out = Shared::default();
    let mut writer = LogWriter::new(Format::Blf, out.clone(), WriteOptions::new()).unwrap();
    let frame = DataFrame::new(id::standard(1).unwrap(), &[]).unwrap();
    for t in [5_125_000_001, 6_000_000_000, 5_000_000_000] {
        writer.write(&Message::new(frame.into(), time(t))).unwrap();
    }
    writer.finish().unwrap();
    let file = out.0.lock().unwrap().clone();
    let times: Vec<u64> = read(file)
        .0
        .iter()
        .map(|m| m.timestamp.as_nanos())
        .collect();
    assert_eq!(times, [5_125_000_001, 6_000_000_000, 5_000_000_000]);
}

mod lin {
    use canbus_core::lin::{
        Checksum, LinError, LinErrorKind, LinEvent, LinFrame, LinId, LinMessage,
    };

    use super::*;

    fn id(raw: u8) -> LinId {
        LinId::new(raw).unwrap()
    }

    fn read(bytes: Vec<u8>) -> Vec<LinMessage> {
        let mut reader = Reader::new(Cursor::new(bytes)).unwrap();
        let mut messages = Vec::new();
        while let Some(object) = reader.next_object().unwrap() {
            messages.extend(object.lin_message().map(Result::unwrap));
        }
        messages
    }

    #[test]
    fn round_trip() {
        let frame = LinFrame::new(id(0x21), &[1, 2, 3]).unwrap();
        let error = |kind| LinError::new(kind).with_id(id(0x22));
        let events: Vec<LinEvent> = vec![
            frame.into(),
            frame.with_checksum(Checksum::Classic).into(),
            LinEvent::NoResponse(id(0x23)),
            error(LinErrorKind::Checksum).with_data(&[4, 5]).into(),
            error(LinErrorKind::Other(Some(3))).into(),
            LinError::new(LinErrorKind::Sync).into(),
            LinEvent::Sleep,
            LinEvent::WakeUp,
        ];
        let path = std::env::temp_dir().join(format!("canbus-io-lin-{}.blf", std::process::id()));
        let mut log = canbus_io::create(&path).unwrap();
        let messages: Vec<_> = (0..)
            .zip(events)
            .map(|(n, event)| {
                let msg = LinMessage::new(event, time(START + n)).with_channel(1);
                match n {
                    0 => msg.with_direction(Direction::Tx),
                    _ => msg,
                }
            })
            .collect();
        for msg in &messages {
            log.write_lin(msg).unwrap();
        }
        // Along with a CAN message.
        let can = DataFrame::new(canbus_core::id::standard(1).unwrap(), &[1]).unwrap();
        log.write(&Message::new(can.into(), time(START + 9)))
            .unwrap();
        log.finish().unwrap();
        assert_eq!(read(std::fs::read(&path).unwrap()), messages);
        let mut reader = canbus_io::read(&path).unwrap();
        assert_eq!(reader.by_ref().count(), 1);
        assert_eq!(reader.other_objects(), 8);
        std::fs::remove_file(&path).unwrap();
    }

    #[test]
    fn newer_objects() {
        let mut data = vec![0; 128];
        data[12] = 2; // the channel
        data[37..39].copy_from_slice(&[0x10, 2]);
        data[112..114].copy_from_slice(&[7, 8]);
        let frame = LinFrame::new(id(0x10), &[7, 8]).unwrap();
        data[120] = frame.checksum();
        data[122] = 1;
        let mut bytes = file_header();
        let mut contents = object(57, 0, &data);
        contents.extend(object(60, 1, &data));
        contents.extend(object(58, 2, &data[..40]));
        bytes.extend(container(0, &contents));
        let messages = read(bytes);
        assert_eq!(messages[0].frame, frame.into());
        assert_eq!(messages[0].direction, Direction::Tx);
        assert_eq!(messages[0].channel, Some(Channel::Index(1)));
        let error = LinError::new(LinErrorKind::Checksum).with_id(id(0x10));
        assert_eq!(messages[1].frame, error.with_data(&[7, 8]).into());
        assert_eq!(messages[2].frame, LinEvent::NoResponse(id(0x10)));
    }

    #[test]
    fn malformed_and_other_formats() {
        let mut bytes = file_header();
        bytes.extend(container(0, &object(11, 0, &[1, 0, 5, 8, 1, 2])));
        let mut reader = Reader::new(Cursor::new(bytes)).unwrap();
        let object = reader.next_object().unwrap().unwrap();
        let err = object.lin_message().unwrap().unwrap_err();
        assert_eq!(err.kind(), ErrorKind::InvalidInput);

        let output = Cursor::new(Vec::new());
        let mut log = LogWriter::new(Format::Asc, output, WriteOptions::new()).unwrap();
        let msg = LinMessage::new(LinEvent::WakeUp, time(START));
        assert_eq!(
            log.write_lin(&msg).unwrap_err().kind(),
            ErrorKind::Unsupported
        );
    }
}

#[test]
fn a_continued_file_has_a_header_for_all_of_it() {
    let path = std::env::temp_dir().join(format!("canbus-io-continued-{}.blf", std::process::id()));
    // Its times are since the first start, so a second start changes nothing.
    for n in 0..3 {
        let mut writer = LogWriter::append(&path, WriteOptions::new()).unwrap();
        let frame = DataFrame::new(id::standard(1).unwrap(), &[1]).unwrap();
        let msg = Message::new(Frame::from(frame), time(START + n * 2_000_000_000));
        writer.write(&msg).unwrap();
        writer.finish().unwrap();
    }
    let size = std::fs::metadata(&path).unwrap().len();
    let mut reader = Reader::open(&path).unwrap();
    let header = *reader.header();
    let mut times = Vec::new();
    while let Some(object) = reader.next_object().unwrap() {
        times.push(object.timestamp().unwrap().as_nanos() - START);
    }
    std::fs::remove_file(&path).unwrap();
    assert_eq!(times, [0, 2_000_000_000, 4_000_000_000]);
    assert_eq!(header.objects, 3);
    assert_eq!(header.file_size, size);
    assert_eq!(header.start, Some(time(START)));
    assert_eq!(header.end, Some(time(START + 4_000_000_000)));
}
