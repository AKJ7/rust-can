//! What came after python-can's formats: pcap and pcapng, LIN and CAN XL in the others, going
//! to a time, and recording with triggers.

use std::fs;
use std::io::{Cursor, Write};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use canbus_core::lin::{Checksum, LinError, LinErrorKind, LinEvent, LinFrame, LinId, LinMessage};
use canbus_core::{
    Channel, DataFrame, Direction, ErrorClass, ErrorFrame, ErrorKind, FdFrame, Frame, Listener,
    Message, RemoteFrame, Timestamp, TimestampSource, XlFrame, id,
};
use canbus_io::{
    Entry, Format, LogReader, LogWriter, TrcVersion, TriggeredWriter, WriteOptions, convert, read,
};
use proptest::prelude::*;

const START: u64 = 1_700_000_000_125_000_000;

fn time(nanos: u64) -> Timestamp {
    Timestamp::from_nanos(START + nanos, TimestampSource::Unknown)
}

fn can(nanos: u64, frame: impl Into<Frame>) -> Message {
    Message::new(frame.into(), time(nanos)).with_channel("can0")
}

fn numbered(nanos: u64, n: u32) -> Message {
    let id = id::standard(0x100).unwrap();
    can(nanos, DataFrame::new(id, &n.to_be_bytes()).unwrap())
}

fn xl() -> XlFrame {
    XlFrame::new(0x123, &[0xAB; 300])
        .unwrap()
        .with_vcid(0x45)
        .with_sdt(6)
        .with_af(0x1234_5678)
        .with_sec(true)
        .with_rrs(true)
}

fn lin_id(raw: u8) -> LinId {
    LinId::new(raw).unwrap()
}

/// One of each kind that LIN has.
fn lin_messages() -> Vec<LinMessage> {
    let frame = |id, data: &[u8]| LinFrame::new(lin_id(id), data).unwrap();
    let error = |kind| LinError::new(kind).with_id(lin_id(0x11));
    let events: [LinEvent; 9] = [
        frame(0x2D, &[0, 0xF0, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]).into(),
        frame(5, &[1]).with_checksum(Checksum::Classic).into(),
        frame(0x3C, &[1, 2, 3, 4, 5]).into(),
        LinEvent::NoResponse(lin_id(0x33)),
        error(LinErrorKind::Checksum).with_data(&[7, 8]).into(),
        error(LinErrorKind::Other(None)).with_data(&[9]).into(),
        LinError::new(LinErrorKind::Sync).into(),
        LinEvent::WakeUp,
        LinEvent::Sleep,
    ];
    let messages = (0..).zip(events).map(|(n, event)| {
        // Only frames say whose they were in all formats.
        let sent = n == 1;
        let direction = if sent { Direction::Tx } else { Direction::Rx };
        LinMessage::new(event, time(n * 1_000_000))
            .with_channel(u32::from(sent))
            .with_direction(direction)
    });
    messages.collect()
}

struct Dir(PathBuf);

impl Dir {
    fn new(name: &str) -> Self {
        let path = std::env::temp_dir().join(format!("canbus-io-{name}-{}", std::process::id()));
        fs::create_dir_all(&path).unwrap();
        Self(path)
    }

    /// The files in it, in the order of their names.
    fn files(&self) -> Vec<PathBuf> {
        let files = fs::read_dir(&self.0).unwrap();
        let mut files: Vec<PathBuf> = files.map(|f| f.unwrap().path()).collect();
        files.sort();
        files
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[derive(Clone, Default)]
struct Buffer(Arc<Mutex<Vec<u8>>>);

impl Write for Buffer {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// The file, and which entries the format can hold.
fn write(format: Format, options: WriteOptions, entries: &[Entry]) -> (Vec<u8>, Vec<Entry>) {
    let buffer = Buffer::default();
    let mut log = LogWriter::new(format, buffer.clone(), options).unwrap();
    let mut held = Vec::new();
    for entry in entries {
        match log.write_entry(entry) {
            Ok(()) => held.push(entry.clone()),
            Err(e) => assert_eq!(e.kind(), ErrorKind::Unsupported, "{e}"),
        }
    }
    log.finish().unwrap();
    let bytes = buffer.0.lock().unwrap().clone();
    (bytes, held)
}

fn entries(format: Format, bytes: &[u8]) -> (Vec<Entry>, u64) {
    let mut log = LogReader::new(format, Cursor::new(bytes.to_vec())).unwrap();
    let mut entries = Vec::new();
    while let Some(entry) = log.next_entry() {
        entries.push(entry.unwrap());
    }
    (entries, log.skipped_lines())
}

fn frames(entries: &[Entry]) -> Vec<Frame> {
    let frames = entries.iter().filter_map(|entry| match entry {
        Entry::Can(msg) => Some(msg.frame.clone()),
        _ => None,
    });
    frames.collect()
}

fn every_can_frame() -> Vec<Entry> {
    let id = id::standard(0x7FF).unwrap();
    let extended = id::extended(0x123).unwrap();
    let error = ErrorFrame::new(ErrorClass::BUS_ERROR | ErrorClass::NO_ACK);
    let fd = |len| FdFrame::new(extended, &vec![7; len]).unwrap();
    let frames: [Frame; 9] = [
        DataFrame::new(id, &[]).unwrap().into(),
        DataFrame::new(extended, &[1, 2, 3]).unwrap().into(),
        RemoteFrame::new(id, 5).unwrap().into(),
        fd(0).into(),
        fd(3).with_esi(true).into(),
        fd(64).with_brs(true).into(),
        fd(12).with_brs(true).with_esi(true).into(),
        error.into(),
        xl().into(),
    ];
    let messages = (0..).zip(frames).map(|(n, frame)| {
        let mut msg = can(n * 1000 + 7, frame);
        if n % 2 == 1 {
            msg = msg.with_direction(Direction::Tx).with_channel("can1");
        }
        msg.into()
    });
    messages.collect()
}

#[test]
fn pcapng_keeps_everything() {
    let mut all = every_can_frame();
    let lin = lin_messages().into_iter().map(|mut msg| {
        msg.channel = Some("lin0".into());
        if msg.frame.id().is_some_and(|id| id.as_raw() == 0x11) {
            // Other errors than those have only one kind there.
            if let LinEvent::Error(e) = &msg.frame {
                if e.kind() != LinErrorKind::Checksum {
                    msg.frame = LinError::new(LinErrorKind::Framing)
                        .with_data(e.data())
                        .into();
                    msg.frame = match msg.frame {
                        LinEvent::Error(e) => e.with_id(lin_id(0x11)).into(),
                        other => other,
                    };
                }
            }
        }
        if msg.frame == LinError::new(LinErrorKind::Sync).into() {
            msg.frame = LinError::new(LinErrorKind::Framing).into();
        }
        Entry::from(msg)
    });
    all.extend(lin);
    let (bytes, held) = write(Format::PcapNg, WriteOptions::new(), &all);
    assert_eq!(held, all);
    assert_eq!(entries(Format::PcapNg, &bytes), (all.clone(), 0));
    // The start of the file says what it is, whatever its name does.
    assert_eq!(entries(Format::Pcap, &bytes).0, all);

    // The iterator passes over LIN messages, but counts them.
    let mut log = LogReader::new(Format::PcapNg, Cursor::new(bytes)).unwrap();
    assert_eq!(log.by_ref().map(Result::unwrap).count(), 9);
    assert_eq!(log.other_objects(), 9);
}

#[test]
fn pcap_holds_one_kind_of_bus() {
    let all = every_can_frame();
    let mut mixed = all.clone();
    mixed.insert(3, lin_messages().remove(0).into());
    let (bytes, held) = write(Format::Pcap, WriteOptions::new(), &mixed);
    assert_eq!(held, all);
    let (got, damaged) = entries(Format::Pcap, &bytes);
    assert_eq!((frames(&got), damaged), (frames(&all), 0));
    assert_eq!(got[1].timestamp(), all[1].timestamp());

    let lin: Vec<Entry> = lin_messages().into_iter().map(Entry::from).collect();
    let (bytes, held) = write(Format::Pcap, WriteOptions::new(), &lin);
    assert_eq!(held.len(), 9);
    assert!(
        matches!(&entries(Format::Pcap, &bytes).0[0], Entry::Lin(msg)
        if msg.frame == lin_messages()[0].frame)
    );
}

/// A packet of a pcap file with times in microseconds.
fn packet(big: bool, data: &[u8]) -> Vec<u8> {
    let number = |n: u32| {
        if big {
            n.to_be_bytes()
        } else {
            n.to_le_bytes()
        }
    };
    let len = u32::try_from(data.len()).unwrap();
    let mut bytes: Vec<u8> = [1_700_000_000, 5, len, len]
        .into_iter()
        .flat_map(number)
        .collect();
    bytes.extend(data);
    bytes
}

fn pcap(big: bool, link: u32, packets: &[&[u8]]) -> Vec<u8> {
    let mut bytes: Vec<u8> = [0xA1B2_C3D4, 0x0002_0004, 0, 0, 65535, link]
        .into_iter()
        .flat_map(|n: u32| {
            if big {
                n.to_be_bytes()
            } else {
                n.to_le_bytes()
            }
        })
        .collect();
    for data in packets {
        bytes.extend(packet(big, data));
    }
    bytes
}

#[test]
fn captures_of_linux() {
    let id = id::extended(0x18EF_C034).unwrap();
    let expected = [
        DataFrame::new(id, &[1, 2]).unwrap().into(),
        // Older versions of Linux don't mark CAN FD, but always give all of the structure.
        FdFrame::new(id, &[1, 2]).unwrap().with_brs(true).into(),
    ];
    let mut classic = vec![0x98, 0xEF, 0xC0, 0x34, 2, 0, 0, 0, 1, 2];
    classic.resize(16, 0);
    let mut fd = classic.clone();
    fd[5] = 1;
    fd.resize(72, 0);
    for big in [false, true] {
        let bytes = pcap(big, 227, &[&classic, &fd]);
        let (got, damaged) = entries(Format::Pcap, &bytes);
        assert_eq!((frames(&got), damaged), (expected.to_vec(), 0));
        assert_eq!(got[0].timestamp().as_nanos(), 1_700_000_000_000_005_000);

        // `tcpdump -i any` adds a header, and leaves numbers as the computer has them.
        let cook = |frame: &[u8], protocol: u8| {
            let mut frame = frame.to_vec();
            if !big {
                frame[..4].reverse();
            }
            let mut old = vec![0, 4, 1, 24, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, protocol];
            old.extend(&frame);
            let mut new = vec![0, protocol, 0, 0, 0, 0, 0, 3, 1, 24, 4, 0];
            new.extend([0; 8]);
            new.extend(&frame);
            (old, new)
        };
        let ((old, new), (old_fd, new_fd)) = (cook(&classic, 0x0C), cook(&fd, 0x0D));
        let ip = [0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 8, 0, 0x45, 0];
        for (link, packets) in [
            (113, [&old[..], &old_fd, &ip]),
            (276, [&new[..], &new_fd, &[0; 30]]),
        ] {
            let mut log =
                LogReader::new(Format::Pcap, Cursor::new(pcap(big, link, &packets))).unwrap();
            let messages: Vec<Message> = log.by_ref().map(Result::unwrap).collect();
            let got: Vec<Frame> = messages.iter().map(|m| m.frame.clone()).collect();
            assert_eq!(got, expected, "{link}, {big}");
            assert_eq!(messages[0].direction, Direction::Tx);
            assert_eq!((log.other_objects(), log.skipped_lines()), (1, 0));
        }
    }
}

#[test]
fn pcapng_of_other_programs() {
    // Big-endian, with a resolution of 2^-10 s, an offset, a block that nobody knows, and an
    // older kind of packet.
    let block = |kind: u32, body: &[u8]| {
        let size = u32::try_from(body.len() + 12).unwrap().to_be_bytes();
        [&kind.to_be_bytes()[..], &size, body, &size].concat()
    };
    let mut file = block(
        0x0A0D_0D0A,
        &[
            0x1A, 0x2B, 0x3C, 0x4D, 0, 1, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        ],
    );
    let mut interface = vec![0, 227, 0, 0, 0, 0, 0, 0];
    interface.extend([0, 2, 0, 5, b'v', b'c', b'a', b'n', b'7', 0, 0, 0]);
    interface.extend([0, 9, 0, 1, 0x8A, 0, 0, 0]);
    interface.extend([0, 14, 0, 8, 0, 0, 0, 0, 0, 0, 0, 100, 0, 0, 0, 0]);
    file.extend(block(1, &interface));
    file.extend(block(0x0BAD, &[1, 2, 3, 4]));
    let frame = [0, 0, 1, 0x23, 1, 0, 0, 0, 0xAA, 0, 0, 0];
    let sizes = [0, 0, 0, 9, 0, 0, 0, 9];
    let ticks = [0, 0, 0, 0, 0, 0, 6, 0];
    file.extend(block(6, &[&[0; 4][..], &ticks, &sizes, &frame].concat()));
    file.extend(block(2, &[&[0; 4][..], &ticks, &sizes, &frame].concat()));
    file.extend(block(3, &[&sizes[..4], &frame].concat()));
    // A second section starts over with interfaces, so this one is unknown.
    let second = file[..28].to_vec();
    file.extend(second);
    file.extend(block(6, &[&[0; 4][..], &ticks, &sizes, &frame].concat()));

    let mut log = LogReader::new(Format::PcapNg, Cursor::new(file)).unwrap();
    let messages: Vec<Message> = log.by_ref().map(Result::unwrap).collect();
    assert_eq!(log.skipped_lines(), 1);
    let expected: Frame = DataFrame::new(id::standard(0x123).unwrap(), &[0xAA])
        .unwrap()
        .into();
    assert_eq!(messages.len(), 3);
    for msg in &messages {
        assert_eq!(msg.frame, expected);
        assert_eq!(msg.channel, Some(Channel::Name("vcan7".into())));
    }
    assert_eq!(messages[0].timestamp.as_nanos(), 101_500_000_000);
    assert_eq!(messages[1].timestamp.as_nanos(), 101_500_000_000);
}

#[test]
fn captures_that_are_damaged() {
    let all = every_can_frame();
    for format in [Format::Pcap, Format::PcapNg] {
        let (bytes, _) = write(format, WriteOptions::new(), &all);
        // Whatever is complete can be read.
        for end in (if format == Format::Pcap { 24 } else { 28 })..bytes.len() {
            let (got, damaged) = entries(format, &bytes[..end]);
            assert!(got.len() < all.len() && damaged <= 1, "{end}");
            assert_eq!(frames(&got), frames(&all)[..got.len()]);
        }
        let error = LogReader::new(format, Cursor::new(b"nonsense".to_vec())).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::InvalidInput);
    }
}

#[test]
fn can_xl_in_other_formats() {
    let entry: Entry = Message::new(Frame::from(xl()), time(0))
        .with_channel(1)
        .with_direction(Direction::Tx)
        .into();
    let trc = WriteOptions::new().trc_version(TrcVersion::V3_0);
    for (format, options) in [(Format::Blf, WriteOptions::new()), (Format::Trc, trc)] {
        let (bytes, held) = write(format, options, std::slice::from_ref(&entry));
        assert_eq!(held.len(), 1, "{format:?}");
        assert_eq!(entries(format, &bytes), (vec![entry.clone()], 0));
    }
    let left_out = write(Format::Trc, WriteOptions::new(), &[entry]).1;
    assert!(left_out.is_empty(), "2.1 has no CAN XL");
}

#[test]
fn lin_in_other_formats() {
    let all: Vec<Entry> = lin_messages().into_iter().map(Entry::from).collect();
    for format in [
        Format::Asc,
        Format::Blf,
        #[cfg(feature = "mf4")]
        Format::Mf4,
    ] {
        // Together with a CAN message.
        let msg = numbered(9_000_000, 1).with_channel(0);
        let mut wanted = all.clone();
        wanted.push(msg.into());
        let (bytes, held) = write(format, WriteOptions::new(), &wanted);
        if format == Format::Blf {
            // It has a code there.
            let error = LinError::new(LinErrorKind::Other(Some(0))).with_id(lin_id(0x11));
            wanted[5] = LinMessage::new(error.into(), wanted[5].timestamp())
                .with_channel(0)
                .into();
        } else {
            assert_eq!(held.len(), if format == Format::Asc { 10 } else { 9 });
            wanted = held;
        }
        let (got, skipped) = entries(format, &bytes);
        assert_eq!((got, skipped), (wanted, 0), "{format:?}");
    }
    for format in [Format::Candump, Format::Csv, Format::Trc] {
        assert!(write(format, WriteOptions::new(), &all).1.is_empty());
    }
}

#[test]
fn lin_lines_of_canalyzer() {
    // In the style of those that `vector_asc` is tested with.
    let text = "\
date Sat Sep 30 15:06:13.191 2017
base hex  timestamps absolute
   0.073973 Li 2d              Tx       8 00 f0 f0 ff ff ff ff ff                              checksum = 70   header time =  40, full time = 130  SOF = 0.067195  BR = 19230  break = 937125 114062   EOH = 0.069266   EOB =  0.069789 0.070312 0.070835 0.071358 0.071881 0.072404 0.072927 0.073450  sim = 1    EOF = 0.073973  RBR = 19231  HBR = 19230.769231  HSO = 26000     RSO = 26000     CSM = enhanced
   0.080000 L2 10              Rx       2 01 02     checksum = fc   header time =  40, full time = 130, start of frame = 0.070000, sync break = 937 us (18.0 bits), sync delimiter = 114 us (2.2 bits)
   0.424674 Li 33           TransmErr    header time =  40, full time = 166  SOF = 0.416054  BR = 19230  break = 937187 113250   EOH = 0.418122
   0.462829 Li 33 CSErr Tx    8 05 00 00 00 00 ff ff ff  checksum = 86   header time =  40, full time = 130
   0.554673 Li 33           8 RcvError: timeout while waiting for checksum field  StateReason = 0c  ShortError = 0  DlcTimeout = 0  HasDatabytes = 1 05 00  SOF = 0.546052  BR = 19230
   0.777200 Li SleepModeEvent 0 entering sleep mode due to sleep mode frame
   0.800000 Li SleepModeEvent 0 starting up in wake mode
   2.022336 L2              SyncError  208   0   0   0  SOF = 2.021077  BR = 19230
   2.318672 Li WakeupFrame     Tx         00  SOF = 2.317671  BR = 19230  LengthCode = 0
   2.400000 Li Statistic: something else
   2.450000 L2 Spike  Rx        56 microseconds  SOF = 5.990902  BR = 9615
   2.500000 Li MotorState Rx 1 01 checksum = 00
";
    let (got, skipped) = entries(Format::Asc, text.as_bytes());
    // The name of a frame is not its identifier.
    assert_eq!(skipped, 1);
    let events: Vec<(LinEvent, Option<Channel>)> = got
        .iter()
        .map(|entry| match entry {
            Entry::Lin(msg) => (msg.frame, msg.channel.clone()),
            other => panic!("{other:?}"),
        })
        .collect();
    let error = |kind| LinError::new(kind).with_id(lin_id(0x33));
    let first = LinFrame::new(lin_id(0x2D), &[0, 0xF0, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    let first = first.unwrap();
    assert_eq!(first.checksum(), 0x70);
    // Without its name, the checksum tells which one it is.
    let second = LinFrame::new(lin_id(0x10), &[1, 2]).unwrap();
    let second = second.with_checksum(Checksum::Classic);
    let data = [5, 0, 0, 0, 0, 0xFF, 0xFF, 0xFF];
    let (one, two) = (Some(Channel::Index(0)), Some(Channel::Index(1)));
    assert_eq!(
        events,
        [
            (first.into(), one.clone()),
            (second.into(), two.clone()),
            (LinEvent::NoResponse(lin_id(0x33)), one.clone()),
            (
                error(LinErrorKind::Checksum).with_data(&data).into(),
                one.clone()
            ),
            (
                error(LinErrorKind::Other(None)).with_data(&[5, 0]).into(),
                one.clone()
            ),
            (LinEvent::Sleep, one.clone()),
            (LinError::new(LinErrorKind::Sync).into(), two),
            (LinEvent::WakeUp, one),
        ]
    );
}

#[test]
fn trc_as_in_the_document_of_peak() {
    let v1_2 = "\
;$FILEVERSION=1.2
;$STARTTIME=39878.6772258947
;
;---+--   ----+------ + --+-- ----+--- + -+ -- -- -- -- -- -- --
     1)     1059.900 1 Rx         0300 7 00 00 00 00 04 00 00
     2)     1298.945 2 Tx         0400 2 00 00
     3)     1346.834 1 Warng FFFFFFFF 4 00 00 00 04 BUSLIGHT
     4)     1349.222 1 Error      0008 4 00 19 08 08
     5)     1352.743 1 Rx         0100 3 RTR
";
    let (got, skipped) = entries(Format::Trc, v1_2.as_bytes());
    assert_eq!((got.len(), skipped), (3, 0));
    let Entry::Can(second) = &got[1] else {
        panic!("{got:?}");
    };
    assert_eq!(second.channel, Some(Channel::Index(1)));
    assert_eq!(second.direction, Direction::Tx);
    assert_eq!(second.frame.data(), [0, 0]);

    let v3_0 = "\
;$FILEVERSION=3.0
;$STARTTIME=45400.635924928486
;$COLUMNS=N,O,T,B,I,d,R,V,S,A,r,s,L,D
       5      1334.416 FD 1      500 Tx - -  -  -        - - 9    01 02 03 04 05 06 07 08 09 0A 0B 0C
       6      1334.222 ER 1        - Rx - -  -  -        - - 5    04 00 02 00 00
       7      1334.224 EV 1 User-defined event for bus 1
      12      1335.156 DT 1 18EFC034 Tx - -  -  -        - - 8    01 02 03 04 05 06 07 08
      13      1336.543 RR 1      100 Rx - -  -  -        - - 3
      14      2131.122 XL 1      100 Tx - 00 03 00000456 0 0 3    03 11 22 33
      16      2277.024 XL 1      006 Tx - 01 07 00000333 1 0 11   00 01 02 03 04 05 06 07 08 09 0A 0B
";
    let (got, skipped) = entries(Format::Trc, v3_0.as_bytes());
    assert_eq!(skipped, 0);
    let frames = frames(&got);
    assert_eq!(frames.len(), 5);
    assert_eq!(frames[0].data().len(), 12);
    let first = XlFrame::new(0x100, &[3, 0x11, 0x22, 0x33]).unwrap();
    assert_eq!(frames[3], first.with_sdt(3).with_af(0x456).into());
    let second: Vec<u8> = (0..12).collect();
    let second = XlFrame::new(6, &second).unwrap().with_vcid(1).with_sdt(7);
    assert_eq!(frames[4], second.with_af(0x333).with_rrs(true).into());
}

#[test]
fn every_version_of_trc_that_is_written() {
    let all = every_can_frame();
    for (version, classic_only, kept) in [
        ("1.0", true, 1_000_000),
        ("1.1", true, 100_000),
        ("1.2", true, 1000),
        ("1.3", true, 1000),
        ("2.0", false, 1000),
        ("2.1", false, 1000),
        ("3.0", false, 1000),
    ] {
        let version: TrcVersion = version.parse().unwrap();
        let options = WriteOptions::new().trc_version(version);
        let (bytes, held) = write(Format::Trc, options, &all);
        let wanted = match (classic_only, version) {
            (true, _) => 3,
            (_, TrcVersion::V3_0) => 8,
            _ => 7,
        };
        assert_eq!(held.len(), wanted, "{version}");
        let (got, skipped) = entries(Format::Trc, &bytes);
        assert_eq!((frames(&got), skipped), (frames(&held), 0), "{version}");
        let since = |e: &[Entry]| e[2].timestamp().as_nanos() - e[0].timestamp().as_nanos();
        assert!(since(&held).abs_diff(since(&got)) <= kept);
        if let Entry::Can(msg) = &got[1] {
            let sent = version > TrcVersion::V1_0;
            assert_eq!(msg.direction == Direction::Tx, sent, "{version}");
            let has_channel = !matches!(
                version,
                TrcVersion::V1_0 | TrcVersion::V1_1 | TrcVersion::V2_0
            );
            assert_eq!(msg.channel, Some(Channel::Index(has_channel.into())));
        }
    }
    let error = "2.2".parse::<TrcVersion>().unwrap_err();
    assert_eq!(error.kind(), ErrorKind::InvalidInput);
}

#[test]
fn converting_counts_what_is_left_out() {
    let dir = Dir::new("left-out");
    let (from, to) = (dir.0.join("a.pcapng"), dir.0.join("b.log"));
    let mut all = every_can_frame();
    all.extend(lin_messages().into_iter().map(Entry::from));
    fs::write(&from, write(Format::PcapNg, WriteOptions::new(), &all).0).unwrap();
    let done = convert(&from, &to).unwrap();
    assert_eq!((done.messages, done.left_out), (9, 9));
    let done = convert(&from, dir.0.join("c.asc")).unwrap();
    assert_eq!((done.messages, done.left_out), (17, 1));
}

const SEEKABLE: &[&str] = &[
    "asc",
    "blf",
    "log",
    "trc",
    "csv",
    "pcap",
    "pcapng",
    #[cfg(feature = "gz")]
    "log.gz",
    #[cfg(feature = "mf4")]
    "mf4",
    #[cfg(feature = "sqlite")]
    "db",
];

#[test]
fn going_to_a_time() {
    const COUNT: u32 = 30_000;
    let dir = Dir::new("seek");
    // A message each millisecond, where neighbours have changed places. The first one has to
    // come first, as it says when the file starts.
    let swapped = |n: u32| if n < 2 { n } else { n ^ 1 };
    let number = |msg: &Message| u32::from_be_bytes(msg.frame.data().try_into().unwrap());
    for extension in SEEKABLE {
        let path = dir.0.join(format!("x.{extension}"));
        let mut log = canbus_io::create(&path).unwrap();
        for n in (0..COUNT).map(swapped) {
            log.write(&numbered(u64::from(n) * 1_000_000, n)).unwrap();
        }
        log.finish().unwrap();

        let mut log = read(&path).unwrap();
        for wanted in [29_998, 17_001, 20_000, 1, 0, 12_345] {
            log.seek(time(u64::from(wanted) * 1_000_000)).unwrap();
            let next: Vec<u32> = log.by_ref().take(3).map(|m| number(&m.unwrap())).collect();
            let expected: Vec<u32> = (0..COUNT)
                .map(swapped)
                .filter(|n| *n >= wanted)
                .take(3)
                .collect();
            if *extension == "mf4" {
                // Times never decrease there, so the later one of two decides.
                assert!(next[0].abs_diff(wanted) <= 1, "{extension}, {wanted}");
            } else {
                assert_eq!(next, expected, "{extension}, {wanted}");
            }
            assert_eq!(log.skipped_lines(), 0, "{extension}");
        }
        log.seek(time(0)).unwrap();
        assert_eq!(log.by_ref().count(), COUNT as usize, "{extension}");
        // After the end, and back again.
        log.seek(time(3_600_000_000_000)).unwrap();
        assert!(log.next().is_none(), "{extension}");
        log.seek(time(5_000_000_000)).unwrap();
        assert_eq!(log.by_ref().count(), COUNT as usize - 5000, "{extension}");
    }
}

#[test]
fn a_stream_only_goes_forwards() {
    let all: Vec<Entry> = (0..10).map(|n| numbered(n, 0).into()).collect();
    let (bytes, _) = write(Format::Csv, WriteOptions::new(), &all);
    let mut log = LogReader::new(Format::Csv, Cursor::new(bytes)).unwrap();
    log.seek(time(5)).unwrap();
    assert_eq!(log.next().unwrap().unwrap().timestamp, time(5));
    log.seek(time(0)).unwrap();
    assert_eq!(log.next().unwrap().unwrap().timestamp, time(6));
}

const SECOND: u64 = 1_000_000_000;

fn is_fault(msg: &Message) -> bool {
    msg.frame.data().first() == Some(&0xFF)
}

/// A message each second, some of which are faults.
fn drive(count: u64, faults: &[u64]) -> Vec<Message> {
    let id = id::standard(0x100).unwrap();
    let messages = (0..count).map(|n| {
        let first = if faults.contains(&n) { 0xFF } else { 0 };
        let last = u8::try_from(n).unwrap();
        can(n * SECOND, DataFrame::new(id, &[first, last]).unwrap())
    });
    messages.collect()
}

/// The second byte of each message, for each file.
fn recorded(dir: &Dir) -> Vec<Vec<u8>> {
    let files = dir.files().into_iter().map(|path| {
        let messages = read(path).unwrap();
        messages.map(|m| m.unwrap().frame.data()[1]).collect()
    });
    files.collect()
}

#[test]
fn triggers_record_what_surrounds_them() {
    let dir = Dir::new("trigger");
    let mut log = TriggeredWriter::create(dir.0.join("x.log"), WriteOptions::new())
        .unwrap()
        .before(Duration::from_secs(3))
        .after(Duration::from_secs(2))
        .when(is_fault);
    // The second is within the first one's time, and the fourth soon after the third's.
    for msg in drive(40, &[10, 11, 20, 23]) {
        log.write(&msg).unwrap();
    }
    assert_eq!(log.triggers(), 4);
    assert!(!log.is_recording());
    assert_eq!(log.last_file(), dir.files().last().map(PathBuf::as_path));
    log.finish().unwrap();
    let expected: Vec<Vec<u8>> = vec![
        (7..=13).collect(),
        (17..=22).collect(),
        // What came before is in the other file already.
        (23..=25).collect(),
    ];
    assert_eq!(recorded(&dir), expected);
}

#[test]
fn triggers_by_hand() {
    let dir = Dir::new("trigger-hand");
    let new = |name: &str| TriggeredWriter::create(dir.0.join(name), WriteOptions::new());
    let mut log = new("x.log")
        .unwrap()
        .before(Duration::from_secs(100))
        .max_messages(2);
    let messages = drive(10, &[]);
    for msg in &messages[..5] {
        log.on_message(msg);
    }
    assert!(dir.files().is_empty());
    log.trigger().unwrap();
    for msg in &messages[5..] {
        log.on_message(msg);
    }
    log.stop().unwrap();
    // Without a limit, it goes on to the end.
    assert_eq!(recorded(&dir), [(3..10).collect::<Vec<u8>>()]);
    assert_eq!(new("x.foo").unwrap_err().kind(), ErrorKind::InvalidInput);
}

fn any_entry() -> impl Strategy<Value = Entry> {
    let lin = (
        0u8..64,
        prop::collection::vec(any::<u8>(), 1..=8),
        any::<bool>(),
    );
    let lin = lin.prop_map(|(id, data, classic)| {
        let checksum = if classic {
            Checksum::Classic
        } else {
            Checksum::Enhanced
        };
        let frame = LinFrame::new(lin_id(id), &data).unwrap();
        Entry::from(LinMessage::new(frame.with_checksum(checksum).into(), time(0)).with_channel(0))
    });
    let xl = (0u16..0x800, any::<(u8, u8, u32, bool, bool)>());
    let xl = (xl, prop::collection::vec(any::<u8>(), 1..=2048));
    let xl = xl.prop_map(|((priority, (vcid, sdt, af, sec, rrs)), data)| {
        let frame = XlFrame::new(priority, &data).unwrap();
        let frame = frame.with_vcid(vcid).with_sdt(sdt).with_af(af);
        let frame = frame.with_sec(sec).with_rrs(rrs);
        Entry::from(Message::new(Frame::from(frame), time(0)).with_channel(0))
    });
    prop_oneof![lin, xl]
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn whatever_is_held_comes_back(all in prop::collection::vec(any_entry(), 0..20)) {
        for format in [
            Format::Asc,
            Format::Blf,
            Format::Trc,
            #[cfg(feature = "mf4")]
            Format::Mf4,
        ] {
            let options = WriteOptions::new().trc_version(TrcVersion::V3_0);
            let (bytes, held) = write(format, options, &all);
            prop_assert_eq!(entries(format, &bytes), (held, 0));
        }
    }

    #[test]
    fn damaged_captures_do_no_harm(
        new in any::<bool>(),
        changes in prop::collection::vec((any::<prop::sample::Index>(), any::<u8>()), 1..10),
    ) {
        let format = if new { Format::PcapNg } else { Format::Pcap };
        let (mut bytes, _) = write(format, WriteOptions::new(), &every_can_frame());
        for (at, byte) in changes {
            let at = at.index(bytes.len());
            bytes[at] = byte;
        }
        if let Ok(mut log) = LogReader::new(format, Cursor::new(bytes)) {
            while let Some(entry) = log.next_entry() {
                entry.unwrap();
            }
        }
    }
}
