//! Log files: those that python-can wrote (`tools/check_logs.py`), samples in the style of
//! other programs, round trips, and input that is damaged.

use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use canbus::{Bus, BusConfig, Notifier};
use canbus_core::{
    Channel, ControllerState, DataFrame, Direction, ErrorClass, ErrorFrame, ErrorKind, FdFrame,
    Frame, FrameBatch, Id, Listener, Message, RemoteFrame, Timestamp, TimestampSource, XlFrame, id,
};
use canbus_io::{
    Format, LogReader, LogWriter, Printer, RotatingWriter, WriteOptions, convert, create, read,
};
use proptest::prelude::*;

const FORMATS: &[Format] = &[
    Format::Asc,
    Format::Blf,
    Format::Candump,
    Format::Trc,
    Format::Csv,
    #[cfg(feature = "mf4")]
    Format::Mf4,
];
/// When the messages of python-can's files start, in microseconds.
const START: u64 = 1_700_000_000_125_000;

fn std(raw: u16) -> Id {
    id::standard(raw).unwrap()
}

fn ext(raw: u32) -> Id {
    id::extended(raw).unwrap()
}

fn data(id: Id, data: &[u8]) -> Frame {
    DataFrame::new(id, data).unwrap().into()
}

fn fd(id: Id, data: &[u8], brs: bool, esi: bool) -> Frame {
    let frame = FdFrame::new(id, data).unwrap();
    frame.with_brs(brs).with_esi(esi).into()
}

fn remote(id: Id, dlc: u8) -> Frame {
    RemoteFrame::new(id, dlc).unwrap().into()
}

fn at(micros: u64, frame: Frame) -> Message {
    let time = Timestamp::from_nanos(micros * 1000, TimestampSource::Unknown);
    Message::new(frame, time).with_channel(0)
}

fn bus_error() -> Frame {
    ErrorFrame::new(ErrorClass::BUS_ERROR).into()
}

/// A directory that is deleted at the end.
struct Dir(PathBuf);

impl Dir {
    fn new(name: &str) -> Self {
        let path = std::env::temp_dir().join(format!("canbus-io-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&path).unwrap();
        Self(path)
    }

    fn path(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// The messages in a file, and how many lines were skipped.
fn parse(format: Format, file: impl Into<Vec<u8>>) -> (Vec<Message>, u64) {
    let mut reader = LogReader::new(format, io::Cursor::new(file.into())).unwrap();
    let messages = reader.by_ref().map(Result::unwrap).collect();
    (messages, reader.skipped_lines())
}

fn frames(format: Format, text: &str) -> Vec<Frame> {
    let (messages, skipped) = parse(format, text);
    assert_eq!(skipped, 0, "{text}");
    messages.into_iter().map(|m| m.frame).collect()
}

/// A place to write to that can be looked at.
#[derive(Clone, Default)]
struct Buffer(Arc<Mutex<Vec<u8>>>);

impl Write for Buffer {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.lock().unwrap().extend(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Buffer {
    fn text(&self) -> String {
        String::from_utf8(self.0.lock().unwrap().clone()).unwrap()
    }
}

/// Writes what the format can hold.
fn write(format: Format, messages: &[Message]) -> Vec<u8> {
    write_with(format, WriteOptions::new(), messages)
}

fn write_with(format: Format, options: WriteOptions, messages: &[Message]) -> Vec<u8> {
    let buffer = Buffer::default();
    let mut writer = LogWriter::new(format, buffer.clone(), options).unwrap();
    for msg in messages {
        match writer.write(msg) {
            Err(e) if e.kind() == ErrorKind::Unsupported => {}
            result => result.unwrap(),
        }
    }
    writer.finish().unwrap();
    buffer.0.lock().unwrap().clone()
}

/// What `tools/check_logs.py` lets python-can write.
fn python_can_messages() -> Vec<Message> {
    let counting: Vec<u8> = (0..12).collect();
    let mut messages: Vec<Message> = [
        data(std(0x123), &[0xDE, 0xAD, 0xBE, 0xEF]),
        data(std(0x7FF), &counting[..8]),
        data(std(0x5), &[]),
        data(ext(0x5), &[1]),
        data(ext(0x1FFF_FFFF), b"Abc123"),
        remote(std(0x321), 0),
        fd(std(0x111), &[0; 64], true, false),
        fd(ext(0x1234_5678), &counting, true, true),
        fd(std(0x222), &[1, 2, 3], false, false),
        bus_error(),
        data(std(0x124), &[0x0A]),
    ]
    .into_iter()
    .zip(0..)
    .map(|(frame, i)| at(START + i * 250, frame))
    .collect();
    messages[1].direction = Direction::Tx;
    messages[1].channel = Some(Channel::Index(1));
    messages
}

#[test]
fn files_of_python_can() {
    let file = |extension: &str| -> Vec<Message> {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data");
        let mut reader = read(dir.join(format!("python-can.{extension}"))).unwrap();
        let messages = reader.by_ref().map(Result::unwrap).collect();
        assert_eq!(reader.skipped_lines(), 0);
        messages
    };
    let all = python_can_messages();

    // The dates in it are in the local time of the computer that wrote it.
    let mut asc = file("asc");
    let offset = asc[0].timestamp.as_nanos();
    for msg in &mut asc {
        let nanos = msg.timestamp.as_nanos() - offset + START * 1000;
        msg.timestamp = Timestamp::from_nanos(nanos, TimestampSource::Unknown);
    }
    assert_eq!(asc, all);

    // Its writer calculates with floating-point numbers.
    let mut blf = file("blf");
    for msg in &mut blf {
        let nanos = (msg.timestamp.as_nanos() + 500) / 1000 * 1000;
        msg.timestamp = Timestamp::from_nanos(nanos, TimestampSource::Unknown);
    }
    assert_eq!(blf, all);

    let mut named = all.clone();
    for msg in &mut named {
        msg.channel = msg.channel.take().map(|c| format!("can{c}").into());
    }
    // It doesn't tell the channel of errors apart.
    assert_eq!(file("log"), named);

    let classic = |m: &&Message| matches!(m.frame, Frame::Data(_));
    let trc: Vec<Message> = all.iter().filter(classic).cloned().collect();
    assert_eq!(file("trc"), trc);

    let mut plain = all;
    for msg in &mut plain {
        msg.channel = None;
        msg.direction = Direction::Rx;
        if let Frame::Fd(f) = &msg.frame {
            msg.frame = match f.len() {
                3 => data(std(0x222), f.data()),
                _ => fd(f.id(), f.data(), false, false),
            };
        }
    }
    assert_eq!(file("csv"), plain);
    #[cfg(feature = "sqlite")]
    assert_eq!(file("db"), plain);

    #[cfg(feature = "mf4")]
    {
        let mut mf4 = file("mf4");
        // It starts in local time too. The clocks differ by quarters of an hour.
        let quarter = 15 * 60 * 1_000_000_000;
        let start = (mf4[0].timestamp.as_nanos() + 500) / 1000 * 1000;
        assert_eq!(start % quarter, START * 1000 % quarter);
        for msg in &mut mf4 {
            // Calculated with floating-point numbers too.
            let nanos = (msg.timestamp.as_nanos() + 500) / 1000 * 1000;
            let nanos = nanos - start + START * 1000;
            msg.timestamp = Timestamp::from_nanos(nanos, TimestampSource::Unknown);
        }
        assert_eq!(mf4, python_can_messages());
    }
}

#[test]
fn asc_of_other_programs() {
    let text = "\
date Fre Sep 30 10:06:13.191 PM 2017
base hex  timestamps absolute
internal events logged
// version 9.0.0
Begin TriggerBlock Fre Sep 30 10:06:13.191 PM 2017
   0.000000 Start of measurement
   0.015991 CAN 1 Status:chip status error active
   0.015991 1  Statistic: D 0 R 0 XD 0 XR 0 E 0 O 0 B 0.00%
   1.015991 2  6F9             Rx   d 8 05 0C 00 00 00 00 00 00  Length = 240015 BitCount = 124 ID = 1785
   2.0      1  54C5638x        TxRq d 1 01
   2.000100 1  54C5638x        Tx   d 1 01  Length = 0 BitCount = 0 ID = 88888888x
   2.500000 1  100             Rx   r 5
   2.500000 1  101             Rx   r
   3.000000 1  102             Rx   d f 1 2 3 4 5 6 7 8
   3.100000 1  ErrorFrame     Flags = 0xe CodeExt = 0x20a2 Code = 0xa2 ID = 0 DLC = 0 Position = 5 Length = 11300
   4.000000 CANFD   1 Rx        300  Engine_Data                      1 0 8  8 01 02 03 04 05 06 07 08   102203  133   303000 e0006659 46500250 4b140250 20011736 2001040d
   4.100000 CANFD   3 Tx       50005x                                 0 0 0  0   0 0 1000 0 0 0 0 0
   4.200000 CANFD   3 Tx        1C4                                   0 0 5  0   0 0   10 0 0 0 0 0
   4.300000 CANFD   3 Rx        1C5  Name                             0 0 2  2 AA BB  0 0   40 0 0 0 0 0
   4.400000 CANFD   2 Rx ErrorFrame  Not Acknowledge error, dominant error flag  fffe c7 31ca Arb. 556 44 0
   5.000000 J1939TP FEE3p 6 0 0 - Rx d 23 A0 0F A6 60 3B D1 40 1F DE 80 25 DF C0 2B E1 00 4B FF FF 3C 0F 00 00 FF FF FF FF FF FF FF FF FF FF FF FF
End TriggerBlock
";
    let (messages, skipped) = parse(Format::Asc, text);
    assert_eq!(skipped, 0);
    let got: Vec<Frame> = messages.iter().map(|m| m.frame.clone()).collect();
    let counting: Vec<u8> = (1..=8).collect();
    assert_eq!(
        got,
        [
            data(std(0x6F9), &[5, 0x0C, 0, 0, 0, 0, 0, 0]),
            data(ext(0x54C_5638), &[1]),
            remote(std(0x100), 5),
            remote(std(0x101), 0),
            data(std(0x102), &counting),
            bus_error(),
            fd(std(0x300), &counting, true, false),
            fd(ext(0x5_0005), &[], false, false),
            remote(std(0x1C4), 5),
            // A classic frame on a CAN FD channel.
            data(std(0x1C5), &[0xAA, 0xBB]),
            bus_error(),
        ]
    );
    assert_eq!(messages[0].channel, Some(Channel::Index(1)));
    assert_eq!(messages[1].direction, Direction::Tx);
    let since = messages[1].timestamp.duration_since(messages[0].timestamp);
    assert_eq!(since, Some(Duration::from_micros(984_109)));
}

#[test]
fn asc_with_relative_times_in_decimal() {
    let text = "\
base dec  timestamps relative
no internal events logged
0.5 1  291  Rx d 2 222 173
0.25 1  Statistic: D 0
0.25 1  4660x  Rx d 1 7
";
    let (messages, _) = parse(Format::Asc, text);
    let mut second = at(1_000_000, data(ext(4660), &[7]));
    second.timestamp = Timestamp::from_nanos(1_000_000_000, TimestampSource::Unknown);
    assert_eq!(messages, [at(500_000, data(std(291), &[222, 173])), second]);
}

#[test]
fn candump_logs_of_other_programs() {
    let text = "\
(1436509052.249713) vcan0 044#2A366C2BBA
(1436509052.249713123) 0 1FFFFFFF#R8 T

(0000000001.5) can0 123##5AABB
(0000000001.5) can0 123#1122334455667788_E
(0000000001.5) can0 20000004#0010000000000000
";
    let (messages, skipped) = parse(Format::Candump, text);
    assert_eq!(skipped, 0);
    assert_eq!(messages[0].channel, Some("vcan0".into()));
    assert_eq!(messages[1].channel, Some(Channel::Index(0)));
    assert_eq!(messages[1].timestamp.as_nanos(), 1_436_509_052_249_713_123);
    assert_eq!(messages[1].direction, Direction::Tx);
    let error = ErrorFrame::new(ErrorClass::CONTROLLER);
    let got: Vec<Frame> = messages.into_iter().map(|m| m.frame).collect();
    assert_eq!(
        got,
        [
            data(std(0x44), &[0x2A, 0x36, 0x6C, 0x2B, 0xBA]),
            remote(ext(0x1FFF_FFFF), 8),
            // The 4 only says that it is CAN FD.
            fd(std(0x123), &[0xAA, 0xBB], true, false),
            data(
                std(0x123),
                &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]
            ),
            error.with_controller_state(ControllerState::Passive).into(),
        ]
    );
}

#[test]
fn every_version_of_trc() {
    let expected = [
        data(std(0x100), &[1, 2]),
        remote(ext(0x18EF_C034), 4),
        data(ext(0x1), &[]),
    ];
    let v1_0 = "\
;   A comment
     1)      1841     0100  2  01 02
     2)      1842 18EFC034  4  RTR
     3)      1843 FFFFFFFF  4  00 00 00 08 -- -- -- -- BUSHEAVY
     4)      1844 00000001  0
";
    let v1_1 = ";$FILEVERSION=1.1\r
;$STARTTIME=43474.2222\r
     1)      1841.1  Rx         0100  2  01 02 \r
     2)      1842.0  Tx     18EFC034  4  RTR \r
     3)      1843.0  Warng  FFFFFFFF  4  00 00 00 08  BUSHEAVY \r
     4)      1844.0  Rx     00000001  0  \r
";
    let v1_3 = "\
;$FILEVERSION=1.3
;$STARTTIME=43474.2222
     1)      1841.1 1  Rx         0100 -  2    01 02
     2)      1842.0 2  Tx     18EFC034 -  4    RTR
     3)      1843.0 1  Error  00000004 -  4    00 00 00 00
     4)      1844.0 1  Rx     00000001 -  0
";
    let v2_0 = "\
;$FILEVERSION=2.0
;$STARTTIME=43474.2222
;$COLUMNS=N,O,T,I,d,l,D
      1      1841.100 DT     0100 Rx 2  01 02
      2      1842.000 RR 18EFC034 Tx 4
      3      1843.000 ST          Rx    00 00 00 08
      4      1844.000 DT 00000001 Rx 0
";
    let v2_1 = "\
;$FILEVERSION=2.1
;$STARTTIME=43474.2222
;$COLUMNS=N,O,T,B,I,d,R,L,D
      1      1841.100 DT 1      0100 Rx -  2    01 02
      2      1842.000 RR 2  18EFC034 Tx -  4
      3      1843.000 ER 1         - Rx -  5    04 00 02 00 00
      4      1844.000 DT 1  00000001 Rx -  0
";
    for text in [v1_0, v1_1, v1_3, v2_0, v2_1] {
        let (messages, skipped) = parse(Format::Trc, text);
        assert_eq!(skipped, 0, "{text}");
        let got: Vec<Frame> = messages.iter().map(|m| m.frame.clone()).collect();
        assert_eq!(got, expected, "{text}");
        let first = messages[0].timestamp;
        let since = messages[2].timestamp.duration_since(first).unwrap();
        assert!(since >= Duration::from_micros(2900), "{since:?}");
        if text != v1_0 {
            assert_eq!(messages[1].direction, Direction::Tx);
            // 9 January 2019, 05:19:58.08.
            assert_eq!(first.as_nanos(), 1_547_011_199_921_100_000);
        }
    }

    let fd_text = "\
;$FILEVERSION=2.1
;$STARTTIME=43474.2222
;$COLUMNS=N,O,T,B,I,d,R,l,D
      1      1.000 FD 1      0100 Rx -  2    01 02
      2      2.000 FB 1      0100 Rx - 12    00 00 00 00 00 00 00 00 00 00 00 00
      3      3.000 FE 1      0100 Rx -  1    01
      4      4.000 BI 1      0100 Rx -  1    01
";
    let id = std(0x100);
    assert_eq!(
        frames(Format::Trc, fd_text),
        [
            fd(id, &[1, 2], false, false),
            fd(id, &[0; 12], true, false),
            fd(id, &[1], false, true),
            fd(id, &[1], true, true),
        ]
    );
}

#[test]
fn trc_that_can_not_be_read() {
    let error = |text: &str| {
        let mut reader = LogReader::new(Format::Trc, io::Cursor::new(text.to_owned())).unwrap();
        let error = reader.next().unwrap().unwrap_err();
        assert!(reader.next().is_none(), "an error ends reading");
        error.kind()
    };
    assert_eq!(error(";$FILEVERSION=9.0\n"), ErrorKind::Unsupported);
    let no_columns = ";$FILEVERSION=2.1\n 1 1.0 DT 1 0100 Rx - 0\n";
    assert_eq!(error(no_columns), ErrorKind::InvalidInput);
}

#[test]
fn malformed_lines_are_skipped() {
    for (format, before, bad) in [
        (Format::Candump, "", "(1.0) can0 123#1"),
        (Format::Candump, "", "(1.0) can0 123#112233445566778899"),
        (Format::Candump, "", "(1.0) can0 FFF#"),
        (Format::Candump, "", "(1.0) can0 123##"),
        (Format::Candump, "", "(x) can0 123#"),
        (Format::Candump, "", "nonsense"),
        (Format::Csv, "header\n", "1.0,0x1,0,0,0,1"),
        (Format::Csv, "header\n", "1.0,0x1,0,0,0,1,?"),
        (Format::Csv, "header\n", "1.0,0x800,0,0,0,0,"),
        (Format::Trc, "", "1) 1.0 0001 9 01"),
        (Format::Trc, "", "1) 1.0"),
        (Format::Asc, "", "1.0 1  123 Rx d 2 01"),
        (Format::Asc, "", "1.0 1  800 Rx d 0"),
        (Format::Asc, "", "1.0 1  123 Rx d g"),
        (Format::Asc, "", "1.0 CANFD 1 Rx 123 1 0 8 12 01"),
        (Format::Asc, "", "date Mon nonsense"),
    ] {
        let good = match format {
            Format::Candump => "(1.0) can0 001#",
            Format::Csv => "1.0,0x1,0,0,0,0,",
            Format::Trc => "1) 1000.0 0001 0",
            _ => "1.0 1  1 Rx d 0",
        };
        let (messages, skipped) = parse(format, format!("{before}{bad}\n{good}"));
        assert_eq!((messages.len(), skipped), (1, 1), "{bad}");
        assert_eq!(messages[0].frame, data(std(1), &[]));
    }
    // A line without an end doesn't fill the memory.
    let endless = "x".repeat(1_000_000) + "\n(1.0) can0 001#";
    let (messages, skipped) = parse(Format::Candump, endless);
    assert_eq!((messages.len(), skipped), (1, 1));
}

#[test]
fn what_formats_can_not_hold() {
    let xl = at(START, XlFrame::new(1, &[1, 2]).unwrap().into());
    for &format in FORMATS
        .iter()
        .filter(|f| !matches!(f, Format::Candump | Format::Blf))
    {
        let mut writer = LogWriter::new(format, io::sink(), WriteOptions::new()).unwrap();
        assert_eq!(
            writer.write(&xl).unwrap_err().kind(),
            ErrorKind::Unsupported
        );
        writer.write(&at(START, data(std(1), &[]))).unwrap();
        writer.finish().unwrap();
    }
    let printed = String::from_utf8(write(Format::Printer, &[xl])).unwrap();
    assert!(printed.contains("XL"));
}

#[test]
fn candump_logs_hold_can_xl() {
    let frame = |f: XlFrame| at(START, f.into());
    let messages = [
        frame(
            XlFrame::new(0x123, &[0x11, 0x22, 0x33, 0x44])
                .unwrap()
                .with_vcid(0x45)
                .with_af(0x1234_5678)
                .with_sec(true),
        ),
        frame(XlFrame::new(0, &[0; 2048]).unwrap().with_rrs(true)),
        at(START, data(std(1), &[1])),
    ];
    let text = write(Format::Candump, &messages);
    let line = String::from_utf8_lossy(&text);
    let line = line.lines().next().unwrap();
    assert!(line.contains(" 45123#81:00:12345678#11223344 "), "{line}");
    let (read, skipped) = parse(Format::Candump, String::from_utf8(text).unwrap());
    let frames = |m: &[Message]| -> Vec<Frame> { m.iter().map(|m| m.frame.clone()).collect() };
    assert_eq!((frames(&read), skipped), (frames(&messages), 0));

    for bad in [
        "45123#81:00:12345678#",   // no data
        "45FFF#81:00:12345678#11", // a priority of 12 bits
        "5123#81:00:12345678#11",  // a digit too few
        "45123#81:00:1234567#11",  // the same
        "45123#81:00#11",
        "45123#+1:00:12345678#11",
        "45123#81:00:12345678#111",
    ] {
        assert!(canbus_io::parse_frame(bad).is_err(), "{bad}");
    }
}

#[test]
fn channels_get_numbers() {
    let buffer = Buffer::default();
    let options = WriteOptions::new().channel("body", 5);
    let mut writer = LogWriter::new(Format::Asc, buffer.clone(), options).unwrap();
    for channel in ["body", "can2"] {
        let msg = at(START, data(std(0x123), &[])).with_channel(channel);
        writer.write(&msg).unwrap();
    }
    writer.finish().unwrap();
    let text = buffer.text();
    assert!(text.contains(" 0.000000 5  123 "), "{text}");
    assert!(text.contains(" 0.000000 3  123 "), "{text}");
}

#[test]
fn files_by_extension() {
    let dir = Dir::new("extension");
    let messages = python_can_messages();
    for name in ["a.asc", "a.blf", "a.LOG", "a.csv.gz", "a.trc.gz"] {
        let path = dir.path(name);
        let mut writer = create(&path).unwrap();
        writer.write(&messages[0]).unwrap();
        writer.finish().unwrap();
        let compressed = std::fs::read(&path).unwrap().starts_with(&[0x1F, 0x8B]);
        let gz = path.extension().is_some_and(|e| e == "gz");
        assert_eq!(compressed, gz);
        let back = read(&path).unwrap().next().unwrap().unwrap();
        assert_eq!(back.frame, messages[0].frame);
        assert_eq!(back.timestamp, messages[0].timestamp);
    }
    let kind = |name: &str| read(dir.path(name)).unwrap_err().kind();
    assert_eq!(kind("missing.asc"), ErrorKind::Operation);
    assert_eq!(kind("a.txt"), ErrorKind::Operation);
    std::fs::write(dir.path("a.txt"), "").unwrap();
    assert_eq!(kind("a.txt"), ErrorKind::Unsupported);
    for name in ["a", "a.gz", "a.mdf", ".asc"] {
        assert_eq!(kind(name), ErrorKind::InvalidInput, "{name}");
    }
    // A damaged file ends with an error rather than as if it were complete.
    let whole = std::fs::read(dir.path("a.csv.gz")).unwrap();
    std::fs::write(dir.path("cut.csv.gz"), &whole[..whole.len() / 2]).unwrap();
    let last = read(dir.path("cut.csv.gz")).unwrap().last().unwrap();
    assert_eq!(last.unwrap_err().kind(), ErrorKind::Operation);
}

#[test]
fn converting() {
    let dir = Dir::new("convert");
    let (log, trc) = (dir.path("in.log"), dir.path("out.trc"));
    let mut text = write(Format::Candump, &python_can_messages());
    text.extend(b"nonsense\n");
    std::fs::write(&log, &text).unwrap();
    let done = convert(&log, &trc).unwrap();
    // TRC files have no error frames.
    assert_eq!(
        (done.messages, done.left_out, done.skipped_lines),
        (10, 1, 1)
    );
    assert_eq!(read(&trc).unwrap().count(), 10);

    let same = dir.path(".").join("in.log");
    let err = convert(&log, same).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
    assert_eq!(std::fs::read(&log).unwrap(), text);
}

#[test]
fn files_that_rotate() {
    let dir = Dir::new("rotate");
    let messages = |n: std::ops::Range<u64>| n.map(|n| at(START + n * 1000, data(std(1), &[1])));
    // The numbers of the files, and how many messages each has.
    let files = |name: &str, extension: &str| -> Vec<(String, usize)> {
        let mut files: Vec<_> = std::fs::read_dir(dir.path("")).unwrap().flatten().collect();
        files.retain(|f| f.file_name().to_string_lossy().starts_with(name));
        let mut files: Vec<(String, usize)> = files
            .iter()
            .map(|f| {
                let file_name = f.file_name().into_string().unwrap();
                let number = file_name.strip_suffix(extension).unwrap();
                let number = number.rsplit_once('#').map_or("last", |(_, n)| n);
                (number.to_owned(), read(f.path()).unwrap().count())
            })
            .collect();
        files.sort();
        files
    };
    let count = |list: &[(&str, usize)]| -> Vec<(String, usize)> {
        list.iter().map(|(n, c)| ((*n).to_owned(), *c)).collect()
    };

    let mut writer = RotatingWriter::create(dir.path("age.v1.csv.gz"), WriteOptions::new())
        .unwrap()
        .max_age(Duration::from_millis(10));
    for msg in messages(0..25) {
        writer.write(&msg).unwrap();
    }
    assert_eq!(writer.completed(), 2);
    writer.finish().unwrap();
    let expected = count(&[("000", 10), ("001", 10), ("last", 5)]);
    assert_eq!(files("age.v1", ".csv.gz"), expected);

    // Its lines have 43 bytes. As a listener.
    let mut writer = RotatingWriter::create(dir.path("size.log"), WriteOptions::new())
        .unwrap()
        .max_size(100);
    for msg in messages(0..7) {
        writer.on_message(&msg);
    }
    assert_eq!(writer.left_out(), 0);
    writer.stop().unwrap();
    let expected = count(&[("000", 3), ("001", 3), ("last", 1)]);
    assert_eq!(files("size", ".log"), expected);
}

#[test]
fn a_notifier_records_a_bus() {
    let dir = Dir::new("notifier");
    let path = dir.path("run.log");
    let open = || canbus::open(BusConfig::virtual_("recorded")).unwrap();
    let (bus, other): (Arc<dyn Bus>, _) = (open().into(), open());
    let printed = Buffer::default();
    let seen = canbus::BufferedReader::new();
    let notifier = Notifier::new([bus])
        .with(create(&path).unwrap())
        .with(Printer::new(printed.clone()))
        .with_inline(seen.clone())
        .start()
        .unwrap();
    for n in 0..100 {
        other.send(&data(std(n), &[1]), None).unwrap();
        seen.recv(Some(Duration::from_secs(5))).unwrap();
    }
    notifier.stop().unwrap();
    let recorded: Vec<Frame> = read(&path).unwrap().map(|m| m.unwrap().frame).collect();
    let sent: Vec<Frame> = (0..100).map(|n| data(std(n), &[1])).collect();
    assert_eq!(recorded, sent);
    assert_eq!(printed.text().lines().count(), 100);
}

#[test]
fn errors_while_listening_are_kept_for_the_end() {
    struct Full;
    impl Write for Full {
        fn write(&mut self, _: &[u8]) -> io::Result<usize> {
            Err(io::ErrorKind::StorageFull.into())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    let msg = at(START, data(std(1), &[]));
    let mut writer = LogWriter::new(Format::Candump, Full, WriteOptions::new()).unwrap();
    let mut printer = Printer::new(Full);
    // More than is buffered.
    for _ in 0..1000 {
        writer.on_message(&msg);
        printer.on_message(&msg);
    }
    assert_eq!(writer.stop().unwrap_err().kind(), ErrorKind::Operation);
    assert_eq!(printer.stop().unwrap_err().kind(), ErrorKind::Operation);
}

fn any_frame() -> impl Strategy<Value = Frame> {
    let id = prop_oneof![
        (0..=0x7FFu16).prop_map(std),
        (0..=0x1FFF_FFFFu32).prop_map(ext)
    ];
    let bytes = |max| prop::collection::vec(any::<u8>(), 0..=max);
    prop_oneof![
        (id.clone(), bytes(8)).prop_map(|(id, bytes)| data(id, &bytes)),
        (id.clone(), 0..=8u8).prop_map(|(id, dlc)| remote(id, dlc)),
        (id, bytes(64), any::<bool>(), any::<bool>())
            .prop_map(|(id, bytes, brs, esi)| fd(id, &bytes, brs, esi)),
        Just(bus_error()),
    ]
}

/// Messages in order, with times to the microsecond.
fn any_messages() -> impl Strategy<Value = Vec<Message>> {
    let msg = (any_frame(), 0..5_000_000u64, 0..4u32, any::<bool>());
    (START..2 * START, prop::collection::vec(msg, 1..20)).prop_map(|(start, list)| {
        let mut time = start;
        let message = |(frame, gap, channel, tx)| {
            time += gap;
            let direction = if tx { Direction::Tx } else { Direction::Rx };
            at(time, frame)
                .with_channel(channel)
                .with_direction(direction)
        };
        list.into_iter().map(message).collect()
    })
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 200,
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    /// What was written is read back, and written again the same.
    #[test]
    fn round_trips(messages in any_messages()) {
        for &format in FORMATS {
            let file = write(format, &messages);
            let (back, skipped) = parse(format, file.clone());
            prop_assert_eq!(skipped, 0);
            if back.is_empty() {
                // Only errors, for TRC. The file then says when it was written.
                continue;
            }
            prop_assert_eq!(&write(format, &back), &file);
            let mut wanted = messages.clone();
            match format {
                Format::Trc => wanted.retain(|m| !matches!(m.frame, Frame::Error(_))),
                Format::Asc | Format::Blf | Format::Candump => for msg in &mut wanted {
                    if let Frame::Error(_) = msg.frame {
                        msg.direction = Direction::Rx;
                    }
                },
                _ => {}
            }
            prop_assert_eq!(back.len(), wanted.len());
            // An hour that a change of clocks repeats is ambiguous in ASC files.
            let shift = if format == Format::Asc {
                back[0].timestamp.as_nanos().abs_diff(wanted[0].timestamp.as_nanos())
            } else {
                0
            };
            prop_assert!(shift == 0 || shift == 3_600_000_000_000, "{shift}");
            for (got, want) in back.iter().zip(&wanted) {
                let off = got.timestamp.as_nanos().abs_diff(want.timestamp.as_nanos());
                prop_assert_eq!(off, shift);
                if format == Format::Csv {
                    prop_assert_eq!(got.frame.data(), want.frame.data());
                    prop_assert_eq!(got.frame.id(), want.frame.id());
                    continue;
                }
                prop_assert_eq!(&got.frame, &want.frame);
                prop_assert_eq!(got.direction, want.direction);
                if format == Format::Candump {
                    let name = want.channel.as_ref().map(|c| format!("can{c}").into());
                    prop_assert_eq!(&got.channel, &name);
                } else {
                    prop_assert_eq!(&got.channel, &want.channel);
                }
            }
        }
    }

    /// Damaged files give messages or skipped lines, but never a panic.
    #[test]
    fn damaged_files(
        messages in any_messages(),
        damage in prop::collection::vec((any::<prop::sample::Index>(), any::<u8>()), 1..30),
    ) {
        for &format in FORMATS {
            let mut bytes = write(format, &messages);
            for (index, byte) in &damage {
                let index = index.index(bytes.len());
                bytes[index] = *byte;
            }
            // The start of a BLF or MF4 file is read at once.
            if let Ok(reader) = LogReader::new(format, io::Cursor::new(bytes)) {
                reader.for_each(drop);
            }
        }
    }

    #[test]
    fn any_words(words in prop::collection::vec("[-+0-9a-fxX.#_():;=$,]{0,12}|[A-Za-z]{1,8}|Rx|CANFD|\n| ", 0..100)) {
        for format in FORMATS.iter().copied().filter(|f| !matches!(f, Format::Blf | Format::Mf4)) {
            for header in ["", ";$FILEVERSION=2.1\n;$COLUMNS=N,O,T,B,I,d,R,L,D\n", ";$FILEVERSION=1.3\n"] {
                let text = header.to_owned() + &words.join(" ");
                LogReader::new(format, io::Cursor::new(text)).unwrap().for_each(drop);
            }
        }
    }
}

#[test]
fn batches_have_what_single_messages_have() {
    let dir = Dir::new("batches");
    let messages: Vec<_> = (0..25)
        .map(|n: u8| {
            let frame = match n % 3 {
                0 => data(std(n.into()), &[n; 3]),
                1 => data(ext(0x1_0000 + u32::from(n)), &[n; 8]),
                _ => fd(std(n.into()), &[n; 12], true, false),
            };
            at(START + 1000 * u64::from(n), frame)
        })
        .collect();
    for format in [Format::Asc, Format::Blf, Format::Candump] {
        let path = dir.path(&format!(
            "batches.{}",
            match format {
                Format::Asc => "asc",
                Format::Blf => "blf",
                _ => "log",
            }
        ));
        let mut writer = create(&path).unwrap();
        for msg in &messages {
            writer.write(msg).unwrap();
        }
        writer.finish().unwrap();

        let single: Vec<_> = read(&path).unwrap().map(Result::unwrap).collect();
        let single = FrameBatch::from(&single[..]);
        let (mut reader, mut batch) = (read(&path).unwrap(), FrameBatch::new());
        let counts: Vec<_> = (0..4)
            .map(|_| reader.read_batch(&mut batch, 10).unwrap())
            .collect();
        assert_eq!(counts, [10, 10, 5, 0], "{format:?}");
        assert_eq!(batch.len(), messages.len());
        assert!(batch.messages().eq(single.messages()), "{format:?}");
    }
}

#[test]
fn a_batch_keeps_what_was_read_before_an_error() {
    struct Unplugged;
    impl io::Read for Unplugged {
        fn read(&mut self, _: &mut [u8]) -> io::Result<usize> {
            Err(io::Error::other("unplugged"))
        }
    }
    let file = io::Read::chain(&b"(1.000000) can0 123#0102\n"[..], Unplugged);
    let mut reader = LogReader::new(Format::Candump, file).unwrap();
    let mut batch = FrameBatch::new();
    assert!(reader.read_batch(&mut batch, 10).is_err());
    assert_eq!(batch.len(), 1);
}

#[test]
fn files_that_are_continued() {
    let dir = Dir::new("append");
    let first = at(START, data(std(0x123), &[1, 2]));
    let second = at(START + 1500, data(ext(0x123), &[3]));
    for name in [
        "log.csv",
        "log.log",
        #[cfg(feature = "gz")]
        "log.csv.gz",
        #[cfg(feature = "blf")]
        "log.blf",
        #[cfg(feature = "sqlite")]
        "log.db",
    ] {
        let path = dir.path(name);
        for msg in [&first, &second] {
            let mut writer = LogWriter::append(&path, WriteOptions::new()).unwrap();
            writer.write(msg).unwrap();
            writer.finish().unwrap();
        }
        let mut reader = read(&path).unwrap();
        let messages: Vec<Message> = reader.by_ref().map(Result::unwrap).collect();
        assert_eq!(reader.skipped_lines(), 0, "{name}");
        let seen: Vec<_> = messages.iter().map(|m| (m.timestamp, &m.frame)).collect();
        let expected = [&first, &second].map(|m| (m.timestamp, &m.frame));
        assert_eq!(seen, expected, "{name}");
    }
}

#[test]
fn a_line_that_is_not_complete_is_ended_before_going_on() {
    let dir = Dir::new("append-line");
    let path = dir.path("log.log");
    std::fs::write(&path, "(1.000000) can0 123#01\n(2.000000) can0 12").unwrap();
    let mut writer = LogWriter::append(&path, WriteOptions::new()).unwrap();
    writer.write(&at(START, data(std(1), &[]))).unwrap();
    writer.finish().unwrap();
    let mut reader = read(&path).unwrap();
    assert_eq!(reader.by_ref().map(Result::unwrap).count(), 2);
    assert_eq!(reader.skipped_lines(), 1);
}

#[test]
fn files_that_can_not_be_continued_are_left_alone() {
    let dir = Dir::new("append-not");
    for (name, kind) in [
        ("log.asc", ErrorKind::Unsupported),
        ("log.trc", ErrorKind::Unsupported),
        #[cfg(feature = "blf")]
        ("short.blf", ErrorKind::InvalidInput),
    ] {
        let path = dir.path(name);
        std::fs::write(&path, "something").unwrap();
        let error = LogWriter::append(&path, WriteOptions::new()).unwrap_err();
        assert_eq!(error.kind(), kind, "{name}");
        assert_eq!(std::fs::read(&path).unwrap(), b"something");
    }
}

#[test]
#[allow(clippy::single_element_loop)] // depends on the features
fn events_are_no_messages() {
    let time = |micros: u64| at(micros, bus_error()).timestamp;
    for format in [
        Format::Asc,
        #[cfg(feature = "blf")]
        Format::Blf,
    ] {
        let buffer = Buffer::default();
        let mut writer = LogWriter::new(format, buffer.clone(), WriteOptions::new()).unwrap();
        writer.write_event("door\nopened", time(START)).unwrap();
        let msg = at(START + 10, data(std(1), &[7]));
        writer.write(&msg).unwrap();
        writer.write_event("x", time(START + 20)).unwrap();
        writer.write(&msg).unwrap();
        writer.finish().unwrap();
        let file = buffer.0.lock().unwrap().clone();
        if format == Format::Asc {
            assert!(buffer.text().contains(" 0.000000 door opened\n"));
        } else {
            let mut reader = LogReader::new(format, io::Cursor::new(file.clone())).unwrap();
            assert_eq!(reader.by_ref().count(), 2);
            assert_eq!(reader.other_objects(), 2);
        }
        assert_eq!(parse(format, file), (vec![msg.clone(), msg], 0));
    }
    let mut writer = LogWriter::new(Format::Csv, Buffer::default(), WriteOptions::new()).unwrap();
    let error = writer.write_event("x", time(START)).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Unsupported);
}
