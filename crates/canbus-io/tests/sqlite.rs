//! `SQLite` files, also those that other programs have open.
#![cfg(feature = "sqlite")]

use std::path::PathBuf;
use std::time::Duration;

use canbus_core::{
    DataFrame, ErrorKind, FdFrame, Frame, Message, RemoteFrame, Timestamp, TimestampSource,
    XlFrame, id,
};
use canbus_io::{Format, LogReader, LogWriter, RotatingWriter, WriteOptions};
use rusqlite::Connection;

struct Dir(PathBuf);

impl Dir {
    fn new(name: &str) -> Self {
        let path = std::env::temp_dir().join(format!("canbus-io-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&path).unwrap();
        Self(path)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn at(micros: u64, frame: Frame) -> Message {
    let nanos = (1_700_000_000_000_000 + micros) * 1000;
    Message::new(
        frame,
        Timestamp::from_nanos(nanos, TimestampSource::Unknown),
    )
}

fn data(n: u16) -> Frame {
    let id = id::standard(n % 0x800).unwrap();
    DataFrame::new(id, &n.to_le_bytes()).unwrap().into()
}

fn read(path: &PathBuf) -> (Vec<Message>, u64) {
    let mut reader = canbus_io::read(path).unwrap();
    let messages = reader.by_ref().map(Result::unwrap).collect();
    (messages, reader.skipped_lines())
}

#[test]
fn messages_come_back() {
    let dir = Dir::new("sqlite");
    let path = dir.0.join("a.db");
    // What was there before is replaced.
    std::fs::write(&path, "something else").unwrap();
    std::fs::write(dir.0.join("a.db-journal"), "of something else").unwrap();
    let mut writer = canbus_io::create(&path).unwrap();
    let extended = id::extended(0x1FFF_FFFF).unwrap();
    let mut messages: Vec<Message> = (0..2500).map(|n| at(u64::from(n) * 7, data(n))).collect();
    messages.push(at(20_000, RemoteFrame::new(extended, 5).unwrap().into()));
    messages.push(at(20_001, FdFrame::new(extended, &[1; 12]).unwrap().into()));
    for msg in &messages {
        writer.write(msg).unwrap();
    }
    let xl = at(0, XlFrame::new(1, &[1]).unwrap().into());
    assert_eq!(
        writer.write(&xl).unwrap_err().kind(),
        ErrorKind::Unsupported
    );

    // Another program sees what was written so far.
    let (early, _) = read(&path);
    assert!(early.len() >= 2000, "{}", early.len());
    assert_eq!(early, messages[..early.len()]);
    writer.finish().unwrap();
    assert_eq!(read(&path), (messages, 0));
}

#[test]
fn malformed_rows_are_skipped() {
    let dir = Dir::new("sqlite-rows");
    let path = dir.0.join("a.db");
    let mut writer = canbus_io::create(&path).unwrap();
    writer.write(&at(0, data(1))).unwrap();
    writer.finish().unwrap();
    let database = Connection::open(&path).unwrap();
    database
        .execute_batch(
            "INSERT INTO messages VALUES (-1.0, 1, 0, 0, 0, 0, x'');
             INSERT INTO messages VALUES (1.0, 2048, 0, 0, 0, 0, x'');
             INSERT INTO messages VALUES (1.0, 1, 0, 0, 0, 9, x'010203040506070809');
             INSERT INTO messages VALUES ('x', 1, 0, 0, 0, 0, x'');
             INSERT INTO messages VALUES (1.0, -1, 0, 0, 0, 0, x'');
             INSERT INTO messages VALUES (1, 1, 0, 0, 0, 0, NULL);",
        )
        .unwrap();
    drop(database);
    let (messages, skipped) = read(&path);
    assert_eq!((messages.len(), skipped), (3, 4));
}

#[test]
fn files_that_can_not_be_used() {
    let dir = Dir::new("sqlite-errors");
    let path = dir.0.join("a.db");
    let error = || canbus_io::read(&path).unwrap_err();
    assert_eq!(error().kind(), ErrorKind::Operation);
    std::fs::write(&path, [b'x'; 5000]).unwrap();
    assert_eq!(error().kind(), ErrorKind::InvalidInput);
    std::fs::remove_file(&path).unwrap();
    let database = Connection::open(&path).unwrap();
    database.execute_batch("CREATE TABLE other (x)").unwrap();
    assert!(error().to_string().contains("messages"), "{}", error());

    // Only by its path
    let options = WriteOptions::new();
    let err = LogWriter::new(Format::Sqlite, std::io::sink(), options.clone()).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Unsupported);
    let err = LogReader::new(Format::Sqlite, std::io::empty()).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Unsupported);
    let err = LogWriter::create(dir.0.join("a.db.gz"), options).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Unsupported);
    assert!(!dir.0.join("a.db.gz").exists());
}

#[test]
fn files_that_rotate() {
    let dir = Dir::new("sqlite-rotate");
    let mut writer = RotatingWriter::create(dir.0.join("a.db"), WriteOptions::new())
        .unwrap()
        .max_age(Duration::from_millis(1));
    for n in 0..25 {
        writer.write(&at(u64::from(n) * 100, data(n))).unwrap();
    }
    writer.finish().unwrap();
    let files = std::fs::read_dir(&dir.0).unwrap();
    let mut counts: Vec<usize> = files
        .map(|f| canbus_io::read(f.unwrap().path()).unwrap().count())
        .collect();
    counts.sort_unstable();
    assert_eq!(counts, [5, 10, 10]);
}
