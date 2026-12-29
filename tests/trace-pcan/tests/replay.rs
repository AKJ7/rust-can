//! Records and repeats calls to the simulated library, and repeats those that were recorded
//! with the real one.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Duration;
use std::{env, fs};

use canbus::{Bus, BusConfig, DataFrame, FdConfig, FdFrame, Frame, RemoteFrame, id, open};
use sim_core::testing::{PrivateLibrary, library};
use trace_core::{Call, Value};

const SECOND: Option<Duration> = Some(Duration::from_secs(1));

/// What is recorded: the process that [`record`] starts does this.
#[test]
fn exchange() {
    let Some(fd) = env::var_os("TRACE_TEST_FD") else {
        return;
    };
    let bus = |channel: &str| {
        let config = BusConfig {
            bitrate: Some(500_000),
            fd: (fd == "1").then_some(FdConfig {
                data_bitrate: Some(2_000_000),
            }),
            ..BusConfig::new("pcan", channel)
        };
        open(config).unwrap()
    };
    let (a, b) = (bus("PCAN_USBBUS1"), bus("PCAN_USBBUS2"));
    let standard = id::standard(0x123).unwrap();
    let extended = id::extended(0x1234_5678).unwrap();
    let mut frames: Vec<Frame> = vec![
        DataFrame::new(standard, &[1, 2, 3]).unwrap().into(),
        DataFrame::new(extended, &[]).unwrap().into(),
        RemoteFrame::new(standard, 4).unwrap().into(),
    ];
    if fd == "1" {
        let frame = FdFrame::new(extended, &[0xA5; 20]).unwrap();
        frames.push(frame.with_brs(true).into());
    }
    for (from, to) in [(&a, &b), (&b, &a)] {
        // So that it finds nothing for some time.
        assert!(to.recv(Some(Duration::from_millis(20))).unwrap().is_none());
        for frame in &frames {
            from.send(frame, SECOND).unwrap();
        }
        for frame in &frames {
            assert_eq!(to.recv(SECOND).unwrap().unwrap().frame, *frame);
        }
    }
}

fn record(name: &str, fd: bool) -> Vec<Call> {
    let file = env::temp_dir().join(format!("trace-{name}-{}.jsonl", std::process::id()));
    let output = Command::new(env::current_exe().unwrap())
        .args(["--exact", "exchange"])
        .env("TRACE_TEST_FD", if fd { "1" } else { "0" })
        .env("RUST_CAN_PCAN_LIBRARY", library("trace_pcan"))
        .env(trace_pcan::LIBRARY, library("sim_pcan"))
        .env(trace_core::FILE, &file)
        .output()
        .unwrap();
    assert!(output.status.success(), "{output:?}");
    let calls = trace_core::read(&file).unwrap();
    fs::remove_file(file).unwrap();
    calls
}

fn replay(calls: &[Call]) -> Vec<trace_core::Disagreement> {
    let simulator = PrivateLibrary::new("sim_pcan");
    trace_pcan::replay(calls, simulator.path()).unwrap()
}

#[test]
fn classic() {
    let calls = record("classic", false);
    let count = |name: &str| calls.iter().filter(|c| c.name == name).count();
    assert_eq!(count("CAN_Initialize"), 2);
    assert_eq!(count("CAN_Write"), 6);
    assert_eq!(count("CAN_Uninitialize"), 2);
    let written = calls.iter().find(|c| c.name == "CAN_Write").unwrap();
    let Value::Bytes(message) = &written.arguments[1] else {
        panic!("{written:?}")
    };
    assert_eq!(message[..9], [0x23, 1, 0, 0, 0, 3, 1, 2, 3]);
    assert_eq!(replay(&calls), []);
}

#[test]
fn fd() {
    let calls = record("fd", true);
    assert!(calls.iter().any(|c| c.name == "CAN_InitializeFD"));
    assert_eq!(replay(&calls), []);
}

#[test]
fn disagreements() {
    let mut calls = record("disagreements", false);
    // As if the real library had delivered something else, and refused a frame.
    let read = |c: &&mut Call| c.name == "CAN_Read" && c.result == 0;
    let changed = calls.iter_mut().find(read).unwrap();
    let Value::Bytes(message) = &mut changed.outputs[1] else {
        panic!()
    };
    message[6] ^= 1;
    let refused = calls.iter_mut().rev().find(|c| c.name == "CAN_Write");
    refused.unwrap().result = 0x80;
    let found = replay(&calls);
    let names: Vec<&str> = found.iter().map(|d| d.recorded.name.as_str()).collect();
    assert_eq!(names, ["CAN_Read", "CAN_Write"]);
    assert!(found[0].to_string().contains("repeated: "));
}

#[test]
fn recorded_with_the_real_library() {
    let traces = Path::new(env!("CARGO_MANIFEST_DIR")).join("traces");
    let mut files: Vec<PathBuf> = fs::read_dir(traces)
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|e| e == "jsonl"))
        .collect();
    files.extend(env::var_os("TRACE_REPLAY").map(PathBuf::from));
    for file in files {
        let found = replay(&trace_core::read(&file).unwrap());
        let list: Vec<String> = found.iter().map(ToString::to_string).collect();
        assert!(list.is_empty(), "{}:\n{}", file.display(), list.join("\n"));
    }
}
