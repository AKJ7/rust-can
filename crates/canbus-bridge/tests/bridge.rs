//! Drivers that run in the bridge: the simulated ones.
//!
//! On Windows, a bridge has to be a 32-bit program, and so do these tests.
#![cfg(any(not(windows), target_arch = "x86"))]

use std::fs;
use std::time::Duration;

use canbus::conformance::Harness;
use canbus::{Bus, BusConfig, DataFrame, ErrorKind, Frame, id, open};
use sim_core::testing::PrivateLibrary;

const PROGRAM: &str = env!("CARGO_BIN_EXE_rust-can-bridge32");
const LONG: Option<Duration> = Some(Duration::from_secs(2));

fn frame(raw: u32, data: &[u8]) -> Frame {
    DataFrame::new(id::extended(raw).unwrap(), data)
        .unwrap()
        .into()
}

/// Each bus has a bridge of its own, and with it a cable of its own.
fn j2534(library: &PrivateLibrary, program: &str) -> BusConfig {
    BusConfig {
        receive_own_messages: true,
        ..BusConfig::new("j2534", library.path().to_str().unwrap())
    }
    .with_extra("bridge", program)
}

fn talks_to_j2534(program: &str) {
    let library = PrivateLibrary::new("sim_j2534");
    let config = j2534(&library, program);
    let bus = open(config.clone()).unwrap();
    let device = bus.info().device.clone().unwrap();
    assert!(device.ends_with("firmware 1.17, driver 3.02"), "{device}");
    for len in 0..=8u8 {
        let frame = frame(0x18DA_F110, &vec![0xA0 | len; len.into()]);
        bus.send(&frame, LONG).unwrap();
        assert_eq!(bus.recv(LONG).unwrap().unwrap().frame, frame);
    }
    let short = Some(Duration::from_millis(50));
    assert!(bus.recv(short).unwrap().is_none());
    bus.close().unwrap();

    let wrong = BusConfig {
        bitrate: Some(1234),
        ..config
    };
    let err = open(wrong).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(
        err.message().contains("invalid bitrate (simulated)"),
        "{err}"
    );
    let missing = BusConfig::new("j2534", "/none/x.dll").with_extra("bridge", program);
    let err = open(missing).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Unavailable, "{err}");
}

#[test]
fn j2534_drivers() {
    talks_to_j2534(PROGRAM);
}

/// `CANBUS_TEST_J2534_BRIDGE` names `CANExplorer`'s `j2534_bridge.py`. It needs nothing but
/// Python.
#[cfg(unix)]
#[test]
fn canexplorers_bridge() {
    use std::os::unix::fs::PermissionsExt as _;

    let Ok(script) = std::env::var("CANBUS_TEST_J2534_BRIDGE") else {
        eprintln!("skipped: CANBUS_TEST_J2534_BRIDGE is not set");
        return;
    };
    let file = format!("canbus-bridge-{}.sh", std::process::id());
    let program = std::env::temp_dir().join(file);
    fs::write(&program, format!("#!/bin/sh\nexec python3 '{script}'\n")).unwrap();
    fs::set_permissions(&program, fs::Permissions::from_mode(0o755)).unwrap();
    talks_to_j2534(program.to_str().unwrap());
    fs::remove_file(program).unwrap();
}

#[test]
fn rp1210_drivers() {
    let library = PrivateLibrary::new("sim_rp1210");
    let directory = library.path().parent().unwrap();
    let ini = "[VendorInformation]\nName=Sim\nDevices=1\nProtocols=1\n\
               [ProtocolInformation1]\nProtocolString=CAN\n";
    fs::write(directory.join("SIM32.INI"), ini).unwrap();
    let config = BusConfig {
        receive_own_messages: true,
        ..BusConfig::new("rp1210", "SIM32:1")
    }
    .with_extra("directory", directory.to_str().unwrap())
    .with_extra("library", library.path().to_str().unwrap())
    .with_extra("bridge", PROGRAM);
    let bus = open(config.clone()).unwrap();
    let sent = frame(0x18FE_F100, &[1, 2, 3]);
    bus.send(&sent, LONG).unwrap();
    assert_eq!(bus.recv(LONG).unwrap().unwrap().frame, sent);
    let wrong = BusConfig {
        bitrate: Some(83_333),
        ..config
    };
    let err = open(wrong).err().unwrap();
    assert!(err.message().contains("Invalid protocol"), "{err}");
}

/// Buses whose bridges can't hear each other, for the checks that need only one.
struct Bridged(PrivateLibrary);

impl Harness for Bridged {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let config = BusConfig {
            receive_own_messages,
            ..j2534(&self.0, PROGRAM)
        };
        open(config).unwrap()
    }
}

#[test]
fn timeouts_and_own_messages() {
    let harness = Bridged(PrivateLibrary::new("sim_j2534"));
    canbus::conformance::recv_times_out(&harness);
    canbus::conformance::own_messages(&harness);
    canbus::conformance::fd_frames(&harness);
}
