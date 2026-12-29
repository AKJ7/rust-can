//! The `kvaser_lin` backend against the simulated `LINlib`.
#![allow(unsafe_code)]

use std::sync::atomic::{AtomicU8, Ordering};
use std::time::Duration;

use canbus::conformance::lin::LinHarness;
use canbus::lin::{self, Checksum, LinBus, LinErrorKind, LinEvent, LinFrame, LinId, LinMode};
use canbus::{BusConfig, ErrorKind};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated LINlib") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_event(flag: u32);
            fn sim_unplug();
            fn sim_open_count() -> u32;
        }
    }
}

const LONG: Option<Duration> = Some(Duration::from_secs(2));

/// Four channels on a cable of their own.
struct Adapter {
    library: PrivateLibrary,
    next: AtomicU8,
}

impl Adapter {
    fn new() -> Self {
        Self {
            library: PrivateLibrary::new("sim_kvaser_lin"),
            next: AtomicU8::new(0),
        }
    }

    fn config(&self, channel: &str) -> BusConfig {
        BusConfig::new("kvaser_lin", channel)
            .with_extra("library", self.library.path().to_str().unwrap())
    }

    fn sim(&self) -> &'static Sim {
        Sim::load(Some(self.library.path())).unwrap()
    }
}

impl LinHarness for Adapter {
    fn open(&self, mode: LinMode, own_messages: bool) -> Box<dyn LinBus> {
        let number = self.next.fetch_add(1, Ordering::Relaxed);
        let config = BusConfig {
            receive_own_messages: own_messages,
            ..self.config(&format!("{number}@{mode}"))
        };
        lin::open(&config).unwrap()
    }
}

canbus::lin_conformance_tests!(Adapter::new());

#[test]
fn errors_and_unplugging() {
    let adapter = Adapter::new();
    let bus = adapter.open(LinMode::Slave, false);
    for (flag, kind) in [
        (16, LinErrorKind::Checksum),
        (32, LinErrorKind::Parity),
        (64, LinErrorKind::Sync),
        (128, LinErrorKind::Bit),
    ] {
        // SAFETY: takes a number.
        unsafe { (adapter.sim().sim_event)(flag) };
        let LinEvent::Error(e) = bus.recv(LONG).unwrap().unwrap().frame else {
            panic!("no error");
        };
        assert_eq!((e.kind(), e.id()), (kind, LinId::new(0x15).ok()));
    }
    // SAFETY: takes a number.
    unsafe { (adapter.sim().sim_event)(4) };
    assert_eq!(bus.recv(LONG).unwrap().unwrap().frame, LinEvent::WakeUp);
    // SAFETY: takes nothing.
    unsafe { (adapter.sim().sim_unplug)() };
    assert_eq!(bus.recv(LONG).unwrap_err().kind(), ErrorKind::Closed);
}

#[test]
fn a_classic_bus() {
    let adapter = Adapter::new();
    let slave = adapter.open(LinMode::Slave, false);
    let config = adapter.config("1").with_extra("checksum", "classic");
    let master = lin::open(&config).unwrap();
    let frame = LinFrame::new(LinId::new(1).unwrap(), &[1]).unwrap();
    let err = master.publish(&frame).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
    let frame = frame.with_checksum(Checksum::Classic);
    master.publish(&frame).unwrap();
    assert!(slave.recv(LONG).unwrap().is_some());
}

#[test]
fn opening_fails_cleanly() {
    let adapter = Adapter::new();
    let err = lin::open(&adapter.config("9")).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("no such channel"), "{err}");
    drop(lin::open(&adapter.config("")).unwrap());
    // SAFETY: takes nothing.
    assert_eq!(unsafe { (adapter.sim().sim_open_count)() }, 0);
}
