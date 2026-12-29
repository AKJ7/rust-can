//! The `vector_lin` backend against the simulated XL Driver Library.
#![allow(unsafe_code)]

use std::sync::atomic::{AtomicU8, Ordering};
use std::time::Duration;

use canbus::conformance::lin::LinHarness;
use canbus::lin::{self, LinBus, LinErrorKind, LinEvent, LinFrame, LinId, LinMode};
use canbus::{BusConfig, ErrorKind};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated XL Driver Library") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_event(tag: u8);
            fn sim_unplug();
            fn sim_open_count() -> u32;
        }
    }
}

const LONG: Option<Duration> = Some(Duration::from_secs(2));

/// Four LIN channels, with even numbers, on a cable of their own.
struct Adapter {
    library: PrivateLibrary,
    next: AtomicU8,
}

impl Adapter {
    fn new() -> Self {
        Self {
            library: PrivateLibrary::new("sim_vector_lin"),
            next: AtomicU8::new(0),
        }
    }

    fn config(&self, channel: &str) -> BusConfig {
        BusConfig::new("vector_lin", channel)
            .with_extra("library", self.library.path().to_str().unwrap())
    }

    fn sim(&self) -> &'static Sim {
        Sim::load(Some(self.library.path())).unwrap()
    }
}

impl LinHarness for Adapter {
    fn open(&self, mode: LinMode, own_messages: bool) -> Box<dyn LinBus> {
        let number = self.next.fetch_add(2, Ordering::Relaxed);
        let config = BusConfig {
            receive_own_messages: own_messages,
            ..self.config(&format!("{number}@{mode}"))
        };
        lin::open(&config).unwrap()
    }
}

canbus::lin_conformance_tests!(Adapter::new());

#[test]
fn errors_and_states() {
    let adapter = Adapter::new();
    let bus = adapter.open(LinMode::Slave, false);
    let event = |tag| {
        // SAFETY: takes a number.
        unsafe { (adapter.sim().sim_event)(tag) };
        bus.recv(LONG).unwrap().unwrap().frame
    };
    let id = LinId::new(0x15).ok();
    for (tag, kind, id, data) in [
        (20, LinErrorKind::Checksum, id, &[1, 2][..]),
        (26, LinErrorKind::Checksum, id, &[]),
        (22, LinErrorKind::Sync, None, &[]),
        (21, LinErrorKind::Other(None), None, &[]),
    ] {
        let LinEvent::Error(e) = event(tag) else {
            panic!("no error");
        };
        assert_eq!((e.kind(), e.id(), e.data()), (kind, id, data));
    }
    assert_eq!(event(24), LinEvent::WakeUp);
    assert_eq!(event(25), LinEvent::Sleep);
}

#[test]
fn a_full_queue_and_unplugging() {
    let adapter = Adapter::new();
    let (slave, master) = (
        adapter.open(LinMode::Slave, false),
        adapter.open(LinMode::Master, false),
    );
    for _ in 0..257 {
        master
            .publish(&LinFrame::new(LinId::MAX, &[1]).unwrap())
            .unwrap();
    }
    assert_eq!(slave.recv(LONG).unwrap_err().kind(), ErrorKind::Operation);
    assert!(slave.recv(LONG).unwrap().is_some());
    // SAFETY: takes nothing.
    unsafe { (adapter.sim().sim_unplug)() };
    assert_eq!(slave.recv(LONG).unwrap_err().kind(), ErrorKind::Closed);
}

#[test]
fn opening_fails_cleanly() {
    let adapter = Adapter::new();
    let first = lin::open(&adapter.config("2")).unwrap();
    assert_eq!(first.info().device.as_deref(), Some("VN1611, S/N 7"));
    let error = |channel| lin::open(&adapter.config(channel)).err().unwrap();
    // It has no LIN.
    let err = error("1");
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("0 (VN1611), 2 (VN1611)"), "{err}");
    assert!(error("2").message().contains("another program"));
    drop(first);
    // SAFETY: takes nothing.
    assert_eq!(unsafe { (adapter.sim().sim_open_count)() }, 0);
}
