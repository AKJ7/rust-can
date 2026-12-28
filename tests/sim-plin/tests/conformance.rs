//! The plin backend against the simulated PLIN-API.
#![allow(unsafe_code)]

use std::sync::atomic::{AtomicU8, Ordering};
use std::time::{Duration, SystemTime};

use canbus::conformance::lin::LinHarness;
use canbus::lin::{self, LinBus, LinErrorKind, LinEvent, LinFrame, LinId, LinMode};
use canbus::{BusConfig, ErrorKind};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated PLIN-API") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_event(kind: u8);
            fn sim_unplug();
            fn sim_client_count() -> u32;
            fn sim_setups(hardware: u16) -> u32;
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
            library: PrivateLibrary::new("sim_plin"),
            next: AtomicU8::new(1),
        }
    }

    fn config(&self, channel: &str) -> BusConfig {
        BusConfig::new("plin", channel).with_extra("library", self.library.path().to_str().unwrap())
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
fn errors_and_states() {
    let adapter = Adapter::new();
    let bus = adapter.open(LinMode::Slave, false);
    let event = |kind| {
        // SAFETY: takes a number.
        unsafe { (adapter.sim().sim_event)(kind) };
        bus.recv(LONG).unwrap().unwrap().frame
    };
    for (number, kind) in [
        (1, LinErrorKind::Checksum),
        (2, LinErrorKind::Parity),
        (3, LinErrorKind::Sync),
        (4, LinErrorKind::Short),
    ] {
        let LinEvent::Error(e) = event(number) else {
            panic!("no error");
        };
        assert_eq!((e.kind(), e.id()), (kind, LinId::new(0x15).ok()));
        assert_eq!(e.data(), [1, 2]);
    }
    assert_eq!(event(5), LinEvent::WakeUp);
    assert_eq!(event(6), LinEvent::Sleep);
}

#[test]
fn joins_a_channel_that_is_set_up() {
    let adapter = Adapter::new();
    let setups = || {
        // SAFETY: takes a number.
        unsafe { (adapter.sim().sim_setups)(1) }
    };
    let _first = lin::open(&adapter.config("1")).unwrap();
    let _second = lin::open(&adapter.config("1")).unwrap();
    assert_eq!(setups(), 1);
    let other = BusConfig {
        bitrate: Some(9600),
        ..adapter.config("1")
    };
    let third = lin::open(&other).unwrap();
    assert_eq!(setups(), 2);
    assert_eq!(third.info().baudrate, 9600);
    assert_eq!(third.info().device.as_deref(), Some("PLIN-USB, channel 1"));
}

#[test]
fn opening_fails_cleanly() {
    let adapter = Adapter::new();
    let err = lin::open(&adapter.config("9")).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("handle is invalid"), "{err}");
    let err = lin::open(&adapter.config("x")).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
    // SAFETY: takes nothing.
    assert_eq!(unsafe { (adapter.sim().sim_client_count)() }, 0);
}

#[test]
fn listen_only() {
    let adapter = Adapter::new();
    let config = adapter.config("1@master").with_extra("listen_only", true);
    let bus = lin::open(&config).unwrap();
    assert_eq!(bus.info().mode, LinMode::Slave);
    let frame = LinFrame::new(LinId::MAX, &[1]).unwrap();
    assert!(bus.set_response(&frame).is_err());
    assert!(bus.publish(&frame).is_err());
}

#[test]
fn a_full_queue_and_unplugging() {
    let adapter = Adapter::new();
    let (slave, master) = (
        adapter.open(LinMode::Slave, false),
        adapter.open(LinMode::Master, false),
    );
    let before = SystemTime::now();
    for _ in 0..1025 {
        master
            .publish(&LinFrame::new(LinId::MAX, &[1]).unwrap())
            .unwrap();
    }
    let err = slave.recv(LONG).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Operation);
    let msg = slave.recv(LONG).unwrap().unwrap();
    let late = msg.timestamp.duration_since(before.into()).unwrap();
    assert!(late < Duration::from_secs(1), "{late:?}");

    // SAFETY: takes nothing.
    unsafe { (adapter.sim().sim_unplug)() };
    assert_eq!(slave.recv(LONG).unwrap_err().kind(), ErrorKind::Closed);
}

/// Through the registry, as CAN frames.
#[test]
fn opens_as_a_can_bus() {
    let adapter = Adapter::new();
    let bus = canbus::open(adapter.config("2@slave")).unwrap();
    assert_eq!(bus.info().interface, "plin");
    assert_eq!(bus.info().channel, "2@slave");
    assert_eq!(bus.info().bitrate, Some(19_200));
}
