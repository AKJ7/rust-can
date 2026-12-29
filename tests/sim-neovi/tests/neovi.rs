//! The `neovi` backend against the simulated `icsneo40`.
#![allow(unsafe_code)]

use canbus::{ErrorKind, Frame, TimestampSource, open};
use suite::{Adapters, Kind, LONG, frame, refused};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated icsneo40") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_error();
        }
    }
}

const KIND: Kind = Kind {
    interface: "neovi",
    simulator: "sim_neovi",
    channel: |_| "HSCAN".into(),
    extra: |n| vec![("serial", format!("A0000{n}"))],
    unplugged: Some(ErrorKind::Operation),
    says_losses: false,
    queue_size: 1024,
};

// Its functions don't say when a queue is full, so that part has no test.
mod classic {
    use super::*;

    canbus::conformance_tests!(Adapters::new(KIND, false));
    canbus::async_conformance_tests!(Adapters::new(KIND, false));
    suite::suite!(@ KIND, false, every_kind_of_frame, listen_only, unplugging, opens_again);
}

mod fd {
    use super::*;

    canbus::conformance_tests!(Adapters::new(KIND, true));
    canbus::async_conformance_tests!(Adapters::new(KIND, true));
    suite::suite!(@ KIND, true, every_kind_of_frame, listen_only, unplugging, opens_again);
}

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, true);
    let mut config = adapters.config();
    let bus = open(config.clone()).unwrap();
    let device = bus.info().device.as_deref();
    assert_eq!(device, Some("Intrepid adapter A00000"));
    assert_eq!(adapters.setting("bitrate 1"), Some(500_000));
    assert_eq!(adapters.setting("data bitrate 1"), Some(2_000_000));
    // In use.
    assert_eq!(refused(config.clone()), ErrorKind::Initialization);
    drop(bus);
    config.bitrate = Some(9_000_000);
    let err = open(config).err().unwrap();
    assert!(err.message().contains("a simulated error"), "{err}");
    assert_eq!(adapters.setting("open"), Some(0));

    let adapters = Adapters::new(KIND, false);
    let mut config = adapters.channel("DWCAN_09").with_extra("type_filter", 7);
    config.bitrate = None;
    let bus = open(config).unwrap();
    assert_eq!(bus.info().bitrate, None);
    assert_eq!(adapters.setting("bitrate 534"), None);

    let other = adapters.channel("HSCAN").with_extra("type_filter", 8);
    assert_eq!(refused(other), ErrorKind::Initialization);
    let other = adapters.channel("HSCAN").with_extra("serial", "123");
    assert_eq!(refused(other), ErrorKind::Initialization);
}

#[test]
fn several_networks() {
    let adapters = Adapters::new(KIND, false);
    let networks = "HSCAN, dwcan_09";
    let both = open(adapters.channel(networks).with_extra("serial", "A00000")).unwrap();
    let other = |channel: &str, serial: &str| {
        open(adapters.channel(channel).with_extra("serial", serial)).unwrap()
    };
    let (a, b) = (other("HSCAN", "A00001"), other("DWCAN_09", "A00002"));
    let c = other("MSCAN", "A00003");
    c.send(&frame(3), LONG).unwrap();
    a.send(&frame(1), LONG).unwrap();
    let first = both.recv(LONG).unwrap().unwrap();
    b.send(&frame(2), LONG).unwrap();
    let second = both.recv(LONG).unwrap().unwrap();
    assert_eq!((first.frame, second.frame), (frame(1), frame(2)));
    assert_eq!(first.channel, Some("HSCAN".into()));
    assert_eq!(second.channel, Some("dwcan_09".into()));
    let err = both.send(&frame(1), LONG).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Unsupported);
}

#[test]
fn times_and_errors() {
    let adapters = Adapters::new(KIND, false);
    let a = adapters.bus();
    let b = open(adapters.config().with_extra("use_system_timestamp", true)).unwrap();
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes nothing.
    unsafe { (sim.sim_error)() };
    for (bus, source) in [
        (&a, TimestampSource::Hardware),
        (&b, TimestampSource::Software),
    ] {
        let message = bus.recv(LONG).unwrap().unwrap();
        assert!(matches!(message.frame, Frame::Error(_)));
        assert_eq!(message.timestamp.source(), source);
    }
}
