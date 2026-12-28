//! The `iscan` backend against the simulated isCAN driver.
#![allow(unsafe_code)]

use canbus::{ErrorKind, open};
use suite::{Adapters, Kind, LONG, SHORT, frame, refused};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated isCAN driver") {
        env: "",
        names: [],
        locations: [],
        abi: "C",
        required {
            fn sim_bus_off(device: u8);
        }
    }
}

const KIND: Kind = Kind {
    interface: "iscan",
    simulator: "sim_iscan",
    channel: |n| n.to_string(),
    extra: |_| Vec::new(),
    unplugged: Some(ErrorKind::Closed),
    says_losses: true,
    queue_size: sim_iscan::QUEUE_SIZE,
};

suite::suite!(KIND);

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, false);
    let mut config = adapters.config();
    config.bitrate = None;
    let bus = open(config.clone()).unwrap();
    assert_eq!(adapters.setting("baudrate"), Some(7));
    // In use.
    assert_eq!(refused(config.clone()), ErrorKind::Initialization);
    drop(bus);
    config.bitrate = Some(5000);
    drop(open(config.clone()).unwrap());
    assert_eq!(adapters.setting("baudrate"), Some(0));
    config.bitrate = Some(400_000);
    assert_eq!(refused(config), ErrorKind::InvalidInput);

    let config = |channel: &str| adapters.channel(channel);
    assert_eq!(refused(config("9")), ErrorKind::Initialization);
    assert_eq!(refused(config("CAN0")), ErrorKind::InvalidInput);
    let slow = config("3").with_extra("poll_interval", "often");
    assert_eq!(refused(slow), ErrorKind::InvalidInput);
    assert_eq!(
        refused(Adapters::new(KIND, true).config()),
        ErrorKind::Unsupported
    );
}

#[test]
fn bus_off_is_an_error() {
    let adapters = Adapters::new(KIND, false);
    let bus = adapters.bus();
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes a number.
    unsafe { (sim.sim_bus_off)(0) };
    for err in [
        bus.recv(SHORT).unwrap_err(),
        bus.send(&frame(1), LONG).unwrap_err(),
    ] {
        assert_eq!((err.kind(), err.code()), (ErrorKind::Operation, Some(17)));
        assert!(err.message().contains("bus-off"), "{err}");
    }
}
