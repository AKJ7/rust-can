//! The `usb2can` backend against the simulated `usb2can.dll`.
#![allow(unsafe_code)]

use canbus::{BitTiming, ErrorKind, Frame, ProtocolViolation, Timing, open};
use suite::{Adapters, Kind, LONG, refused};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated usb2can") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_code(code: i32);
        }
    }
}

const KIND: Kind = Kind {
    interface: "usb2can",
    simulator: "sim_usb2can",
    channel: |n| format!("ED00000{n}"),
    extra: |_| Vec::new(),
    unplugged: Some(ErrorKind::Closed),
    says_losses: true,
    queue_size: sim_usb2can::QUEUE_SIZE,
};

suite::suite!(KIND);

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, false);
    let mut config = adapters.config();
    config.bitrate = Some(125_000);
    let bus = open(config.clone()).unwrap();
    assert_eq!(adapters.setting("bitrate"), Some(125_000));
    assert_eq!(adapters.setting("flags"), Some(8));
    drop(bus);

    let timing = BitTiming::from_sample_point(8_000_000, 250_000, 87.5).unwrap();
    config.timing = Some(Timing::Classic(timing));
    let config = config
        .with_extra("flags", 12)
        .with_extra("serial", "ED000003");
    let bus = open(config).unwrap();
    assert_eq!(bus.info().bitrate, Some(250_000));
    assert_eq!(bus.info().channel, "ED000003");
    assert_eq!(adapters.setting("bitrate"), Some(250_000));
    assert_eq!(adapters.setting("flags"), Some(12));

    let config = |channel: &str| adapters.channel(channel);
    assert_eq!(refused(config("ED000009")), ErrorKind::Initialization);
    assert_eq!(refused(config("ED0;500")), ErrorKind::InvalidInput);
    let mut slow = config("ED000001");
    slow.bitrate = Some(500);
    assert_eq!(refused(slow), ErrorKind::InvalidInput);
}

#[test]
fn codes_of_receiving() {
    let adapters = Adapters::new(KIND, false);
    let bus = adapters.bus();
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes a number.
    let code = |code| unsafe { (sim.sim_code)(code) };
    code(24);
    let Frame::Error(e) = bus.recv(LONG).unwrap().unwrap().frame else {
        panic!("no error frame");
    };
    assert_eq!(e.protocol_violation, Some(ProtocolViolation::Ack));
    code(2);
    let err = bus.recv(LONG).unwrap_err();
    assert!(err.message().contains("bus-off"), "{err}");
}
