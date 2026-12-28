//! The `neousys` backend against the simulated `WDT_DIO` library.
#![allow(unsafe_code)]

use std::time::Duration;

use canbus::{
    BusState, ControllerState, ErrorClass, ErrorFrame, ErrorKind, Frame, ProtocolViolation, open,
};
use suite::{Adapters, Kind, LONG, frame, refused};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated WDT_DIO") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_status(channel: u32, status: u32);
        }
    }
}

const KIND: Kind = Kind {
    interface: "neousys",
    simulator: "sim_neousys",
    channel: |n| n.to_string(),
    extra: |_| Vec::new(),
    // The ports are part of the computer.
    unplugged: None,
    says_losses: false,
    queue_size: 4096,
};

suite::suite!(KIND);

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, false);
    let mut config = adapters.config();
    config.bitrate = Some(250_000);
    let bus = open(config.clone().with_extra("device", 3)).unwrap();
    assert_eq!(adapters.setting("bitrate"), Some(250_000));
    assert_eq!(bus.info().device.as_deref(), Some("Neousys device 3"));
    assert_eq!(refused(config), ErrorKind::Initialization);
    assert_eq!(refused(adapters.channel("4")), ErrorKind::Initialization);
    assert_eq!(refused(adapters.channel("x")), ErrorKind::InvalidInput);
}

#[test]
fn states_and_errors() {
    let adapters = Adapters::new(KIND, false);
    let bus = adapters.bus();
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes numbers.
    let status = |status| unsafe { (sim.sim_status)(0, status) };
    let error = || match bus.recv(LONG).unwrap().unwrap().frame {
        Frame::Error(e) => e,
        other => panic!("not an error: {other:?}"),
    };
    let state = |e: ErrorFrame| e.controller_state;

    status(0x43);
    assert_eq!(state(error()), Some(ControllerState::Warning));
    let e = error();
    assert_eq!(e.protocol_violation, Some(ProtocolViolation::Ack));
    assert!(e.class.contains(ErrorClass::NO_ACK));
    assert_eq!(bus.state().unwrap(), BusState::Warning);
    status(0x60);
    assert_eq!(state(error()), Some(ControllerState::Passive));
    status(0xE0);
    assert!(error().class.contains(ErrorClass::BUS_OFF));
    assert_eq!(bus.state().unwrap(), BusState::BusOff);
    // The same again is no news.
    status(0xE0);
    status(0);
    assert_eq!(state(error()), Some(ControllerState::Active));
    assert_eq!(bus.recv(Some(Duration::ZERO)).unwrap(), None);
}

/// If sending fails for good, nobody waits forever.
#[test]
fn sending_gives_up() {
    let adapters = Adapters::new(KIND, false);
    let bus = adapters.bus();
    adapters.tx_full(u32::MAX);
    let err = bus.send(&frame(1), None).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Timeout);
}
