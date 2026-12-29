//! The `tosun` backend against the simulated `libTSCAN`.
#![allow(unsafe_code)]

use canbus::{Capabilities, ErrorKind, FdConfig, Frame, lin, open};
use suite::{Adapters, Kind, LONG, frame, refused};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated libTSCAN") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_can_error();
        }
    }
}

const KIND: Kind = Kind {
    interface: "tosun",
    simulator: "sim_tosun",
    channel: |n| n.to_string(),
    extra: |_| Vec::new(),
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
    let config = adapters.config().with_extra("fd_non_iso", true);
    let bus = open(config).unwrap();
    assert_eq!(bus.info().bitrate, Some(500_000));
    assert_eq!(bus.info().data_bitrate, Some(2_000_000));
    for (name, value) in [
        ("kbaud", 500),
        ("data_kbaud", 2000),
        ("controller", 2),
        ("listen_only", 0),
        ("termination", 1),
    ] {
        assert_eq!(adapters.setting(name), Some(value), "{name}");
    }
    let mut config = adapters.config().with_extra("termination", false);
    (config.fd, config.bitrate) = (None, Some(125_000));
    drop(open(config).unwrap());
    assert_eq!(adapters.setting("kbaud"), Some(125));
    assert_eq!(adapters.setting("termination"), Some(0));
}

#[test]
fn devices_and_channels() {
    let adapters = Adapters::new(KIND, false);
    let a = open(adapters.channel("SIM0:3")).unwrap();
    let b = open(adapters.channel("SIM1")).unwrap();
    // Along with LIN on the same device.
    let library = adapters.library.path().to_str().unwrap();
    let lin = canbus::BusConfig::new("tosun_lin", "SIM1:0").with_extra("library", library);
    let lin = lin::open(&lin).unwrap();
    a.send(&frame(1), LONG).unwrap();
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(1));
    drop(lin);
    b.send(&frame(2), LONG).unwrap();
    assert_eq!(a.recv(LONG).unwrap().unwrap().frame, frame(2));

    for channel in ["SIM0:4", "SIM2"] {
        assert_eq!(
            refused(adapters.channel(channel)),
            ErrorKind::Initialization
        );
    }
    let mut config = adapters.channel("SIM1:1");
    config.fd = Some(FdConfig::default());
    let err = open(config).err().unwrap();
    assert!(err.message().contains("no CAN FD"), "{err}");
}

#[test]
fn errors_on_the_bus() {
    let adapters = Adapters::new(KIND, false);
    let bus = adapters.bus();
    let capabilities = bus.info().capabilities;
    assert!(capabilities.contains(Capabilities::ERROR_FRAMES));
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes nothing.
    unsafe { (sim.sim_can_error)() };
    let received = bus.recv(LONG).unwrap().unwrap().frame;
    assert!(matches!(received, Frame::Error(_)));
}
