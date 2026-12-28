//! The `zlg` backend against the simulated `zlgcan`.
#![allow(unsafe_code)]

use canbus::{ErrorKind, Frame, open};
use suite::{Adapters, Kind, LONG, frame, refused};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated zlgcan") {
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
    interface: "zlg",
    simulator: "sim_zlg",
    channel: |n| format!("USBCANFD-200U:{}:{}", n / 2, n % 2),
    extra: |_| Vec::new(),
    // The library doesn't say.
    unplugged: None,
    says_losses: false,
    queue_size: 1024,
};

const CLASSIC: Kind = Kind {
    channel: |n| format!("USBCAN2:{}:{}", n / 2, n % 2),
    ..KIND
};

suite::suite!(KIND, fd);

mod classic_device {
    use super::*;

    suite::suite!(CLASSIC);
}

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, true);
    let bus = adapters.bus();
    assert_eq!(bus.info().device.as_deref(), Some("ZLG USBCANFD-200U"));
    for (name, value) in [
        ("canfd_standard", 0),
        ("canfd_abit_baud_rate", 500_000),
        ("canfd_dbit_baud_rate", 2_000_000),
        ("initenal_resistance", 1),
        ("listen_only", 0),
    ] {
        assert_eq!(adapters.setting(name), Some(value), "{name}");
    }
    let config = adapters.config().with_extra("termination", false);
    let _bus = open(config).unwrap();
    assert_eq!(adapters.setting("initenal_resistance"), Some(0));

    // This one refuses `canfd_standard`.
    drop(open(adapters.channel("USBCANFD_800U")).unwrap());

    let adapters = Adapters::new(CLASSIC, false);
    let mut config = adapters.config();
    config.bitrate = Some(250_000);
    drop(open(config).unwrap());
    assert_eq!(adapters.setting("baud_rate"), Some(250_000));
}

#[test]
fn what_cannot_be_opened() {
    let adapters = Adapters::new(CLASSIC, false);
    let config = |channel: &str| adapters.channel(channel);
    assert_eq!(refused(config("USBCAN2:7")), ErrorKind::Initialization);
    assert_eq!(refused(config("USBCAN2:0:7")), ErrorKind::Initialization);
    assert_eq!(refused(config("USBCAN3")), ErrorKind::InvalidInput);
    let mut odd = config("USBCAN2");
    odd.bitrate = Some(123_456);
    assert_eq!(refused(odd), ErrorKind::InvalidInput);
    // None of them stays open.
    assert_eq!(adapters.setting("open"), Some(0));

    let fd = Adapters::new(CLASSIC, true);
    assert_eq!(refused(fd.config()), ErrorKind::Unsupported);
}

#[test]
fn channels_share_a_device() {
    let adapters = Adapters::new(KIND, false);
    let (a, b) = (adapters.bus(), adapters.bus());
    let other = adapters.bus();
    assert_eq!(adapters.setting("open"), Some(2));
    a.close().unwrap();
    b.send(&frame(1), LONG).unwrap();
    assert_eq!(other.recv(LONG).unwrap().unwrap().frame, frame(1));
    b.close().unwrap();
    assert_eq!(adapters.setting("open"), Some(1));
}

#[test]
fn errors_on_the_bus() {
    let adapters = Adapters::new(KIND, false);
    let bus = adapters.bus();
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes nothing.
    unsafe { (sim.sim_error)() };
    let received = bus.recv(LONG).unwrap().unwrap().frame;
    assert!(matches!(received, Frame::Error(_)));
}
