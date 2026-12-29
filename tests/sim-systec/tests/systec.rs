//! The `systec` backend against the simulated `usbcan64.dll`.
#![allow(unsafe_code)]

use canbus::{BitTiming, BusState, ErrorKind, Timing, open};
use suite::{Adapters, Kind, LONG, frame, refused};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated USB-CAN") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_bus_off(number: u8, channel: u8);
        }
    }
}

const KIND: Kind = Kind {
    interface: "systec",
    simulator: "sim_systec",
    channel: |n| (n % 2).to_string(),
    extra: |n| vec![("device_number", (n / 2).to_string())],
    unplugged: Some(ErrorKind::Closed),
    says_losses: true,
    queue_size: sim_systec::QUEUE_SIZE,
};

suite::suite!(KIND);

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, false);
    let bus = adapters.bus();
    assert_eq!(adapters.setting("btr"), Some(0x001C));
    assert_eq!(adapters.setting("receive"), Some(4096));
    let device = bus.info().device.clone().unwrap();
    assert_eq!(device, "SYS TEC USB-CANmodul2 G4, S/N 1000");
    bus.flush_tx().unwrap();
    assert_eq!(adapters.setting("reset"), Some(0xFF0B));

    let mut config = adapters.config().with_extra("tx_buffer_entries", 100);
    let timing = BitTiming::from_registers(8_000_000, 0x01, 0x1C).unwrap();
    config.timing = Some(Timing::Classic(timing));
    let bus = open(config).unwrap();
    assert_eq!(bus.info().bitrate, Some(250_000));
    assert_eq!(adapters.setting("btr"), Some(0x011C));
    assert_eq!(adapters.setting("transmit"), Some(100));
}

#[test]
fn channels_share_a_module() {
    let adapters = Adapters::new(KIND, false);
    // Without a number, both are of the same module.
    let a = open(adapters.channel("0")).unwrap();
    let b = open(adapters.channel("1")).unwrap();
    assert_eq!(adapters.setting("open"), Some(1));
    assert_eq!(refused(adapters.channel("1")), ErrorKind::Initialization);
    a.send(&frame(1), LONG).unwrap();
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(1));
    drop(a);
    assert_eq!(adapters.setting("open"), Some(1));
    assert_eq!(refused(adapters.channel("2")), ErrorKind::InvalidInput);
    let missing = adapters.channel("0").with_extra("device_number", 7);
    let err = open(missing).err().unwrap();
    assert!(err.message().contains("no such module"), "{err}");
}

#[test]
fn bus_off_and_recovery() {
    let adapters = Adapters::new(KIND, false);
    let bus = adapters.bus();
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes numbers.
    unsafe { (sim.sim_bus_off)(0, 0) };
    assert_eq!(bus.state().unwrap(), BusState::BusOff);
    bus.set_state(BusState::Active).unwrap();
    assert_eq!(bus.state().unwrap(), BusState::Active);
    assert!(bus.set_state(BusState::Passive).is_err());
}
