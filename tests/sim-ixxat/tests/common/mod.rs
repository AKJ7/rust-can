//! What to expect of both VCIs.

use std::thread::sleep;
use std::time::{Duration, Instant};

use canbus::{BusState, Capabilities, ControllerState, ErrorKind, Frame, ProtocolViolation, open};

use crate::suite::{Adapters, Kind, LONG, SHORT, frame, refused};
use crate::{FD, KIND};

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated VCI") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_error(kind: u32);
        }
    }
}

pub const fn kind(simulator: &'static str) -> Kind {
    Kind {
        interface: "ixxat",
        simulator,
        channel: |n| (n % 4).to_string(),
        extra: |n| vec![("unique_hardware_id", format!("HW10000{}", n / 4 + 1))],
        unplugged: Some(ErrorKind::Closed),
        says_losses: true,
        queue_size: 1024,
    }
}

#[test]
fn finding_an_adapter() {
    let adapters = Adapters::new(KIND, FD);
    // Without an ID, it is the first.
    let bus = open(adapters.channel("")).unwrap();
    let device = bus.info().device.as_deref().unwrap();
    assert_eq!(device, "USB-to-CAN FD (sim), HW100001");
    let missing = adapters.config().with_extra("unique_hardware_id", "HW9");
    assert_eq!(refused(missing), ErrorKind::Initialization);
    assert_eq!(refused(adapters.channel("4")), ErrorKind::Initialization);
    assert_eq!(refused(adapters.channel("can0")), ErrorKind::InvalidInput);
    drop(bus);
    assert_eq!(adapters.setting("open"), Some(0));
}

#[test]
fn sharing_a_channel() {
    let adapters = Adapters::new(KIND, FD);
    let config = adapters.config();
    let first = open(config.clone()).unwrap();
    // The first one's mode stays, so this could not listen only.
    let quiet = config.clone().with_extra("listen_only", true);
    assert_eq!(refused(quiet), ErrorKind::Initialization);
    let second = open(config).unwrap();
    let other = adapters.bus();
    second.send(&frame(1), LONG).unwrap();
    assert_eq!(other.recv(LONG).unwrap().unwrap().frame, frame(1));
    let err = second.set_state(BusState::Active).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Operation);
    drop(second);
    other.send(&frame(2), LONG).unwrap();
    assert_eq!(first.recv(LONG).unwrap().unwrap().frame, frame(2));
}

#[test]
fn errors_and_recovery() {
    let adapters = Adapters::new(KIND, FD);
    let (a, b) = (adapters.bus(), adapters.bus());
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    let error = |kind| {
        // SAFETY: takes a number.
        unsafe { (sim.sim_error)(kind) };
        b.recv(LONG).unwrap().unwrap();
        match a.recv(LONG).unwrap().unwrap().frame {
            Frame::Error(error) => error,
            frame => panic!("{frame:?}"),
        }
    };
    assert_eq!(error(0).protocol_violation, Some(ProtocolViolation::Stuff));
    assert_eq!(error(1).controller_state, Some(ControllerState::Warning));
    assert_eq!(a.state().unwrap(), BusState::Active);
    assert_eq!(error(2).controller_state, Some(ControllerState::BusOff));
    assert_eq!(a.state().unwrap(), BusState::BusOff);
    assert!(a.send(&frame(1), LONG).is_err());
    a.set_state(BusState::Active).unwrap();
    assert_eq!(a.state().unwrap(), BusState::Active);
    a.send(&frame(2), LONG).unwrap();
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(2));
}

#[test]
fn the_adapter_sends_periodically() {
    let adapters = Adapters::new(KIND, FD);
    let (a, b) = (adapters.bus(), adapters.bus());
    assert!(a.info().capabilities.contains(Capabilities::PERIODIC));
    let period = Duration::from_millis(20);
    let mut task = a.send_periodic(&[frame(1)], period, None).unwrap().unwrap();
    assert_eq!(adapters.setting("ticks"), Some(40));
    assert_eq!(adapters.setting("count"), Some(0));
    let start = Instant::now();
    for _ in 0..5 {
        assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(1));
    }
    assert!(start.elapsed() > period * 3);
    task.update(&[frame(2)]).unwrap();
    // Those from before may still be waiting, as many as the time allowed.
    let before = start.elapsed().as_millis() / period.as_millis() + 1;
    let changed = |_| b.recv(LONG).unwrap().unwrap().frame == frame(2);
    assert!((0..=before).any(changed));
    let err = task.update(&[frame(1), frame(2)]).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
    task.stop().unwrap();
    assert!(!task.is_running());
    while b.recv(SHORT).unwrap().is_some() {}
    // The bus that sends doesn't receive them.
    assert_eq!(a.recv(Some(Duration::ZERO)).unwrap(), None);

    // For a time: at 0, 20 and 40 ms.
    let duration = Some(Duration::from_millis(50));
    let limited = a.send_periodic(&[frame(3)], period, duration).unwrap();
    assert_eq!(adapters.setting("count"), Some(3));
    sleep(Duration::from_millis(150));
    let limited = limited.unwrap();
    assert!(!limited.is_running());
    for _ in 0..3 {
        assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(3));
    }
    // Not before, as it would take back what a late adapter has yet to send.
    drop(limited);
    assert_eq!(b.recv(SHORT).unwrap(), None);

    // What it can't do is left to a thread.
    let two = [frame(1), frame(2)];
    assert!(a.send_periodic(&two, period, None).unwrap().is_none());
    let slow = Duration::from_secs(60);
    assert!(a.send_periodic(&two[..1], slow, None).unwrap().is_none());
    assert_eq!(adapters.setting("scheduled"), Some(3));

    // It ends with the bus.
    let mut last = a.send_periodic(&[frame(4)], period, None).unwrap().unwrap();
    drop(a);
    assert!(!last.is_running());
    assert_eq!(
        last.update(&[frame(5)]).unwrap_err().kind(),
        ErrorKind::Closed
    );
    last.stop().unwrap();
    while b.recv(SHORT).unwrap().is_some() {}
    drop(b);
    assert_eq!(adapters.setting("open"), Some(0));
}
