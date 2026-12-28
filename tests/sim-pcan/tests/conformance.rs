//! The pcan backend against the simulated PCAN-Basic library.
#![allow(unsafe_code)]

use std::sync::atomic::{AtomicU16, Ordering};
use std::time::{Duration, Instant, SystemTime};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::AsyncHarness;
use canbus::{
    Bus, BusConfig, BusState, Capabilities, ControllerState, DataFrame, DynAsyncBus, ErrorClass,
    ErrorKind, FdConfig, FdFrame, Frame, ProtocolViolation, RemoteFrame, Timestamp, id, open,
    open_async,
};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated PCAN-Basic") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_bus_off(channel: u16) -> u32;
            fn sim_tx_full(count: u32);
            fn sim_unplug(channel: u16);
            fn CAN_GetValue(channel: u16, parameter: u8, buffer: *mut u32, size: u32) -> u32;
        }
    }
}

/// Eight adapters on a cable of their own.
struct Adapters {
    library: PrivateLibrary,
    fd: bool,
    next: AtomicU16,
}

const SHORT: Option<Duration> = Some(Duration::from_millis(100));
const LONG: Option<Duration> = Some(Duration::from_secs(2));

impl Adapters {
    fn new(fd: bool) -> Self {
        Self {
            library: PrivateLibrary::new("sim_pcan"),
            fd,
            next: AtomicU16::new(1),
        }
    }

    /// The configuration for the next adapter.
    fn config(&self) -> BusConfig {
        let number = self.next.fetch_add(1, Ordering::Relaxed);
        BusConfig {
            bitrate: Some(500_000),
            fd: self.fd.then_some(FdConfig {
                data_bitrate: Some(2_000_000),
            }),
            ..BusConfig::new("pcan", format!("PCAN_USBBUS{number}"))
        }
        .with_extra("library", self.library.path().to_str().unwrap())
    }

    fn bus(&self) -> Box<dyn Bus> {
        open(self.config()).unwrap()
    }

    fn sim(&self) -> &'static Sim {
        Sim::load(Some(self.library.path())).unwrap()
    }

    /// A parameter of `PCAN_USBBUS1`.
    fn parameter(&self, parameter: u8) -> u32 {
        let mut value = 0;
        // SAFETY: there is room for the value.
        let status = unsafe { (self.sim().CAN_GetValue)(0x51, parameter, &raw mut value, 4) };
        assert_eq!(status, 0);
        value
    }
}

impl Harness for Adapters {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let config = BusConfig {
            receive_own_messages,
            ..self.config()
        };
        open(config).unwrap()
    }
}

impl AsyncHarness for Adapters {
    async fn open(&self, receive_own_messages: bool) -> Box<dyn DynAsyncBus> {
        let config = BusConfig {
            receive_own_messages,
            ..self.config()
        };
        open_async(config).await.unwrap()
    }
}

mod fd {
    use super::*;

    canbus::conformance_tests!(Adapters::new(true));
    canbus::async_conformance_tests!(Adapters::new(true));
}

mod classic {
    use super::*;

    canbus::conformance_tests!(Adapters::new(false));
    canbus::async_conformance_tests!(Adapters::new(false));
}

fn frame(data: u8) -> Frame {
    DataFrame::new(id::standard(1).unwrap(), &[data])
        .unwrap()
        .into()
}

#[test]
fn bitrates_reach_the_driver() {
    const NOMINAL: u8 = 0x1A;
    const DATA: u8 = 0x1B;
    let adapters = Adapters::new(true);
    let bus = adapters.bus();
    assert_eq!(adapters.parameter(NOMINAL), 500_000);
    assert_eq!(adapters.parameter(DATA), 2_000_000);
    assert_eq!(bus.info().bitrate, Some(500_000));
    assert_eq!(bus.info().data_bitrate, Some(2_000_000));
    assert_eq!(
        bus.info().device.as_deref(),
        Some("PCAN-USB FD, device ID 1")
    );

    let adapters = Adapters::new(false);
    let mut config = adapters.config();
    config.bitrate = Some(200_000);
    let _bus = open(config).unwrap();
    assert_eq!(adapters.parameter(NOMINAL), 200_000);
}

#[test]
fn every_kind_of_frame() {
    for fd in [false, true] {
        let adapters = Adapters::new(fd);
        let (a, b) = (adapters.bus(), adapters.bus());
        let ext = id::extended(0x1FFF_FFFF).unwrap();
        let mut frames: Vec<Frame> = vec![
            RemoteFrame::new(ext, 5).unwrap().into(),
            DataFrame::new(id::standard(0).unwrap(), &[])
                .unwrap()
                .into(),
        ];
        if fd {
            let long = FdFrame::new(ext, &[7; 48]).unwrap().with_esi(true);
            let short = FdFrame::new(ext, &[7; 3]).unwrap().with_brs(true);
            frames.extend([long.into(), short.into()]);
        }
        for frame in &frames {
            a.send(frame, LONG).unwrap();
            assert_eq!(&b.recv(LONG).unwrap().unwrap().frame, frame);
        }
    }
}

#[test]
fn timestamps_are_the_time_of_day() {
    let adapters = Adapters::new(false);
    let (a, b) = (adapters.bus(), adapters.bus());
    for _ in 0..2 {
        a.send(&frame(1), LONG).unwrap();
        let time = b.recv(LONG).unwrap().unwrap().timestamp;
        let now = Timestamp::from(SystemTime::now()).as_nanos();
        assert!(now.abs_diff(time.as_nanos()) < 1_000_000_000);
    }
}

#[test]
fn a_channel_opens_once_and_only_with_an_adapter() {
    let adapters = Adapters::new(false);
    let config = adapters.config();
    let bus = open(config.clone()).unwrap();
    let err = open(config.clone()).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    // The failure didn't close the other one.
    bus.send(&frame(1), LONG).unwrap();
    bus.close().unwrap();
    drop(open(config.clone()).unwrap());

    let missing = BusConfig {
        channel: "PCAN_PCIBUS1".into(),
        ..config
    };
    let err = open(missing).err().unwrap();
    assert_eq!(err.code(), Some(0x1400));
    assert!(err.message().contains("handle is invalid"), "{err}");
}

#[test]
fn an_adapter_is_found_by_device_id() {
    let adapters = Adapters::new(false);
    let bus = open(adapters.config().with_extra("device_id", 3)).unwrap();
    assert_eq!(bus.info().channel, "PCAN_USBBUS3");
    let err = open(adapters.config().with_extra("device_id", 99)).err();
    assert_eq!(err.unwrap().kind(), ErrorKind::Initialization);
}

#[test]
fn listen_only() {
    const LISTEN_ONLY: u8 = 0x08;
    let adapters = Adapters::new(false);
    let quiet = open(adapters.config().with_extra("state", "passive")).unwrap();
    let other = adapters.bus();
    assert_eq!(adapters.parameter(LISTEN_ONLY), 1);
    assert_eq!(quiet.state().unwrap(), BusState::ListenOnly);
    assert_eq!(
        quiet.send(&frame(1), LONG).unwrap_err().kind(),
        ErrorKind::Operation
    );
    other.send(&frame(2), LONG).unwrap();
    assert_eq!(quiet.recv(LONG).unwrap().unwrap().frame, frame(2));

    quiet.set_state(BusState::Active).unwrap();
    assert_eq!(adapters.parameter(LISTEN_ONLY), 0);
    quiet.send(&frame(3), LONG).unwrap();
    assert_eq!(other.recv(LONG).unwrap().unwrap().frame, frame(3));
    assert!(quiet.set_state(BusState::BusOff).is_err());
}

#[test]
fn bus_off_and_recovery() {
    let adapters = Adapters::new(false);
    let (a, b) = (adapters.bus(), adapters.bus());
    assert_eq!(a.state().unwrap(), BusState::Active);
    // SAFETY: takes a number.
    unsafe { (adapters.sim().sim_bus_off)(0x51) };
    let Frame::Error(e) = a.recv(LONG).unwrap().unwrap().frame else {
        panic!("no error frame");
    };
    assert!(e.class.contains(ErrorClass::BUS_OFF));
    assert_eq!(e.controller_state, Some(ControllerState::BusOff));
    assert_eq!(a.state().unwrap(), BusState::BusOff);
    let err = a.send(&frame(1), LONG).unwrap_err();
    assert!(err.message().contains("bus-off"), "{err}");
    let err = a.recv(SHORT).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Operation);

    // Also while another thread waits on the old event.
    std::thread::scope(|s| {
        let waiting = s.spawn(|| {
            loop {
                if let Ok(msg) = a.recv(LONG) {
                    return msg.unwrap().frame;
                }
            }
        });
        a.set_state(BusState::Active).unwrap();
        assert_eq!(a.state().unwrap(), BusState::Active);
        b.send(&frame(2), LONG).unwrap();
        assert_eq!(waiting.join().unwrap(), frame(2));
    });
}

#[test]
fn a_classic_controller_reports_fd_frames_as_errors() {
    let adapters = Adapters::new(false);
    let classic = adapters.bus();
    let fd = open(BusConfig {
        fd: Some(FdConfig::default()),
        ..adapters.config()
    })
    .unwrap();
    assert!(
        classic
            .info()
            .capabilities
            .contains(Capabilities::ERROR_FRAMES)
    );
    let long = FdFrame::new(id::standard(1).unwrap(), &[0; 64]).unwrap();
    fd.send(&long.into(), LONG).unwrap();
    let Frame::Error(e) = classic.recv(LONG).unwrap().unwrap().frame else {
        panic!("no error frame");
    };
    assert_eq!(e.protocol_violation, Some(ProtocolViolation::Form));
    assert_eq!((e.tx_error_count, e.rx_error_count), (Some(0), Some(1)));
}

#[test]
fn full_queues() {
    let adapters = Adapters::new(false);
    let (a, b) = (adapters.bus(), adapters.bus());
    let sim = adapters.sim();
    // SAFETY: takes a number.
    unsafe { (sim.sim_tx_full)(3) };
    a.send(&frame(1), LONG).unwrap();
    // SAFETY: takes a number.
    unsafe { (sim.sim_tx_full)(1_000_000) };
    let start = Instant::now();
    let err = a.send(&frame(1), SHORT).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Timeout);
    assert!(start.elapsed() >= Duration::from_millis(90));
    // SAFETY: takes a number.
    unsafe { (sim.sim_tx_full)(0) };

    for _ in 0..sim_pcan::QUEUE_SIZE {
        a.send(&frame(2), LONG).unwrap();
    }
    assert_eq!(b.recv(LONG).unwrap_err().kind(), ErrorKind::Operation);
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(1));
}

#[test]
fn unplugging_closes_the_bus() {
    let adapters = Adapters::new(false);
    let bus = adapters.bus();
    std::thread::scope(|s| {
        let waiting = s.spawn(|| bus.recv(None));
        std::thread::sleep(Duration::from_millis(50));
        // SAFETY: takes a number.
        unsafe { (adapters.sim().sim_unplug)(0x51) };
        let err = waiting.join().unwrap().unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Closed);
    });
}
