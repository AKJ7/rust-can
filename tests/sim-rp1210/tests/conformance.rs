//! The rp1210 backend against the simulated driver.
#![allow(unsafe_code)]

use std::fs;
use std::path::PathBuf;
use std::time::{Duration, SystemTime};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::AsyncHarness;
use canbus::{
    Bus, BusConfig, DataFrame, DynAsyncBus, ErrorKind, Frame, Timestamp, id, open, open_async,
};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What the simulator has besides the real API.
    struct Sim("the simulated RP1210 driver") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_unplug();
            fn sim_tx_full(count: u32);
            fn sim_client_count() -> u32;
        }
    }
}

const LONG: Option<Duration> = Some(Duration::from_secs(2));
const SHORT: Option<Duration> = Some(Duration::from_millis(100));

/// Devices on a cable of their own, and the files that describe their driver.
struct Devices {
    library: PrivateLibrary,
    directory: PathBuf,
}

impl Devices {
    fn new() -> Self {
        let library = PrivateLibrary::new("sim_rp1210");
        let directory = library.path().parent().unwrap().to_owned();
        let write = |name, text| fs::write(directory.join(name), text).unwrap();
        write(
            "RP121032.INI",
            "[RP1210Support]\nAPIImplementations=SIM32,J1939ONLY\n",
        );
        write(
            "SIM32.INI",
            "[VendorInformation]\nName=Simulated\nTimeStampWeight=10\nDevices=1,2,3\n\
             Protocols=1\n[DeviceInformation1]\nDeviceID=1\nDeviceDescription=USB\n\
             [ProtocolInformation1]\nProtocolString=CAN\n",
        );
        write(
            "J1939ONLY.INI",
            "[VendorInformation]\nDevices=1\nProtocols=1\n\
             [ProtocolInformation1]\nProtocolString=J1939\n",
        );
        Self { library, directory }
    }

    fn named(&self, channel: &str) -> BusConfig {
        BusConfig::new("rp1210", channel)
            .with_extra("directory", self.directory.to_str().unwrap())
            .with_extra("library", self.library.path().to_str().unwrap())
    }

    fn bus(&self) -> Box<dyn Bus> {
        open(self.named("SIM32:1")).unwrap()
    }

    fn sim(&self) -> &'static Sim {
        Sim::load(Some(self.library.path())).unwrap()
    }
}

impl Harness for Devices {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        open(BusConfig {
            receive_own_messages,
            ..self.named("SIM32:2")
        })
        .unwrap()
    }
}

impl AsyncHarness for Devices {
    async fn open(&self, receive_own_messages: bool) -> Box<dyn DynAsyncBus> {
        let config = BusConfig {
            receive_own_messages,
            ..self.named("SIM32:2")
        };
        open_async(config).await.unwrap()
    }
}

canbus::conformance_tests!(Devices::new());
canbus::async_conformance_tests!(Devices::new());

fn frame(data: u8) -> Frame {
    DataFrame::new(id::standard(1).unwrap(), &[data])
        .unwrap()
        .into()
}

#[test]
fn channels() {
    let devices = Devices::new();
    // The first device.
    let bus = open(devices.named("SIM32")).unwrap();
    assert_eq!(bus.info().device.as_deref(), Some("Simulated USB"));
    assert_eq!(bus.info().bitrate, Some(500_000));
    let message = |config| {
        let err = open(config).err().unwrap();
        assert_eq!(err.kind(), ErrorKind::Initialization);
        err.message().to_owned()
    };
    assert!(message(devices.named("SIM32:3")).ends_with("Invalid device"));
    assert!(message(devices.named("J1939ONLY:1")).contains("no CAN"));
    let missing = message(devices.named("NONE:1"));
    assert!(missing.contains("installed: SIM32, J1939ONLY"), "{missing}");
    let slow = BusConfig {
        bitrate: Some(83_333),
        ..devices.named("SIM32:1")
    };
    assert!(message(slow).ends_with("Invalid protocol"));
    drop(bus);
    // SAFETY: takes nothing.
    assert_eq!(unsafe { (devices.sim().sim_client_count)() }, 0);
}

#[test]
fn ticks_are_as_long_as_the_file_says() {
    let devices = Devices::new();
    let (a, b) = (devices.bus(), devices.bus());
    let mut times = Vec::new();
    for _ in 0..2 {
        a.send(&frame(1), LONG).unwrap();
        times.push(b.recv(LONG).unwrap().unwrap().timestamp);
        std::thread::sleep(Duration::from_millis(200));
    }
    let apart = times[1].duration_since(times[0]).unwrap();
    assert!((150..900).contains(&apart.as_millis()), "{apart:?}");
    let now = Timestamp::from(SystemTime::now()).as_nanos();
    assert!(now.abs_diff(times[1].as_nanos()) < 1_000_000_000);
}

#[test]
fn full_queues() {
    let devices = Devices::new();
    let (a, b) = (devices.bus(), devices.bus());
    let full = devices.sim().sim_tx_full;
    // SAFETY: takes a number.
    unsafe { full(3) };
    a.send(&frame(1), LONG).unwrap();
    // SAFETY: takes a number.
    unsafe { full(1_000_000) };
    let err = a.send(&frame(1), SHORT).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Timeout);
    // SAFETY: takes a number.
    unsafe { full(0) };
    for _ in 0..sim_rp1210::QUEUE_SIZE {
        a.send(&frame(2), LONG).unwrap();
    }
    assert_eq!(b.recv(LONG).unwrap_err().kind(), ErrorKind::Operation);
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(1));
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(2));
}

#[test]
fn unplugging_closes_the_bus() {
    let devices = Devices::new();
    let bus = devices.bus();
    // SAFETY: takes nothing.
    unsafe { (devices.sim().sim_unplug)() };
    let err = bus.recv(None).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Closed);
    assert!(err.message().contains("Client disconnected"), "{err}");
    assert_eq!(
        bus.send(&frame(1), LONG).unwrap_err().kind(),
        ErrorKind::Closed
    );
}
