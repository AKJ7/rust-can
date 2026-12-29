//! What every simulated adapter with CAN is put through. Each package that has one includes
//! this file.
#![allow(unsafe_code)]
#![allow(dead_code)] // not every adapter can do everything

use std::ffi::CString;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::AsyncHarness;
use canbus::{
    Bus, BusConfig, BusState, Capabilities, DataFrame, DynAsyncBus, ErrorKind, FdConfig, FdFrame,
    Frame, RemoteFrame, Timestamp, id, open, open_async,
};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What `sim_core::controls!` defines.
    struct Controls("the simulator") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_tx_full(count: u32);
            fn sim_unplug();
            fn sim_setting(name: *const std::ffi::c_char) -> i64;
        }
    }
}

pub const SHORT: Option<Duration> = Some(Duration::from_millis(100));
pub const LONG: Option<Duration> = Some(Duration::from_secs(2));

/// What to test, and what to expect of it.
#[derive(Clone, Copy)]
pub struct Kind {
    pub interface: &'static str,
    /// The simulator's package, with underscores.
    pub simulator: &'static str,
    /// The names of at least four channels on one cable, counted from 0.
    pub channel: fn(u32) -> String,
    /// More options that each needs.
    pub extra: fn(u32) -> Vec<(&'static str, String)>,
    /// What receiving says when the adapter is gone, if the library tells.
    pub unplugged: Option<ErrorKind>,
    /// Whether the library says that frames were lost.
    pub says_losses: bool,
    /// How many frames the simulator keeps.
    pub queue_size: usize,
}

/// Several channels on a cable of their own.
pub struct Adapters {
    pub kind: Kind,
    pub library: PrivateLibrary,
    fd: bool,
    next: AtomicU32,
}

impl Adapters {
    pub fn new(kind: Kind, fd: bool) -> Self {
        Self {
            kind,
            library: PrivateLibrary::new(kind.simulator),
            fd,
            next: AtomicU32::new(0),
        }
    }

    /// The configuration for this channel.
    pub fn channel(&self, channel: impl Into<String>) -> BusConfig {
        BusConfig {
            bitrate: Some(500_000),
            fd: self.fd.then_some(FdConfig {
                data_bitrate: Some(2_000_000),
            }),
            ..BusConfig::new(self.kind.interface, channel)
        }
        .with_extra("library", self.library.path().to_str().unwrap())
    }

    /// The configuration for the next channel.
    pub fn config(&self) -> BusConfig {
        let number = self.next.fetch_add(1, Ordering::Relaxed);
        (self.kind.extra)(number).into_iter().fold(
            self.channel((self.kind.channel)(number)),
            |config, (name, value)| config.with_extra(name, value),
        )
    }

    pub fn bus(&self) -> Box<dyn Bus> {
        open(self.config()).unwrap()
    }

    fn controls(&self) -> &'static Controls {
        Controls::load(Some(self.library.path())).unwrap()
    }

    pub fn tx_full(&self, count: u32) {
        // SAFETY: takes a number.
        unsafe { (self.controls().sim_tx_full)(count) }
    }

    pub fn unplug(&self) {
        // SAFETY: takes nothing.
        unsafe { (self.controls().sim_unplug)() }
    }

    /// What the backend last told the library.
    pub fn setting(&self, name: &str) -> Option<i64> {
        let name = CString::new(name).unwrap();
        // SAFETY: it is a C string.
        let value = unsafe { (self.controls().sim_setting)(name.as_ptr()) };
        (value != i64::MIN).then_some(value)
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

pub fn frame(data: u8) -> Frame {
    DataFrame::new(id::standard(1).unwrap(), &[data])
        .unwrap()
        .into()
}

/// The kind of error that opening fails with.
pub fn refused(config: BusConfig) -> ErrorKind {
    open(config).err().expect("the bus opened").kind()
}

pub fn every_kind_of_frame(adapters: &Adapters) {
    let (a, b) = (adapters.bus(), adapters.bus());
    let ext = id::extended(0x1FFF_FFFF).unwrap();
    let std = id::standard(0x7FF).unwrap();
    let mut frames: Vec<Frame> = vec![
        RemoteFrame::new(ext, 5).unwrap().into(),
        RemoteFrame::new(std, 0).unwrap().into(),
        DataFrame::new(std, &[]).unwrap().into(),
        DataFrame::new(ext, &[1, 2, 3, 4, 5, 6, 7, 8])
            .unwrap()
            .into(),
    ];
    if adapters.fd {
        for len in [0, 8, 12, 48, 64] {
            let data: Vec<u8> = (1..=len).collect();
            let plain = FdFrame::new(ext, &data).unwrap();
            let fast = FdFrame::new(std, &data).unwrap().with_brs(true);
            frames.extend([plain.into(), fast.into()]);
        }
    }
    for frame in &frames {
        a.send(frame, LONG).unwrap();
        let msg = b.recv(LONG).unwrap().unwrap();
        assert_eq!(&msg.frame, frame);
        assert_eq!(msg.channel, Some(b.info().channel.as_str().into()));
        let now = Timestamp::now().as_nanos();
        assert!(now.abs_diff(msg.timestamp.as_nanos()) < 1_000_000_000);
    }
    assert_eq!(a.recv(Some(Duration::ZERO)).unwrap(), None);
    assert_eq!(a.state().unwrap(), BusState::Active);
}

pub fn listen_only(adapters: &Adapters) {
    let quiet = open(adapters.config().with_extra("state", "passive"));
    let quiet = match quiet {
        Ok(quiet) => quiet,
        // Rather than to disturb the bus.
        Err(e) => return assert_eq!(e.kind(), ErrorKind::Unsupported, "{e}"),
    };
    let capabilities = quiet.info().capabilities;
    assert!(capabilities.contains(Capabilities::LISTEN_ONLY));
    assert_eq!(adapters.setting("listen_only"), Some(1));
    let other = adapters.bus();
    assert_eq!(quiet.state().unwrap(), BusState::ListenOnly);
    let err = quiet.send(&frame(1), LONG).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Operation);
    other.send(&frame(2), LONG).unwrap();
    assert_eq!(quiet.recv(LONG).unwrap().unwrap().frame, frame(2));
}

pub fn full_queues(adapters: &Adapters) {
    let (a, b) = (adapters.bus(), adapters.bus());
    adapters.tx_full(3);
    a.send(&frame(1), LONG).unwrap();
    adapters.tx_full(1_000_000);
    let start = Instant::now();
    let err = a.send(&frame(1), SHORT).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Timeout, "{err}");
    assert!(start.elapsed() >= Duration::from_millis(90));
    adapters.tx_full(0);
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(1));

    if !adapters.kind.says_losses {
        return;
    }
    for _ in 0..=adapters.kind.queue_size {
        a.send(&frame(2), LONG).unwrap();
    }
    let mut lost = 0;
    for _ in 0..=adapters.kind.queue_size {
        match b.recv(LONG) {
            Ok(msg) => assert_eq!(msg.unwrap().frame, frame(2)),
            Err(e) => {
                assert!(e.message().contains("lost"), "{e}");
                lost += 1;
            }
        }
    }
    assert_eq!(lost, 1);
}

pub fn unplugging(adapters: &Adapters) {
    let Some(kind) = adapters.kind.unplugged else {
        return;
    };
    let bus = adapters.bus();
    std::thread::scope(|s| {
        let waiting = s.spawn(|| bus.recv(None));
        std::thread::sleep(Duration::from_millis(50));
        adapters.unplug();
        assert_eq!(waiting.join().unwrap().unwrap_err().kind(), kind);
    });
}

/// Whatever fails, nothing stays open, and a bus that works goes on.
pub fn opens_again(adapters: &Adapters) {
    let config = adapters.config();
    for _ in 0..3 {
        let bus = open(config.clone()).unwrap();
        let other = adapters.bus();
        other.send(&frame(1), LONG).unwrap();
        assert_eq!(bus.recv(LONG).unwrap().unwrap().frame, frame(1));
        bus.close().unwrap();
        drop(other);
        adapters.next.fetch_sub(1, Ordering::Relaxed);
        assert_eq!(adapters.setting("open").unwrap_or(0), 0);
    }
    let bus = adapters.bus();
    let bad = config.with_extra("state", "asleep");
    assert_eq!(refused(bad), ErrorKind::InvalidInput);
    bus.send(&frame(1), LONG).unwrap();
}

/// The tests for a [`Kind`]: `suite!(KIND)`, or `suite!(KIND, fd)` if it has CAN FD.
macro_rules! suite {
    ($kind:expr) => {
        mod classic {
            #[allow(unused_imports)]
            use super::*;

            suite::suite!(@ $kind, false);
        }
    };
    ($kind:expr, fd) => {
        suite::suite!($kind);

        mod fd {
            #[allow(unused_imports)]
            use super::*;

            suite::suite!(@ $kind, true);
        }
    };
    (@ $kind:expr, $fd:expr) => {
        canbus::conformance_tests!(suite::Adapters::new($kind, $fd));
        canbus::async_conformance_tests!(suite::Adapters::new($kind, $fd));

        suite::suite!(@ $kind, $fd, every_kind_of_frame, listen_only, full_queues, unplugging,
            opens_again);
    };
    (@ $kind:expr, $fd:expr, $($test:ident),*) => {
        $(
            #[test]
            fn $test() {
                suite::$test(&suite::Adapters::new($kind, $fd));
            }
        )*
    };
}
pub(crate) use suite;
