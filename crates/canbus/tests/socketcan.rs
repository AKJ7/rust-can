//! `SocketCAN` against the real kernel.
//!
//! Every test makes `vcan` interfaces of its own, which needs `CAP_NET_ADMIN`. So these
//! tests do nothing unless `CANBUS_TEST_VCAN` is set, which `tools/test-vcan.sh` does
//! in a network namespace that needs no privileges.
#![cfg(all(target_os = "linux", feature = "socketcan"))]

use std::env;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::{AsyncHarness, block_on};
use canbus::socketcan::{SocketCanBus, SocketCanConfig};
use canbus::{
    AsyncBus as _, Bus, BusConfig, BusState, Capabilities, ControllerState, DataFrame, Direction,
    DynAsyncBus, ErrorClass, ErrorKind, FdConfig, FdFrame, Filter, Frame, Protocol, RemoteFrame,
    TimestampSource, id, open, open_async,
};
use socketcan::nl::Mtu;
use socketcan::{CanFdSocket, CanInterface, Socket as _};

const SECOND: Option<Duration> = Some(Duration::from_secs(1));

/// A `vcan` interface that exists as long as this does.
struct Vcan {
    name: String,
    interface: Option<CanInterface>,
}

impl Vcan {
    /// `None` if these tests are off.
    fn new(fd: bool) -> Option<Self> {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        if env::var_os("CANBUS_TEST_VCAN").is_none() {
            eprintln!("skipped: run tools/test-vcan.sh");
            return None;
        }
        let name = format!(
            "cb{}x{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        );
        let interface = CanInterface::create_vcan(&name, None)
            .expect("can't create a vcan interface: is the module loaded, and are you root?");
        interface
            .set_mtu(if fd { Mtu::Fd } else { Mtu::Standard })
            .unwrap();
        interface.bring_up().unwrap();
        Some(Self {
            name,
            interface: Some(interface),
        })
    }

    fn interface(&self) -> &CanInterface {
        self.interface.as_ref().unwrap()
    }

    fn config(&self) -> BusConfig {
        BusConfig::new("socketcan", &self.name)
    }

    fn bus(&self) -> Box<dyn Bus> {
        open(self.config()).unwrap()
    }

    fn delete(&mut self) {
        if let Some(interface) = self.interface.take() {
            interface.delete().map_err(|(_, e)| e).unwrap();
        }
    }
}

impl Drop for Vcan {
    fn drop(&mut self) {
        self.delete();
    }
}

/// Ends the test early if these tests are off.
macro_rules! vcan {
    ($fd:expr) => {
        match Vcan::new($fd) {
            Some(vcan) => vcan,
            None => return,
        }
    };
}

impl Harness for Vcan {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        open(BusConfig {
            receive_own_messages,
            ..self.config()
        })
        .unwrap()
    }
}

impl AsyncHarness for Vcan {
    async fn open(&self, receive_own_messages: bool) -> Box<dyn DynAsyncBus> {
        open_async(BusConfig {
            receive_own_messages,
            ..self.config()
        })
        .await
        .unwrap()
    }
}

mod fd {
    use super::*;

    canbus::conformance_tests!(vcan!(true));
    canbus::async_conformance_tests!(vcan!(true));
}

mod classic {
    use super::*;

    canbus::conformance_tests!(vcan!(false));
    canbus::async_conformance_tests!(vcan!(false));
}

fn frame(data: u8) -> Frame {
    DataFrame::new(id::standard(0x123).unwrap(), &[data])
        .unwrap()
        .into()
}

#[test]
fn remote_frames_and_fd_flags() {
    let vcan = vcan!(true);
    let (a, b) = (vcan.bus(), vcan.bus());
    for frame in [
        Frame::from(RemoteFrame::new(id::extended(5).unwrap(), 3).unwrap()),
        FdFrame::new(id::standard(5).unwrap(), &[1; 12])
            .unwrap()
            .with_esi(true)
            .into(),
    ] {
        a.send(&frame, SECOND).unwrap();
        assert_eq!(b.recv(SECOND).unwrap().unwrap().frame, frame);
    }
}

#[test]
fn info_comes_from_the_interface() {
    let vcan = vcan!(false);
    let bus = vcan.bus();
    assert_eq!(bus.info().protocol, Protocol::Classic);
    assert!(!bus.info().capabilities.contains(Capabilities::FD));
    assert_eq!(bus.info().bitrate, None);
    assert_eq!(bus.state().unwrap(), BusState::Active);

    let config = BusConfig {
        fd: Some(FdConfig::default()),
        ..vcan.config()
    };
    let err = open(config).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("MTU is 16"), "{err}");
}

/// A virtual interface has no bitrate, so there is nothing to disagree with.
#[test]
fn a_bitrate_on_a_virtual_interface_is_ignored() {
    let vcan = vcan!(false);
    let config = BusConfig {
        bitrate: Some(500_000),
        ..vcan.config()
    };
    assert_eq!(open(config).unwrap().info().bitrate, None);
}

#[test]
fn messages_carry_channel_and_kernel_time() {
    let vcan = vcan!(false);
    let (a, b) = (vcan.bus(), vcan.bus());
    let before = canbus::Timestamp::now().as_nanos();
    a.send(&frame(1), SECOND).unwrap();
    let msg = b.recv(SECOND).unwrap().unwrap();
    assert_eq!(msg.channel.unwrap().to_string(), vcan.name);
    assert_eq!(msg.timestamp.source(), TimestampSource::Driver);
    let after = canbus::Timestamp::now().as_nanos();
    assert!((before..=after).contains(&msg.timestamp.as_nanos()));
}

/// Another socket's frame is received, even from the same program.
#[test]
fn only_this_buss_frames_are_own() {
    let vcan = vcan!(false);
    let (a, b) = (Harness::open(&vcan, true), vcan.bus());
    a.send(&frame(1), SECOND).unwrap();
    b.send(&frame(2), SECOND).unwrap();
    let got: Vec<_> = (0..2)
        .map(|_| a.recv(SECOND).unwrap().unwrap())
        .map(|m| (m.frame, m.direction))
        .collect();
    assert_eq!(got, [(frame(1), Direction::Tx), (frame(2), Direction::Rx)]);
}

#[test]
fn loopback_can_be_turned_off() {
    let vcan = vcan!(false);
    let quiet = open(vcan.config().with_extra("local_loopback", false)).unwrap();
    let b = vcan.bus();
    quiet.send(&frame(1), SECOND).unwrap();
    assert!(b.recv(Some(Duration::from_millis(100))).unwrap().is_none());
}

/// More filters than the kernel takes still work, and so do ones that match nothing.
#[test]
fn unusual_filters() {
    let vcan = vcan!(false);
    let (a, b) = (vcan.bus(), vcan.bus());
    let none = Some(Duration::from_millis(50));

    let mut many: Vec<Filter> = (0..600).map(|i| Filter::extended(i, 0x1FFF_FFFF)).collect();
    b.set_filters(&many).unwrap();
    a.send(&frame(1), SECOND).unwrap();
    assert!(b.recv(none).unwrap().is_none());
    many.push(Filter::standard(0x123, 0x7FF));
    b.set_filters(&many).unwrap();
    a.send(&frame(2), SECOND).unwrap();
    assert_eq!(b.recv(SECOND).unwrap().unwrap().frame, frame(2));

    // No identifier has this bit.
    b.set_filters(&[Filter::any(0x2000_0000, 0x2000_0000)])
        .unwrap();
    a.send(&frame(3), SECOND).unwrap();
    assert!(b.recv(none).unwrap().is_none());

    // Frames that were waiting when the filters changed are filtered too.
    b.set_filters(&[]).unwrap();
    a.send(&frame(4), SECOND).unwrap();
    b.set_filters(&[Filter::standard(0x7FF, 0x7FF)]).unwrap();
    assert!(b.recv(none).unwrap().is_none());
}

/// Sends an error message as a driver would. The kernel lets programs do this.
fn inject(vcan: &Vcan, class: u32, data: [u8; 8]) {
    let mut bytes = [0u8; 16];
    bytes[..4].copy_from_slice(&(class | 0x2000_0000).to_ne_bytes());
    bytes[4] = 8;
    bytes[8..].copy_from_slice(&data);
    let socket = CanFdSocket::open(&vcan.name).unwrap();
    assert_eq!(socket.as_raw_socket().send(&bytes).unwrap(), 16);
}

#[test]
fn error_frames() {
    let vcan = vcan!(false);
    let bus = vcan.bus();
    let deaf = open(vcan.config().with_extra("ignore_rx_error_frames", true)).unwrap();
    // Filters don't apply to them.
    bus.set_filters(&[Filter::standard(1, 0x7FF)]).unwrap();
    inject(&vcan, 0x204, [0, 0x20, 0, 0, 0, 0, 130, 7]);
    let Frame::Error(e) = bus.recv(SECOND).unwrap().unwrap().frame else {
        panic!("not an error frame");
    };
    assert_eq!(e.class, ErrorClass::CONTROLLER);
    assert_eq!(e.controller_state, Some(ControllerState::Passive));
    assert_eq!((e.tx_error_count, e.rx_error_count), (Some(130), Some(7)));
    assert!(
        deaf.recv(Some(Duration::from_millis(50)))
            .unwrap()
            .is_none()
    );
}

#[test]
fn an_interface_that_is_down() {
    let vcan = vcan!(false);
    let bus = vcan.bus();
    vcan.interface().bring_down().unwrap();
    let err = bus.recv(SECOND).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Operation);
    assert_eq!(
        bus.send(&frame(1), SECOND).unwrap_err().kind(),
        ErrorKind::Operation
    );
    let err = open(vcan.config()).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("ip link set"), "{err}");

    // Coming back up is enough.
    vcan.interface().bring_up().unwrap();
    let other = vcan.bus();
    other.send(&frame(2), SECOND).unwrap();
    assert_eq!(bus.recv(SECOND).unwrap().unwrap().frame, frame(2));
}

/// Receives until the bus reports that it is closed.
fn until_closed(mut recv: impl FnMut() -> canbus::Result<Option<canbus::Message>>) {
    let deadline = Instant::now() + Duration::from_secs(2);
    while recv().err().map(|e| e.kind()) != Some(ErrorKind::Closed) {
        assert!(Instant::now() < deadline, "the bus never closed");
    }
}

/// As when a USB adapter is unplugged.
#[test]
fn an_interface_that_disappears() {
    let mut vcan = vcan!(false);
    let bus = SocketCanBus::open(&SocketCanConfig::new(&vcan.name)).unwrap();
    std::thread::scope(|s| {
        // Also wakes a receiver that waits forever.
        let waiting = s.spawn(|| until_closed(|| bus.recv(None)));
        std::thread::sleep(Duration::from_millis(50));
        vcan.delete();
        waiting.join().unwrap();
    });
    // The kernel says so only once, but the bus stays closed.
    let closed = Some(ErrorKind::Closed);
    assert_eq!(bus.recv(SECOND).err().map(|e| e.kind()), closed);
    let sent = bus.send(&frame(1), SECOND);
    assert_eq!(sent.err().map(|e| e.kind()), closed);
    assert_eq!(bus.state().err().map(|e| e.kind()), closed);
}

#[test]
fn an_interface_that_disappears_while_awaited() {
    let mut vcan = vcan!(false);
    block_on(async {
        let bus = open_async(vcan.config()).await.unwrap();
        let waiting =
            async { while bus.recv().await.err().map(|e| e.kind()) != Some(ErrorKind::Closed) {} };
        let delete = async {
            tokio::time::sleep(Duration::from_millis(50)).await;
            vcan.delete();
        };
        let both = async { tokio::join!(waiting, delete) };
        tokio::time::timeout(Duration::from_secs(2), both)
            .await
            .expect("the bus never closed");
    });
}

/// `lo` is a network interface, but not a CAN one.
#[test]
fn other_networks_are_refused() {
    let _on = vcan!(false);
    let err = open(BusConfig::new("socketcan", "lo")).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
}
