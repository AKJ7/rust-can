//! `SocketCAN` against the real kernel.
//!
//! Every test makes `vcan` interfaces of its own, which needs `CAP_NET_ADMIN`. So these
//! tests do nothing unless `CANBUS_TEST_VCAN` is set, which `tools/test-vcan.sh` does
//! in a network namespace that needs no privileges.
#![cfg(all(target_os = "linux", feature = "socketcan"))]

use std::env;
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::{AsyncHarness, block_on};
use canbus::socketcan::{SocketCanBus, SocketCanConfig};
use canbus::{
    AsyncBus as _, Bus, BusConfig, BusState, Capabilities, ControllerState, DataFrame, Direction,
    DynAsyncBus, ErrorClass, ErrorKind, FdConfig, FdFrame, Filter, Frame, Periodic, Protocol,
    RemoteFrame, TimestampSource, XlFrame, id, open, open_async,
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
        Self::with_mtu(if fd { Mtu::Fd } else { Mtu::Standard })
    }

    fn with_mtu(mtu: Mtu) -> Option<Self> {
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
        interface.set_mtu(mtu).unwrap();
        interface.bring_up().unwrap();
        Some(Self {
            name,
            interface: Some(interface),
        })
    }

    /// One for CAN XL. The `socketcan` crate doesn't have its MTU.
    fn xl() -> Option<Self> {
        let vcan = Self::new(true)?;
        vcan.interface().bring_down().unwrap();
        let set = Command::new("ip")
            .args(["link", "set", &vcan.name, "mtu", "2060", "up"])
            .status()
            .expect("needs iproute2's ip");
        // Before Linux 6.2.
        if !set.success() {
            eprintln!("skipped: this kernel has no CAN XL");
            return None;
        }
        Some(vcan)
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

macro_rules! vcan_xl {
    () => {
        match Vcan::xl() {
            Some(vcan) => vcan,
            None => return,
        }
    };
}

impl Harness for Vcan {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        open(
            self.config()
                .with_receive_own_messages(receive_own_messages),
        )
        .unwrap()
    }
}

impl AsyncHarness for Vcan {
    async fn open(&self, receive_own_messages: bool) -> Box<dyn DynAsyncBus> {
        open_async(
            self.config()
                .with_receive_own_messages(receive_own_messages),
        )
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

mod xl {
    use super::*;

    canbus::conformance_tests!(vcan_xl!());
    canbus::async_conformance_tests!(vcan_xl!());
}

fn xl_frame(vcid: u8, len: usize) -> Frame {
    XlFrame::new(0x123, &vec![0xA5; len])
        .unwrap()
        .with_vcid(vcid)
        .with_sdt(6)
        .with_af(0x1234_5678)
        .with_sec(true)
        .into()
}

#[test]
fn xl_frames() {
    let vcan = vcan_xl!();
    let config = vcan.config().with_extra("xl", true);
    let bus = open(config.clone()).unwrap();
    let echo = config.with_receive_own_messages(true);
    let echo = open(echo).unwrap();
    assert_eq!(bus.info().protocol, Protocol::Xl);
    assert!(bus.info().capabilities.contains(Capabilities::XL));
    // Of any virtual network, and of lengths that other frames have too.
    for frame in [
        xl_frame(0, 1),
        xl_frame(0xFF, 4),
        xl_frame(7, 60),
        xl_frame(7, 2048),
        FdFrame::new(id::standard(5).unwrap(), &[1; 12])
            .unwrap()
            .into(),
        frame(1),
    ] {
        echo.send(&frame, SECOND).unwrap();
        for (bus, direction) in [(&bus, Direction::Rx), (&echo, Direction::Tx)] {
            let msg = bus.recv(SECOND).unwrap().unwrap();
            assert_eq!((msg.frame, msg.direction), (frame.clone(), direction));
        }
    }

    // Filters look at the priority alone, and each frame comes only once.
    for filter in [
        Filter::standard(0x123, 0x7FF),
        Filter::any(0x123, 0x7FF),
        Filter::any(0x123, 0x1FFF_FFFF),
    ] {
        bus.set_filters(&[filter]).unwrap();
        for frame in [xl_frame(0, 1), xl_frame(9, 1), frame(1)] {
            echo.send(&frame, SECOND).unwrap();
            assert_eq!(
                bus.recv(SECOND).unwrap().unwrap().frame,
                frame,
                "{filter:?}"
            );
        }
        assert!(bus.recv(Some(Duration::ZERO)).unwrap().is_none());
    }
    bus.set_filters(&[Filter::extended(0x123, 0x7FF)]).unwrap();
    echo.send(&xl_frame(0, 1), SECOND).unwrap();
    assert!(bus.recv(Some(Duration::from_millis(20))).unwrap().is_none());
}

#[test]
fn xl_frames_repeat_without_the_kernels_help() {
    let vcan = vcan_xl!();
    let (a, b): (Arc<dyn Bus>, _) = (vcan.bus().into(), vcan.bus());
    let task = Periodic::start(&a, &[xl_frame(3, 100)], Duration::from_millis(5))
        .spawn()
        .unwrap();
    for _ in 0..3 {
        assert_eq!(b.recv(SECOND).unwrap().unwrap().frame, xl_frame(3, 100));
    }
    task.stop().unwrap();
}

#[test]
fn xl_needs_an_interface_with_it() {
    let vcan = vcan!(true);
    let err = open(vcan.config().with_extra("xl", true)).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    let err = vcan.bus().send(&xl_frame(0, 1), SECOND).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
}

/// With can-utils, if a version is installed that has CAN XL.
#[test]
fn xl_frames_of_can_utils() {
    let vcan = vcan_xl!();
    let bus = vcan.bus();
    let sent = Command::new("cansend")
        .args([&vcan.name, "45123#81:06:12345678#11223344"])
        .stderr(Stdio::null())
        .status();
    if !sent.is_ok_and(|s| s.success()) {
        eprintln!("skipped: no cansend with CAN XL");
        return;
    }
    let expected = XlFrame::new(0x123, &[0x11, 0x22, 0x33, 0x44])
        .unwrap()
        .with_vcid(0x45)
        .with_sdt(6)
        .with_af(0x1234_5678)
        .with_sec(true);
    let Frame::Xl(got) = bus.recv(SECOND).unwrap().unwrap().frame else {
        panic!("not CAN XL");
    };
    // Versions differ in whether they pass the VCID on.
    assert_eq!(got.clone().with_vcid(0x45), expected);
    assert!(matches!(got.vcid(), 0 | 0x45));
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

    let config = vcan.config().with_fd(FdConfig::default());
    let err = open(config).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("MTU is 16"), "{err}");
}

/// A virtual interface has no bitrate, so there is nothing to disagree with.
#[test]
fn a_bitrate_on_a_virtual_interface_is_ignored() {
    let vcan = vcan!(false);
    let config = vcan.config().with_bitrate(500_000);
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

/// The kernel sends periodic frames, at the right times and as often as asked.
#[test]
fn the_broadcast_manager_sends_periodically() {
    let vcan = vcan!(true);
    let (a, b): (Arc<dyn Bus>, _) = (vcan.bus().into(), vcan.bus());
    assert!(a.info().capabilities.contains(Capabilities::PERIODIC));
    let period = Duration::from_millis(10);
    let fd = |n: u8| -> Frame {
        FdFrame::new(id::extended(0x123).unwrap(), &[n; 64])
            .unwrap()
            .with_brs(true)
            .into()
    };
    let task = Periodic::start(&a, &[fd(1), fd(2)], period)
        .duration(Duration::from_millis(95))
        .spawn()
        .unwrap();
    assert!(task.is_on_adapter());
    assert!(task.is_running());
    assert_eq!(task.stats(), None);
    let mut times = Vec::new();
    while let Some(msg) = b.recv(Some(Duration::from_millis(100))).unwrap() {
        let n = if times.len() % 2 == 0 { 1 } else { 2 };
        assert_eq!((msg.frame, msg.direction), (fd(n), Direction::Rx));
        times.push(msg.timestamp.as_nanos());
    }
    assert_eq!(times.len(), 10);
    let mean = (times[9] - times[0]) / 9;
    assert!(mean.abs_diff(10_000_000) < 1_000_000, "{mean} ns");
    assert!(!task.is_running());
    assert_eq!(
        task.update(&[fd(1), fd(2)]).unwrap_err().kind(),
        ErrorKind::Closed
    );
    task.stop().unwrap();
}

/// What the broadcast manager can't do, a thread does.
#[test]
fn some_periodic_tasks_need_a_thread() {
    let vcan = vcan!(true);
    let (a, b): (Arc<dyn Bus>, _) = (vcan.bus().into(), vcan.bus());
    let period = Duration::from_millis(5);
    let fd = FdFrame::new(id::standard(1).unwrap(), &[]).unwrap().into();
    let mixed = Periodic::start(&a, &[frame(1), fd], period)
        .spawn()
        .unwrap();
    assert!(!mixed.is_on_adapter());
    drop(mixed);
    let modified = Periodic::start(&a, &[frame(1)], period).modifier(|_| {});
    assert!(!modified.spawn().unwrap().is_on_adapter());

    let mut config = SocketCanConfig::new(&vcan.name);
    config.local_loopback = false;
    let silent = SocketCanBus::open(&config).unwrap();
    assert!(!silent.info().capabilities.contains(Capabilities::PERIODIC));
    let silent: Arc<dyn Bus> = Arc::new(silent);
    while b.recv(Some(Duration::from_millis(20))).unwrap().is_some() {}
    let task = Periodic::start(&silent, &[frame(1)], period)
        .spawn()
        .unwrap();
    assert!(!task.is_on_adapter());
    assert!(b.recv(Some(Duration::from_millis(50))).unwrap().is_none());
}

/// Frames from the broadcast manager count as the bus's own, also while they change.
#[test]
fn periodic_frames_are_own_messages() {
    let vcan = vcan!(false);
    let a: Arc<dyn Bus> = vcan.bus().into();
    let echo: Arc<dyn Bus> = open(vcan.config().with_receive_own_messages(true))
        .unwrap()
        .into();
    let period = Duration::from_millis(1);
    let task = Periodic::start(&a, &[frame(0)], period).spawn().unwrap();
    for n in 1..100 {
        std::thread::sleep(Duration::from_micros(1500));
        task.update(&[frame(n)]).unwrap();
    }
    task.stop().unwrap();
    assert!(a.recv(Some(Duration::from_millis(20))).unwrap().is_none());
    // The other bus is another node, for which they are not own.
    let msg = echo.recv(SECOND).unwrap().unwrap();
    assert_eq!(msg.direction, Direction::Rx);
    while echo.recv(Some(Duration::ZERO)).unwrap().is_some() {}

    let _task = Periodic::start(&echo, &[frame(200)], period)
        .spawn()
        .unwrap();
    let msg = echo.recv(SECOND).unwrap().unwrap();
    assert_eq!((msg.frame, msg.direction), (frame(200), Direction::Tx));
}

#[test]
fn closing_the_bus_ends_its_periodic_tasks() {
    let mut vcan = vcan!(false);
    let (a, b): (Arc<dyn Bus>, _) = (vcan.bus().into(), vcan.bus());
    let period = Duration::from_millis(2);
    let task = Periodic::start(&a, &[frame(1)], period).spawn().unwrap();
    b.recv(SECOND).unwrap().unwrap();
    drop(a);
    assert!(!task.is_running());
    while b.recv(Some(Duration::ZERO)).unwrap().is_some() {}
    assert!(b.recv(Some(Duration::from_millis(30))).unwrap().is_none());
    task.stop().unwrap();

    // Without its interface, a task can still be stopped.
    let c: Arc<dyn Bus> = vcan.bus().into();
    let task = Periodic::start(&c, &[frame(1)], period).spawn().unwrap();
    vcan.delete();
    task.stop().unwrap();
}

/// A full socket reports exactly the frames that are missing, also before the next one arrives.
#[test]
fn dropped_frames_are_counted() {
    let vcan = vcan!(false);
    let (from, small) = (
        vcan.bus(),
        open(vcan.config().with_extra("receive_buffer", 20_000)).unwrap(),
    );
    assert_eq!(small.stats().unwrap().rx_dropped, Some(0));
    let mut total = 0;
    for round in 1..=2_u64 {
        let count = 1000_u16;
        for i in 0..count {
            let frame = DataFrame::new(id::standard(1).unwrap(), &i.to_le_bytes()).unwrap();
            from.send(&frame.into(), SECOND).unwrap();
        }
        let dropped = small.stats().unwrap().rx_dropped.unwrap();
        let mut messages = Vec::new();
        let received = small
            .recv_batch(&mut messages, 5000, Some(Duration::ZERO))
            .unwrap();
        assert!(received > 0 && received < usize::from(count), "{received}");
        total += received as u64;
        assert_eq!(total + dropped, round * u64::from(count));
        assert_eq!(small.stats().unwrap().rx_dropped, Some(dropped));
        // Those that are there are the first.
        for (i, msg) in messages.iter().enumerate() {
            assert_eq!(msg.frame.data(), u16::try_from(i).unwrap().to_le_bytes());
        }
    }
}

#[test]
fn a_batch_has_what_single_messages_have() {
    let vcan = vcan!(true);
    let own = |bus: BusConfig| open(bus.with_receive_own_messages(true)).unwrap();
    let (bus, other) = (own(vcan.config()), vcan.bus());
    let frames: Vec<Frame> = (0..200_u8)
        .map(|i| {
            let id = id::extended(i.into()).unwrap();
            if i % 2 == 0 {
                DataFrame::new(id, &[i; 8]).unwrap().into()
            } else {
                FdFrame::new(id, &[i; 64]).unwrap().with_brs(true).into()
            }
        })
        .collect();
    for (i, frame) in frames.iter().enumerate() {
        let sender = if i % 3 == 0 { &bus } else { &other };
        sender.send(frame, SECOND).unwrap();
    }
    let mut messages = Vec::new();
    // More than one system call receives.
    assert_eq!(bus.recv_batch(&mut messages, 150, SECOND).unwrap(), 150);
    assert_eq!(bus.recv_batch(&mut messages, 150, SECOND).unwrap(), 50);
    for (i, (msg, frame)) in messages.iter().zip(&frames).enumerate() {
        assert_eq!(&msg.frame, frame);
        let own = if i % 3 == 0 {
            Direction::Tx
        } else {
            Direction::Rx
        };
        assert_eq!(msg.direction, own);
        assert_eq!(msg.timestamp.source(), TimestampSource::Driver);
    }
    assert!(messages.is_sorted_by_key(|m| m.timestamp));
}
