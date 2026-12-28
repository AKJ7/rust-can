//! Buses over UDP multicast, among themselves and with python-can.
#![cfg(feature = "udp_multicast")]

use std::env;
use std::io::{self, BufRead as _, BufReader};
use std::net::{Ipv4Addr, UdpSocket};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU16, Ordering};
use std::time::Duration;

use canbus::conformance::Harness;
use canbus::{
    Bus, BusConfig, DataFrame, Direction, FdConfig, FdFrame, Frame, RemoteFrame, id, open,
};

const LONG: Option<Duration> = Some(Duration::from_secs(5));
const SHORT: Option<Duration> = Some(Duration::from_millis(200));

/// A port of its own, so that tests that run at the same time don't hear each other.
struct Group {
    address: &'static str,
    port: u16,
    fd: bool,
}

impl Group {
    fn new(address: &'static str, fd: bool) -> Self {
        static NEXT: AtomicU16 = AtomicU16::new(0);
        let start = 20_000 + u16::try_from(std::process::id() % 10_000).unwrap();
        let port = start + NEXT.fetch_add(1, Ordering::Relaxed);
        Self { address, port, fd }
    }

    fn config(&self) -> BusConfig {
        BusConfig {
            fd: self.fd.then(FdConfig::default),
            ..BusConfig::new("udp_multicast", self.address)
        }
        .with_extra("port", u32::from(self.port))
    }
}

const GROUP: &str = "239.74.163.2";

impl Harness for Group {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let config = BusConfig {
            receive_own_messages,
            ..self.config()
        };
        open(config).unwrap()
    }
}

/// Whether a message to a group comes back, without this crate's code. python-can's tests
/// ask the same.
fn has_multicast() -> io::Result<bool> {
    let group = Ipv4Addr::new(239, 74, 163, 2);
    let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))?;
    socket.set_read_timeout(SHORT)?;
    socket.join_multicast_v4(&group, &Ipv4Addr::UNSPECIFIED)?;
    socket.send_to(b"probe", (group, socket.local_addr()?.port()))?;
    let mut buffer = [0; 16];
    let len = socket.recv(&mut buffer)?;
    Ok(&buffer[..len] == b"probe")
}

/// Ends the test early on a Mac without multicast, as GitHub's are. Elsewhere it has to work.
macro_rules! group {
    ($fd:expr) => {{
        if cfg!(target_os = "macos") && !has_multicast().unwrap_or(false) {
            eprintln!("skipped: this Mac has no multicast");
            return;
        }
        Group::new(GROUP, $fd)
    }};
}

canbus::conformance_tests!(group!(false));

mod fd {
    use super::*;
    canbus::conformance_tests!(group!(true));
}

fn frames() -> [Frame; 4] {
    let (standard, extended) = (
        id::standard(0x123).unwrap(),
        id::extended(0x1234_5678).unwrap(),
    );
    [
        DataFrame::new(standard, &[1, 2, 3]).unwrap().into(),
        DataFrame::new(extended, &[]).unwrap().into(),
        RemoteFrame::new(standard, 5).unwrap().into(),
        FdFrame::new(extended, &[7; 24])
            .unwrap()
            .with_brs(true)
            .into(),
    ]
}

/// Groups are apart from each other, even on the same port, and so are classic buses from
/// CAN FD frames.
#[test]
fn what_doesnt_arrive() {
    let group = group!(true);
    let other = Group {
        address: "239.74.163.3",
        ..group
    };
    let sender = open(group.config()).unwrap();
    let elsewhere = open(other.config()).unwrap();
    let classic = Group { fd: false, ..group };
    let classic = open(classic.config()).unwrap();
    for frame in frames() {
        sender.send(&frame, LONG).unwrap();
    }
    for want in &frames()[..3] {
        assert_eq!(classic.recv(LONG).unwrap().unwrap().frame, *want);
    }
    assert!(classic.recv(SHORT).unwrap().is_none());
    if cfg!(unix) {
        assert!(elsewhere.recv(SHORT).unwrap().is_none());
    }
}

/// python-can sends back what it gets, after all of it, as it hears itself too. Runs if `CANBUS_TEST_PYTHON` is a
/// Python that has python-can and msgpack.
#[test]
fn python_can() {
    const SCRIPT: &str = "
import sys, can
bus = can.Bus(interface='udp_multicast', channel=sys.argv[1], port=int(sys.argv[2]), fd=True)
print('ready', flush=True)
for msg in [bus.recv(10) for _ in range(int(sys.argv[3]))]:
    bus.send(msg)
bus.shutdown()
";
    let Some(python) = env::var_os("CANBUS_TEST_PYTHON") else {
        eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
        return;
    };
    let group = group!(true);
    let bus = open(group.config()).unwrap();
    let mut child = Command::new(python)
        .args(["-c", SCRIPT, GROUP, &group.port.to_string(), "4"])
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut lines = BufReader::new(child.stdout.take().unwrap()).lines();
    assert_eq!(lines.next().unwrap().unwrap(), "ready");
    for frame in frames() {
        bus.send(&frame, LONG).unwrap();
    }
    for frame in frames() {
        let msg = bus.recv(LONG).unwrap().expect("python-can didn't answer");
        assert_eq!(msg.frame, frame);
        assert_eq!(msg.direction, Direction::Rx);
    }
    assert!(child.wait().unwrap().success());
}
