//! On the virtual bus.
#![cfg(feature = "std")]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use canbus::virtual_bus::{VirtualBus, VirtualConfig};
use canbus::{Bus, BusState, DataFrame, ErrorKind, id};
use canbus_j1939::{Config, J1939, J1939Error, J1939Message, Name, Pgn};

const MS: Duration = Duration::from_millis(1);
const SECOND: Option<Duration> = Some(Duration::from_secs(1));

fn bus(channel: &str) -> Arc<dyn Bus> {
    let config = VirtualConfig {
        // They must not be taken for another node's.
        receive_own_messages: true,
        ..VirtualConfig::new(channel)
    };
    Arc::new(VirtualBus::open(config).unwrap())
}

fn open(channel: &str, name: u64, address: u8) -> canbus::Result<J1939> {
    let config = Config {
        address: Some(address),
        broadcast_interval: MS,
        ..Config::default()
    };
    J1939::open(bus(channel), Name::from_raw(name), config)
}

fn pgn(raw: u32) -> Pgn {
    Pgn::new(raw).unwrap()
}

fn source(e: &canbus::Error) -> Option<&J1939Error> {
    std::error::Error::source(e)?.downcast_ref()
}

#[test]
fn messages_of_every_size() {
    let a = open("j1939-sizes", 1, 1).unwrap();
    let b = open("j1939-sizes", 2, 2).unwrap();
    for len in [0, 8, 9, 100, 1785] {
        for destination in [None, Some(2)] {
            let mut message = J1939Message::new(pgn(0xEF00), vec![7; len]);
            message.destination = destination;
            a.send(&message).unwrap();
            let received = b.recv(SECOND).unwrap().unwrap();
            assert_eq!((received.source, received.destination), (1, destination));
            assert_eq!(received.data, message.data);
        }
    }
    assert!(b.recv(Some(Duration::ZERO)).unwrap().is_none());
    assert_eq!(b.stats(), canbus_j1939::Stats::default());
}

#[test]
fn several_threads() {
    let a = open("j1939-threads", 1, 1).unwrap();
    let b = open("j1939-threads", 2, 2).unwrap();
    thread::scope(|scope| {
        for (from, to) in [(&a, 2), (&b, 1)] {
            for n in 0..4 {
                scope.spawn(move || {
                    let message = J1939Message::new(pgn(0xEF00), vec![n; 500]);
                    from.send(&message.with_destination(to)).unwrap();
                });
            }
        }
    });
    for node in [a, b] {
        let mut received: Vec<u8> = (0..4)
            .map(|_| node.recv(SECOND).unwrap().unwrap().data[499])
            .collect();
        received.sort_unstable();
        assert_eq!(received, [0, 1, 2, 3]);
    }
}

#[test]
fn addresses() {
    let a = open("j1939-addresses", 1, 1).unwrap();
    let e = open("j1939-addresses", 2, 1).unwrap_err();
    assert_eq!(e.kind(), ErrorKind::Operation);
    assert_eq!(source(&e), Some(&J1939Error::NoAddress));

    let capable = open("j1939-addresses", 1 << 63, 1).unwrap();
    assert_eq!(capable.address(), Some(128));
    assert_eq!(a.others(), [(128, Name::from_raw(1 << 63))]);
    capable.claim(7).unwrap();
    assert_eq!(capable.address(), Some(7));

    let late = open("j1939-addresses", 3, 3).unwrap();
    assert_eq!(late.others(), []);
    late.request(Pgn::ADDRESS_CLAIMED, None).unwrap();
    thread::sleep(100 * MS);
    assert_eq!(
        late.others(),
        [(1, Name::from_raw(1)), (7, Name::from_raw(1 << 63))]
    );
}

#[test]
fn listening_without_an_address() {
    let listener =
        J1939::open(bus("j1939-listening"), Name::from_raw(1), Config::default()).unwrap();
    let a = open("j1939-listening", 2, 2).unwrap();
    let message = J1939Message::new(pgn(0xFEEC), [7; 20]);
    a.send(&message).unwrap();
    let received = listener.recv(SECOND).unwrap().unwrap();
    assert_eq!(received.data, message.data);
    let e = listener.send(&message).unwrap_err();
    assert_eq!(source(&e), Some(&J1939Error::NoAddress));
}

/// There is always a frame before the time a node waits for one runs out.
#[test]
fn a_busy_bus() {
    let stop = AtomicBool::new(false);
    thread::scope(|scope| {
        scope.spawn(|| {
            let bus = bus("j1939-busy");
            let id = id::extended(0x0CF0_0400).unwrap();
            let frame = DataFrame::new(id, &[0; 8]).unwrap().into();
            // Also ends if the test fails.
            let end = Instant::now() + Duration::from_secs(10);
            while !stop.load(Ordering::Relaxed) && Instant::now() < end {
                bus.send(&frame, None).unwrap();
                thread::sleep(MS);
            }
        });
        let start = Instant::now();
        let node = open("j1939-busy", 1, 1).unwrap();
        assert!(start.elapsed() < 2000 * MS);
        let message = J1939Message::new(pgn(0xEF00), [0; 9]).with_destination(9);
        let e = node.send(&message).unwrap_err();
        assert_eq!(e.kind(), ErrorKind::Timeout);
        assert!(start.elapsed() < 5000 * MS);
        stop.store(true, Ordering::Relaxed);
    });
}

#[test]
fn a_failing_bus() {
    let bus = bus("j1939-failing");
    let open = || {
        let config = Config {
            address: Some(1),
            ..Config::default()
        };
        J1939::open(Arc::clone(&bus), Name::from_raw(1), config)
    };
    bus.set_state(BusState::ListenOnly).unwrap();
    assert_eq!(open().unwrap_err().kind(), ErrorKind::Operation);
    bus.set_state(BusState::Active).unwrap();
    let node = open().unwrap();

    bus.set_state(BusState::ListenOnly).unwrap();
    for len in [1, 20] {
        let message = J1939Message::new(pgn(0xEF00), vec![0; len]).with_destination(2);
        assert_eq!(
            node.send(&message).unwrap_err().kind(),
            ErrorKind::Operation
        );
    }
    bus.set_state(BusState::Active).unwrap();
    node.send(&J1939Message::new(pgn(0xEF00), [0])).unwrap();
}
