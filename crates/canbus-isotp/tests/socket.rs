//! On the virtual bus.
#![cfg(feature = "std")]

use std::thread;
use std::time::{Duration, Instant};

use canbus::virtual_bus::{VirtualBus, VirtualConfig};
use canbus::{Bus as _, BusState, DataFrame, ErrorKind, Id, Protocol, id};
use canbus_isotp::{Address, Config, Format, IsoTp, IsoTpError};

const MS: Duration = Duration::from_millis(1);

fn std_id(raw: u16) -> Id {
    id::standard(raw).unwrap()
}

fn open(channel: &str) -> VirtualBus {
    VirtualBus::open(VirtualConfig {
        protocol: Protocol::Fd,
        // They must not be taken for the other side's.
        receive_own_messages: true,
        ..VirtualConfig::new(channel)
    })
    .unwrap()
}

fn pair(channel: &str, config: &Config) -> (IsoTp<VirtualBus>, IsoTp<VirtualBus>) {
    let new = |tx, rx| {
        let address = Address::normal(std_id(tx), std_id(rx));
        IsoTp::new(open(channel), address, config.clone()).unwrap()
    };
    (new(1, 2), new(2, 1))
}

fn source(e: &canbus::Error) -> Option<&IsoTpError> {
    std::error::Error::source(e)?.downcast_ref()
}

#[test]
fn both_ways() {
    for format in [
        Format::Classic,
        Format::Fd {
            max_len: 64,
            brs: true,
        },
    ] {
        let config = Config {
            format,
            block_size: 8,
            max_receive_len: 100_000,
            ..Config::default()
        };
        let (mut a, mut b) = pair("isotp-both-ways", &config);
        let message: Vec<u8> = (0..=255).cycle().take(70_000).collect();
        let expected = message.clone();
        let echo = thread::spawn(move || {
            let message = b.recv(None).unwrap().unwrap();
            b.send(&message).unwrap();
        });
        a.send(&message).unwrap();
        assert_eq!(a.recv(Some(5000 * MS)).unwrap().unwrap(), expected);
        echo.join().unwrap();
    }
}

#[test]
fn messages_received_while_sending_are_kept() {
    let (mut a, mut b) = pair("isotp-duplex", &Config::default());
    let other = thread::spawn(move || {
        b.send(&[2; 500]).unwrap();
        b.recv(Some(5000 * MS)).unwrap().unwrap()
    });
    a.send(&[1; 500]).unwrap();
    assert_eq!(a.recv(Some(5000 * MS)).unwrap().unwrap(), [2; 500]);
    assert_eq!(other.join().unwrap(), [1; 500]);
}

#[test]
fn separation_time_is_kept() {
    let config = Config {
        separation_time: 10 * MS,
        ..Config::default()
    };
    let (mut a, mut b) = pair("isotp-separation", &config);
    let receiver = thread::spawn(move || b.recv(None).unwrap().unwrap());
    let start = Instant::now();
    a.send(&[0; 6 + 7 * 5]).unwrap();
    assert!(start.elapsed() >= 40 * MS);
    receiver.join().unwrap();
}

#[test]
fn timeouts() {
    let config = Config {
        flow_control_timeout: 50 * MS,
        consecutive_frame_timeout: 50 * MS,
        ..Config::default()
    };
    let (mut a, b) = pair("isotp-timeouts", &config);
    assert!(a.recv(Some(Duration::ZERO)).unwrap().is_none());
    assert!(a.recv(Some(20 * MS)).unwrap().is_none());

    let e = a.send(&[0; 20]).unwrap_err();
    assert_eq!(e.kind(), ErrorKind::Timeout);
    assert_eq!(source(&e), Some(&IsoTpError::FlowControlTimeout));

    let raw = |data: &[u8]| {
        let frame = DataFrame::new(std_id(2), data).unwrap().into();
        b.bus().send(&frame, None).unwrap();
    };
    raw(&[0x10, 9, 1, 2, 3, 4, 5, 6]);
    let e = a.recv(None).unwrap_err();
    assert_eq!(source(&e), Some(&IsoTpError::ConsecutiveFrameTimeout));

    // The rest came in time, though it is only read later.
    raw(&[0x10, 9, 1, 2, 3, 4, 5, 6]);
    assert!(a.recv(Some(Duration::ZERO)).unwrap().is_none());
    raw(&[0x21, 7, 8, 9]);
    thread::sleep(100 * MS);
    let message = a.recv(Some(Duration::ZERO)).unwrap().unwrap();
    assert_eq!(message, [1, 2, 3, 4, 5, 6, 7, 8, 9]);
}

#[test]
fn a_failing_bus() {
    let (mut a, mut b) = pair("isotp-failing", &Config::default());
    a.bus().set_state(BusState::ListenOnly).unwrap();
    assert_eq!(a.send(&[1]).unwrap_err().kind(), ErrorKind::Operation);
    a.bus().set_state(BusState::Active).unwrap();
    a.send(&[2]).unwrap();
    assert_eq!(b.recv(Some(Duration::ZERO)).unwrap().unwrap(), [2]);
}

#[test]
fn fd_needs_an_fd_bus() {
    let bus = VirtualBus::open(VirtualConfig::new("isotp-classic")).unwrap();
    let format = Format::Fd {
        max_len: 64,
        brs: false,
    };
    let config = Config {
        format,
        ..Config::default()
    };
    let e = IsoTp::new(bus, Address::normal(std_id(1), std_id(2)), config).unwrap_err();
    assert_eq!(e.kind(), ErrorKind::InvalidInput);
}
