//! Real adapters on one cable: each sends to every other.
//!
//! Set `CANBUS_TEST_RIG` to the buses, in the text form of `BusConfig` and separated by
//! spaces, all at the same bitrates:
//!
//! ```sh
//! CANBUS_TEST_RIG="socketcan:can0@500k socketcan:can1@500k" cargo test --test rig
//! ```
//!
//! With `CANBUS_TEST_RIG_BACKEND=socketcan`, the buses with that interface also run the
//! conformance suite. It needs at least two of them, and closing one needs three.

use std::env;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};
use std::time::Duration;

use canbus::conformance::Harness;
use canbus::{Bus, BusConfig, DataFrame, FdFrame, Frame, Protocol, id, open};

const TIMEOUT: Option<Duration> = Some(Duration::from_secs(1));

/// There is only one cable, and the tests run at the same time otherwise.
static CABLE: Mutex<()> = Mutex::new(());

/// What `sender` sends: an identifier of its own, in each format and protocol.
fn frames(sender: u8, fd: bool) -> Vec<Frame> {
    let (std, ext) = (
        id::standard(0x100 + u16::from(sender)).unwrap(),
        id::extended(0x1_0000 + u32::from(sender)).unwrap(),
    );
    let mut frames: Vec<Frame> = (0..50u8)
        .flat_map(|i| {
            let data = [sender, i, 0x55, 0xAA, 0, 0xFF, 0, 0xFF];
            let short = DataFrame::new(ext, &data[..usize::from(i % 9)]).unwrap();
            [DataFrame::new(std, &data).unwrap().into(), short.into()]
        })
        .collect();
    if fd {
        frames.extend((0..50u8).map(|i| {
            let frame = FdFrame::new(ext, &[i; 64]).unwrap();
            Frame::from(frame.with_brs(i % 2 == 0))
        }));
    }
    frames
}

#[test]
fn every_adapter_hears_every_other() {
    let Ok(rig) = env::var("CANBUS_TEST_RIG") else {
        eprintln!("skipped: CANBUS_TEST_RIG is not set");
        return;
    };
    let _alone = CABLE.lock().unwrap_or_else(PoisonError::into_inner);
    let buses: Vec<(&str, Box<dyn Bus>)> = rig
        .split_whitespace()
        .map(|text| (text, open(text.parse().unwrap()).unwrap()))
        .collect();
    assert!(buses.len() > 1, "a rig needs at least two adapters");
    let fd = buses.iter().all(|(_, b)| b.info().protocol >= Protocol::Fd);

    for (i, (sender_name, sender)) in buses.iter().enumerate() {
        for frame in frames(u8::try_from(i).unwrap(), fd) {
            sender
                .send(&frame, TIMEOUT)
                .unwrap_or_else(|e| panic!("{sender_name} can't send: {e}"));
            for (j, (name, bus)) in buses.iter().enumerate() {
                if i == j {
                    continue;
                }
                let got = bus
                    .recv(TIMEOUT)
                    .unwrap_or_else(|e| panic!("{name} can't receive: {e}"))
                    .unwrap_or_else(|| panic!("{name} missed a frame of {sender_name}"));
                assert_eq!(got.frame, frame, "from {sender_name} to {name}");
            }
        }
    }
    for (name, bus) in &buses {
        let rest = bus.recv(Some(Duration::from_millis(200))).unwrap();
        assert!(rest.is_none(), "{name} received {rest:?} as well");
    }
}

/// The channels of one backend. No check has more buses at a time than there are channels.
struct Channels {
    configs: Vec<BusConfig>,
    next: AtomicUsize,
}

impl Harness for Channels {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let number = self.next.fetch_add(1, Ordering::Relaxed) % self.configs.len();
        let config = self.configs[number]
            .clone()
            .with_receive_own_messages(receive_own_messages);
        open(config).unwrap()
    }
}

/// `tools/backend_status.py` looks for tests in a module of this name.
mod conformance {
    use canbus::conformance as suite;

    use super::*;

    #[test]
    fn one_backend() {
        let (Ok(rig), Ok(backend)) = (
            env::var("CANBUS_TEST_RIG"),
            env::var("CANBUS_TEST_RIG_BACKEND"),
        ) else {
            eprintln!("skipped: CANBUS_TEST_RIG and CANBUS_TEST_RIG_BACKEND are not both set");
            return;
        };
        let _alone = CABLE.lock().unwrap_or_else(PoisonError::into_inner);
        let configs: Vec<BusConfig> = rig
            .split_whitespace()
            .map(|text| text.parse().unwrap())
            .filter(|config: &BusConfig| config.interface == backend)
            .collect();
        assert!(configs.len() > 1, "{backend} needs two channels on the rig");
        let channels = Channels {
            configs,
            next: AtomicUsize::new(0),
        };
        suite::send_and_receive(&channels);
        suite::recv_times_out(&channels);
        suite::recv_polls(&channels);
        suite::batches(&channels);
        suite::filters(&channels);
        suite::own_messages(&channels);
        suite::fd_frames(&channels);
        suite::error_frames_are_not_sent(&channels);
        suite::concurrent_send_and_receive(&channels);
        suite::iterates(&channels);
        suite::periodic(&channels);
        if channels.configs.len() > 2 {
            suite::close(&channels);
        } else {
            eprintln!("left out: closing one of three buses, as there are only two");
        }
    }
}
