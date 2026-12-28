//! Real adapters on one cable: each sends to every other.
//!
//! Set `CANBUS_TEST_RIG` to the buses, in the text form of `BusConfig` and separated by
//! spaces, all at the same bitrates:
//!
//! ```sh
//! CANBUS_TEST_RIG="socketcan:can0@500k socketcan:can1@500k" cargo test --test rig
//! ```

use std::env;
use std::time::Duration;

use canbus::{Bus, DataFrame, FdFrame, Frame, Protocol, id, open};

const TIMEOUT: Option<Duration> = Some(Duration::from_secs(1));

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
