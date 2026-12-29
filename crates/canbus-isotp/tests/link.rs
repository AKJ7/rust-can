//! The protocol alone, frame by frame.

use std::time::Duration;

use canbus_core::{DataFrame, FdFrame, Frame, Id, id};
use canbus_isotp::{Address, Config, Event, Format, IsoTpError, Link};
use proptest::prelude::*;

const MS: Duration = Duration::from_millis(1);
const ZERO: Duration = Duration::ZERO;

fn std_id(raw: u16) -> Id {
    id::standard(raw).unwrap()
}

/// One that sends as 1 and receives as 2.
fn link(config: Config) -> Link {
    Link::new(Address::normal(std_id(1), std_id(2)), config).unwrap()
}

fn unpadded() -> Config {
    Config {
        padding: None,
        ..Config::default()
    }
}

/// A frame from the other side.
fn frame(data: &[u8]) -> Frame {
    DataFrame::new(std_id(2), data).unwrap().into()
}

fn sent(link: &mut Link, now: Duration) -> Vec<u8> {
    link.poll_transmit(now).expect("a frame").data().to_vec()
}

fn events(link: &mut Link) -> Vec<Event> {
    std::iter::from_fn(|| link.poll_event()).collect()
}

#[test]
fn single_frames() {
    let mut link = link(Config::default());
    link.send(&[1, 2, 3]).unwrap();
    assert_eq!(link.send(&[1]), Err(IsoTpError::Busy));
    assert_eq!(sent(&mut link, ZERO), [3, 1, 2, 3, 0xCC, 0xCC, 0xCC, 0xCC]);
    assert_eq!(events(&mut link), [Event::Sent]);
    assert_eq!(link.next_wakeup(), None);

    link.on_frame(&frame(&[2, 8, 9, 0xAA]), ZERO);
    assert_eq!(events(&mut link), [Event::Received(vec![8, 9])]);
    assert_eq!(link.send(&[]), Err(IsoTpError::Empty));
}

#[test]
fn sending_follows_flow_control() {
    let mut link = link(unpadded());
    let message: Vec<u8> = (0..30).collect();
    link.send(&message).unwrap();
    assert_eq!(sent(&mut link, ZERO), [0x10, 30, 0, 1, 2, 3, 4, 5]);
    assert_eq!(link.poll_transmit(ZERO), None);
    assert_eq!(link.next_wakeup(), Some(1000 * MS));

    // Waiting starts the time over.
    link.on_frame(&frame(&[0x31, 0, 0]), 900 * MS);
    link.on_timeout(1000 * MS);
    assert_eq!(events(&mut link), []);

    // Blocks of two, 5 ms apart.
    let now = 1100 * MS;
    link.on_frame(&frame(&[0x30, 2, 5]), now);
    assert_eq!(sent(&mut link, now), [0x21, 6, 7, 8, 9, 10, 11, 12]);
    assert_eq!(link.poll_transmit(now + 4 * MS), None);
    assert_eq!(link.next_wakeup(), Some(now + 5 * MS));
    assert_eq!(sent(&mut link, now + 5 * MS)[0], 0x22);
    assert_eq!(link.poll_transmit(now + 100 * MS), None);
    link.on_frame(&frame(&[0x30, 0, 0]), now);
    assert_eq!(sent(&mut link, now)[0], 0x23);
    assert_eq!(sent(&mut link, now), [0x24, 27, 28, 29]);
    assert_eq!(events(&mut link), [Event::Sent]);
}

#[test]
fn sending_fails() {
    let config = Config {
        max_waits: 1,
        ..Config::default()
    };
    for (frames, error) in [
        (&[&[0x32, 0, 0]][..], IsoTpError::Overflow),
        (&[&[0x35, 0, 0]], IsoTpError::InvalidFlowStatus(5)),
        (&[&[0x31, 0, 0], &[0x31, 0, 0]], IsoTpError::TooManyWaits),
        (&[], IsoTpError::FlowControlTimeout),
    ] {
        let mut link = link(config.clone());
        link.send(&[0; 100]).unwrap();
        sent(&mut link, ZERO);
        for data in frames {
            link.on_frame(&frame(*data), ZERO);
        }
        link.on_timeout(1000 * MS);
        assert_eq!(events(&mut link), [Event::SendFailed(error)]);
        assert!(!link.is_sending());
    }
}

#[test]
fn receiving_controls_the_flow() {
    let mut link = link(Config {
        block_size: 1,
        separation_time: 20 * MS,
        ..unpadded()
    });
    link.on_frame(&frame(&[0x10, 16, 0, 1, 2, 3, 4, 5]), ZERO);
    assert_eq!(sent(&mut link, ZERO), [0x30, 1, 20]);
    link.on_frame(&frame(&[0x21, 6, 7, 8, 9, 10, 11, 12]), ZERO);
    assert_eq!(sent(&mut link, ZERO), [0x30, 1, 20]);
    // Too short for what is left, so not ours to take.
    link.on_frame(&frame(&[0x22, 13, 14]), ZERO);
    link.on_frame(&frame(&[0x22, 13, 14, 15, 0xAA]), ZERO);
    assert_eq!(link.poll_transmit(ZERO), None);
    assert_eq!(events(&mut link), [Event::Received((0..16).collect())]);
}

#[test]
fn receiving_fails() {
    let first = frame(&[0x10, 20, 0, 1, 2, 3, 4, 5]);
    let failed = |error| Event::ReceiveFailed(error);

    let mut link = link(Config {
        max_receive_len: 20,
        ..Config::default()
    });
    link.on_frame(&first, ZERO);
    link.on_frame(&frame(&[0x22, 0, 0, 0, 0, 0, 0, 0]), ZERO);
    let (expected, received) = (1, 2);
    let error = IsoTpError::WrongSequenceNumber { expected, received };
    assert_eq!(events(&mut link), [failed(error)]);

    link.on_frame(&first, ZERO);
    link.on_frame(&frame(&[1, 9]), ZERO);
    let received = Event::Received(vec![9]);
    assert_eq!(
        events(&mut link),
        [failed(IsoTpError::Interrupted), received]
    );

    link.on_frame(&first, ZERO);
    link.on_timeout(999 * MS);
    assert!(link.is_receiving());
    link.on_timeout(1000 * MS);
    assert_eq!(
        events(&mut link),
        [failed(IsoTpError::ConsecutiveFrameTimeout)]
    );
    assert_eq!(link.poll_transmit(ZERO), None);

    // Too long: refused, without an event.
    link.on_frame(&frame(&[0x10, 21, 0, 1, 2, 3, 4, 5]), ZERO);
    assert_eq!(sent(&mut link, ZERO)[..3], [0x32, 0, 0]);
    assert!(!link.is_receiving());
    assert_eq!(events(&mut link), []);
}

#[test]
fn addressing() {
    let raw = |id: Id| match id {
        Id::Extended(id) => id.as_raw(),
        Id::Standard(_) => panic!("standard"),
    };
    let fixed = Address::normal_fixed(0xF1, 0x10);
    assert_eq!(
        (raw(fixed.tx()), raw(fixed.rx())),
        (0x18DA_10F1, 0x18DA_F110)
    );
    let mixed = Address::mixed_fixed(0xF1, 0x10, 0x55);
    assert_eq!(
        (raw(mixed.tx()), raw(mixed.rx())),
        (0x18CE_10F1, 0x18CE_F110)
    );

    let address = Address::extended(std_id(1), std_id(2), 0xF1, 0x10);
    let mut link = Link::new(address, unpadded()).unwrap();
    link.send(&[7; 6]).unwrap();
    assert_eq!(sent(&mut link, ZERO), [0x10, 6, 7, 7, 7, 7, 7, 7]);
    link.send(&[7; 7]).unwrap();
    assert_eq!(sent(&mut link, ZERO), [0x10, 0x10, 7, 7, 7, 7, 7, 7]);
    assert_eq!(events(&mut link), [Event::Sent]);

    link.on_frame(&frame(&[0x10, 1, 9]), ZERO); // for someone else
    link.on_frame(&frame(&[0xF1, 1, 8]), ZERO);
    let other = DataFrame::new(std_id(3), &[0xF1, 1, 7]).unwrap();
    link.on_frame(&other.into(), ZERO);
    assert_eq!(events(&mut link), [Event::Received(vec![8])]);
}

#[test]
fn fd_frames() {
    let mut fd = link(Config {
        format: Format::Fd {
            max_len: 64,
            brs: true,
        },
        ..unpadded()
    });
    fd.send(&[7; 8]).unwrap();
    let Some(Frame::Fd(single)) = fd.poll_transmit(ZERO) else {
        panic!("not an FD frame");
    };
    assert!(single.brs());
    assert_eq!(single.data(), [0, 8, 7, 7, 7, 7, 7, 7, 7, 7, 0xCC, 0xCC]);
    fd.send(&[7; 5000]).unwrap();
    let first = sent(&mut fd, ZERO);
    assert_eq!(first.len(), 64);
    assert_eq!(first[..7], [0x10, 0, 0, 0, 0x13, 0x88, 7]);

    // Only a link for CAN FD takes FD frames; both take classic ones.
    let frame_fd: Frame = FdFrame::new(std_id(2), &[1, 9]).unwrap().into();
    fd.reset();
    events(&mut fd);
    fd.on_frame(&frame_fd, ZERO);
    fd.on_frame(&frame(&[1, 8]), ZERO);
    assert_eq!(events(&mut fd).len(), 2);
    let mut classic = link(Config::default());
    classic.on_frame(&frame_fd, ZERO);
    assert_eq!(events(&mut classic), []);
}

#[test]
fn invalid_configurations() {
    let address = Address::normal(std_id(1), std_id(2));
    for max_len in [0, 7, 9, 65] {
        let format = Format::Fd {
            max_len,
            brs: false,
        };
        let config = Config {
            format,
            ..Config::default()
        };
        assert!(Link::new(address, config).is_err(), "{max_len}");
    }
    let config = Config {
        separation_time: 128 * MS,
        ..Config::default()
    };
    assert!(Link::new(address, config).is_err());
}

fn formats() -> impl Strategy<Value = Format> {
    prop_oneof![
        Just(Format::Classic),
        prop::sample::select(vec![8, 12, 16, 20, 24, 32, 48, 64])
            .prop_map(|max_len| Format::Fd { max_len, brs: true }),
    ]
}

proptest! {
    /// Any message arrives, in both directions at once.
    #[test]
    fn round_trip(
        lens in (prop_oneof![1..100_usize, 1..6000_usize], 1..200_usize),
        format in formats(),
        padding: Option<u8>,
        block_size: u8,
        prefixed: bool,
        separation in 0..2000_u64,
    ) {
        let config = Config {
            format,
            padding,
            block_size,
            separation_time: Duration::from_micros(separation),
            max_receive_len: 6000,
            ..Config::default()
        };
        let (a, b) = (std_id(1), std_id(2));
        let (left, right) = if prefixed {
            (Address::extended(a, b, 3, 4), Address::extended(b, a, 4, 3))
        } else {
            (Address::normal(a, b), Address::normal(b, a))
        };
        let mut left = Link::new(left, config.clone()).unwrap();
        let mut right = Link::new(right, config).unwrap();
        let message = |len: usize| (0..=250).cycle().take(len).collect::<Vec<u8>>();
        left.send(&message(lens.0)).unwrap();
        right.send(&message(lens.1)).unwrap();

        let mut now = ZERO;
        loop {
            let (to_right, to_left) = (left.poll_transmit(now), right.poll_transmit(now));
            if let Some(frame) = &to_right {
                right.on_frame(frame, now);
            }
            if let Some(frame) = &to_left {
                left.on_frame(frame, now);
            }
            if to_right.is_none() && to_left.is_none() {
                let wakeup = [left.next_wakeup(), right.next_wakeup()];
                let Some(next) = wakeup.into_iter().flatten().min() else {
                    break;
                };
                now = next;
                left.on_timeout(now);
                right.on_timeout(now);
            }
        }
        for (link, len) in [(&mut left, lens.1), (&mut right, lens.0)] {
            let events = events(link);
            prop_assert_eq!(events.len(), 2);
            prop_assert!(events.contains(&Event::Sent));
            prop_assert!(events.contains(&Event::Received(message(len))));
        }
    }

    /// Nothing the other side sends makes it panic.
    #[test]
    fn garbage(
        frames in prop::collection::vec(prop::collection::vec(any::<u8>(), 0..=64), 0..50),
        prefixed: bool,
    ) {
        let (a, b) = (std_id(1), std_id(2));
        let address = if prefixed {
            Address::mixed(a, b, 0)
        } else {
            Address::normal(a, b)
        };
        let format = Format::Fd { max_len: 64, brs: false };
        let mut link = Link::new(address, Config { format, block_size: 2, ..Config::default() }).unwrap();
        link.send(&[0; 500]).unwrap();
        for mut data in frames {
            // Mostly valid types.
            if let Some(pci) = data.get_mut(usize::from(prefixed)) {
                *pci &= 0x3F;
            }
            if prefixed && !data.is_empty() {
                data[0] = 0;
            }
            link.poll_transmit(ZERO);
            link.on_frame(&FdFrame::new(b, &data).unwrap().into(), ZERO);
        }
    }
}
