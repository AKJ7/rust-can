//! The protocol alone, frame by frame.

use std::collections::BTreeSet;
use std::time::Duration;

use canbus_core::{DataFrame, Frame, IdExt as _, id};
use canbus_j1939::{
    AbortReason, Config, Event, J1939Error, J1939Id, J1939Message, Name, NameFields, Node, Pgn,
};
use proptest::prelude::*;

const MS: Duration = Duration::from_millis(1);
const ZERO: Duration = Duration::ZERO;
/// The bit for arbitrary address capable.
const CAPABLE: u64 = 1 << 63;
/// To one node, and to all.
const DIRECT: u32 = 0xEF00;
const PUBLIC: u32 = 0xFEEC;

fn pgn(raw: u32) -> Pgn {
    Pgn::new(raw).unwrap()
}

fn frame(id: u32, data: &[u8]) -> Frame {
    let id = id::extended(id).unwrap();
    DataFrame::new(id, data).unwrap().into()
}

fn claim(address: u8, name: u64) -> Frame {
    frame(0x18EE_FF00 | u32::from(address), &name.to_le_bytes())
}

/// What a node sends now, as identifiers and data.
fn sent(node: &mut Node, now: Duration) -> Vec<(u32, Vec<u8>)> {
    std::iter::from_fn(|| node.poll_transmit(now))
        .map(|f| (f.id().unwrap().as_raw(), f.data().to_vec()))
        .collect()
}

fn events(node: &mut Node) -> Vec<Event> {
    std::iter::from_fn(|| node.poll_event()).collect()
}

fn claiming(name: u64, config: Config) -> Node {
    let config = Config {
        address: Some(0x80),
        ..config
    };
    let mut node = Node::new(Name::from_raw(name), config).unwrap();
    assert_eq!(
        sent(&mut node, ZERO),
        [(0x18EE_FF80, name.to_le_bytes().to_vec())]
    );
    node
}

/// One that has address 80.
fn node(config: Config) -> Node {
    let mut node = claiming(5, config);
    node.on_timeout(250 * MS);
    assert_eq!(events(&mut node), [Event::AddressClaimed(0x80)]);
    node
}

fn direct(len: u8) -> J1939Message {
    let data: Vec<u8> = (0..len).collect();
    J1939Message::new(pgn(DIRECT), data).with_destination(0x90)
}

#[test]
fn identifiers() {
    let parse = |raw| J1939Id::from_id(id::extended(raw).unwrap());
    for (raw, priority, number, source, destination) in [
        (0x0CF0_0400, 3, 0xF004, 0x00, None),
        (0x18EF_9080, 6, 0xEF00, 0x80, Some(0x90)),
        (0x18EA_FFF9, 6, 0xEA00, 0xF9, None),
        (0x19FE_0102, 6, 0x1_FE01, 0x02, None),
        (0x1D00_0304, 7, 0x1_0000, 0x04, Some(0x03)),
    ] {
        let parsed = parse(raw).unwrap();
        let built = J1939Id::new(priority, pgn(number), source, destination).unwrap();
        assert_eq!(parsed, built, "{raw:08X}");
        assert_eq!(built.to_id().as_raw(), raw);
    }
    assert_eq!(parse(0x1BDA_10F1), None); // ISO 15765-3
    assert_eq!(J1939Id::from_id(id::standard(1).unwrap()), None);
    assert_eq!(Pgn::new(0xEF01), Err(J1939Error::InvalidPgn(0xEF01)));
    assert_eq!(Pgn::new(0x4_0000), Err(J1939Error::InvalidPgn(0x4_0000)));
    assert!(J1939Id::new(8, pgn(PUBLIC), 0, None).is_err());
    assert!(J1939Id::new(6, pgn(PUBLIC), 0, Some(1)).is_err());
}

#[test]
fn names() {
    let fields = NameFields {
        arbitrary_address_capable: true,
        industry_group: 2,
        vehicle_system_instance: 3,
        vehicle_system: 4,
        function: 5,
        function_instance: 6,
        ecu_instance: 7,
        manufacturer_code: 0x7FF,
        identity_number: 0x12345,
    };
    let name = Name::new(fields).unwrap();
    assert_eq!(name.as_raw(), 0xA308_0537_FFE1_2345);
    assert_eq!(name.fields(), fields);
    let too_large = NameFields {
        ecu_instance: 8,
        ..fields
    };
    assert_eq!(Name::new(too_large), Err(J1939Error::InvalidName));
}

#[test]
fn claiming_takes_time() {
    let mut node = claiming(5, Config::default());
    assert_eq!(node.send(&direct(1)), Err(J1939Error::NoAddress));
    assert_eq!(node.next_wakeup(), Some(250 * MS));
    node.on_timeout(249 * MS);
    assert_eq!(node.address(), None);
    node.on_timeout(250 * MS);
    assert_eq!(node.address(), Some(0x80));
    assert_eq!(node.next_wakeup(), None);

    // It answers requests for its address, to it or to all.
    for id in [0x18EA_80F9, 0x18EA_FFF9] {
        node.on_frame(&frame(id, &[0, 0xEE, 0]), ZERO);
        assert_eq!(sent(&mut node, ZERO)[0].0, 0x18EE_FF80);
    }
    node.on_frame(&frame(0x18EA_81F9, &[0, 0xEE, 0]), ZERO);
    assert_eq!(sent(&mut node, ZERO), []);
}

#[test]
fn the_lower_name_wins() {
    let mut node = node(Config::default());
    node.on_frame(&claim(0x80, 6), ZERO);
    assert_eq!(sent(&mut node, ZERO)[0].0, 0x18EE_FF80);
    assert_eq!(node.address(), Some(0x80));

    let id = node.send(&direct(20)).unwrap();
    node.on_frame(&claim(0x80, 4), ZERO);
    assert_eq!(
        events(&mut node),
        [
            Event::AddressLost,
            Event::SendFailed(id, J1939Error::AddressLost),
            Event::CannotClaim
        ]
    );
    assert_eq!(node.address(), None);
    // It says that it has none, a little later.
    let frames = sent(&mut node, 153 * MS);
    assert_eq!(frames, [(0x18EE_FFFE, 5_u64.to_le_bytes().to_vec())]);

    node.claim(0x81, ZERO).unwrap();
    assert_eq!(sent(&mut node, ZERO)[0].0, 0x18EE_FF81);
    node.on_timeout(250 * MS);
    assert_eq!(node.address(), Some(0x81));
}

#[test]
fn another_address() {
    let config = Config {
        other_addresses: 0x80..=0x83,
        ..Config::default()
    };
    let mut node = claiming(CAPABLE | 5, config);
    node.on_frame(&claim(0x81, 1), ZERO);
    node.on_frame(&claim(0x80, 2), ZERO);
    assert_eq!(sent(&mut node, ZERO)[0].0, 0x18EE_FF82);
    node.on_frame(&claim(0x82, 3), 100 * MS);
    assert_eq!(sent(&mut node, 100 * MS)[0].0, 0x18EE_FF83);
    node.on_timeout(300 * MS); // the time started over
    assert_eq!(node.address(), None);
    node.on_timeout(350 * MS);
    assert_eq!(events(&mut node), [Event::AddressClaimed(0x83)]);
    // Node 1 moves, which leaves its address free.
    node.on_frame(&claim(0x10, 1), ZERO);
    let others: Vec<_> = node.others().map(|(a, n)| (a, n.as_raw())).collect();
    assert_eq!(others, [(0x10, 1), (0x80, 2), (0x82, 3)]);
}

#[test]
fn short_messages() {
    let mut node = node(Config::default());
    let id = node.send(&direct(3)).unwrap();
    assert_eq!(sent(&mut node, ZERO), [(0x18EF_9080, vec![0, 1, 2])]);
    assert_eq!(events(&mut node), [Event::Sent(id)]);
    let public = J1939Message::new(pgn(PUBLIC), [1]).with_destination(0x90);
    assert_eq!(
        node.send(&public),
        Err(J1939Error::InvalidDestination(0x90))
    );

    node.on_frame(&frame(0x0CF0_0400, &[7; 8]), ZERO);
    node.on_frame(&frame(0x18EF_8001, &[8]), ZERO);
    node.on_frame(&frame(0x18EF_8101, &[9]), ZERO); // for another node
    let received = events(&mut node);
    let [Event::Received(all), Event::Received(ours)] = &received[..] else {
        panic!("{received:?}");
    };
    assert_eq!((all.source, all.priority, all.destination), (0, 3, None));
    assert_eq!((ours.source, ours.destination), (1, Some(0x80)));

    let request = J1939Message::request(pgn(PUBLIC), None);
    assert_eq!(request.data, [0xEC, 0xFE, 0]);
    assert_eq!(request.requested(), Some(pgn(PUBLIC)));
}

#[test]
fn broadcasts() {
    let mut node = node(Config::default());
    let data: Vec<u8> = (0..15).collect();
    let id = node.send(&J1939Message::new(pgn(PUBLIC), data)).unwrap();
    assert_eq!(
        sent(&mut node, ZERO),
        [(0x1CEC_FF80, vec![32, 15, 0, 3, 0xFF, 0xEC, 0xFE, 0])]
    );
    assert_eq!(node.next_wakeup(), Some(50 * MS));
    assert_eq!(
        sent(&mut node, 50 * MS),
        [(0x1CEB_FF80, vec![1, 0, 1, 2, 3, 4, 5, 6])]
    );
    assert_eq!(sent(&mut node, 99 * MS), []);
    assert_eq!(sent(&mut node, 100 * MS).len(), 1);
    let last = [3, 14, 255, 255, 255, 255, 255, 255];
    assert_eq!(sent(&mut node, 150 * MS), [(0x1CEB_FF80, last.to_vec())]);
    assert_eq!(events(&mut node), [Event::Sent(id)]);
}

#[test]
fn sending_follows_the_receiver() {
    let mut node = node(Config::default());
    let cts = |packets, next| frame(0x1CEC_8090, &[17, packets, next, 0xFF, 0xFF, 0, 0xEF, 0]);
    let id = node.send(&direct(30)).unwrap();
    let second = node.send(&direct(9)).unwrap();
    // The second waits for the first.
    let rts = vec![16, 30, 0, 5, 0xFF, 0, 0xEF, 0];
    assert_eq!(sent(&mut node, ZERO), [(0x1CEC_9080, rts)]);

    let numbers = |node: &mut Node, now| -> Vec<u8> {
        let frames = sent(node, now);
        assert!(frames.iter().all(|(id, _)| *id == 0x1CEB_9080));
        frames.iter().map(|(_, data)| data[0]).collect()
    };
    node.on_frame(&cts(0, 0xFF), 1000 * MS); // wait
    node.on_timeout(2000 * MS);
    node.on_frame(&cts(2, 1), 2000 * MS);
    assert_eq!(numbers(&mut node, 2000 * MS), [1, 2]);
    node.on_frame(&cts(9, 2), 2000 * MS); // the second was lost
    assert_eq!(numbers(&mut node, 2000 * MS), [2, 3, 4, 5]);
    assert_eq!(events(&mut node), []);
    let end = frame(0x1CEC_8090, &[19, 30, 0, 5, 0xFF, 0, 0xEF, 0]);
    node.on_frame(&end, 2000 * MS);
    assert_eq!(events(&mut node), [Event::Sent(id)]);

    assert_eq!(sent(&mut node, 2000 * MS)[0].1[..2], [16, 9]);
    let abort = frame(0x1CEC_8090, &[255, 2, 0xFF, 0xFF, 0xFF, 0, 0xEF, 0]);
    node.on_frame(&abort, 2000 * MS);
    let error = J1939Error::Aborted(AbortReason(2));
    assert_eq!(events(&mut node), [Event::SendFailed(second, error)]);

    // Nobody answers.
    let id = node.send(&direct(9)).unwrap();
    sent(&mut node, ZERO);
    node.on_timeout(1250 * MS);
    let abort = vec![255, 3, 0xFF, 0xFF, 0xFF, 0, 0xEF, 0];
    assert_eq!(sent(&mut node, ZERO), [(0x1CEC_9080, abort)]);
    assert_eq!(
        events(&mut node),
        [Event::SendFailed(id, J1939Error::Timeout)]
    );
}

#[test]
fn a_receiver_that_asks_again_and_again() {
    let mut node = node(Config::default());
    let cts = frame(0x1CEC_8090, &[17, 1, 1, 0xFF, 0xFF, 0, 0xEF, 0]);
    let id = node.send(&direct(30)).unwrap();
    sent(&mut node, ZERO);
    for _ in 0..3 {
        node.on_frame(&cts, ZERO);
        assert_eq!(sent(&mut node, ZERO).len(), 1);
    }
    node.on_frame(&cts, ZERO);
    assert_eq!(sent(&mut node, ZERO)[0].1[..2], [255, 5]);
    assert_eq!(
        events(&mut node),
        [Event::SendFailed(id, J1939Error::UnexpectedRequest)]
    );
}

#[test]
fn lost_packets_are_asked_for_again() {
    let mut node = node(Config {
        packets_per_block: 3,
        ..Config::default()
    });
    let rts = frame(0x1CEC_8090, &[16, 28, 0, 4, 0xFF, 0, 0xEF, 0]);
    let data = |n: u8| frame(0x1CEB_8090, &[n; 8]);
    let cts = |packets, next| {
        let data = vec![17, packets, next, 0xFF, 0xFF, 0, 0xEF, 0];
        [(0x1CEC_9080, data)]
    };
    node.on_frame(&rts, ZERO);
    assert_eq!(sent(&mut node, ZERO), cts(3, 1));
    node.on_frame(&data(1), ZERO);
    assert_eq!(sent(&mut node, ZERO), []);
    node.on_frame(&data(3), ZERO); // without the second
    assert_eq!(sent(&mut node, ZERO), cts(3, 2));
    for n in 2..=4 {
        node.on_frame(&data(n), ZERO);
        node.on_frame(&data(n), ZERO); // twice does no harm
    }
    let end = vec![19, 28, 0, 4, 0xFF, 0, 0xEF, 0];
    assert_eq!(sent(&mut node, ZERO), [(0x1CEC_9080, end)]);
    let received = events(&mut node);
    let [Event::Received(message)] = &received[..] else {
        panic!("{received:?}");
    };
    let expected: Vec<u8> = (1..=4).flat_map(|n| [n; 7]).collect();
    assert_eq!(message.data, expected);
    assert_eq!((message.source, message.pgn), (0x90, pgn(DIRECT)));
}

#[test]
fn receiving_fails() {
    let mut node = node(Config::default());
    let failed = |number, error| Event::ReceiveFailed {
        source: 0x90,
        pgn: pgn(number),
        error,
    };
    let bam = frame(0x1CEC_FF90, &[32, 20, 0, 3, 0xFF, 0xEC, 0xFE, 0]);
    node.on_frame(&bam, ZERO);
    node.on_frame(&frame(0x1CEB_FF90, &[2; 8]), ZERO);
    node.on_frame(&bam, ZERO);
    node.on_frame(&bam, ZERO);
    node.on_timeout(750 * MS);
    assert_eq!(
        events(&mut node),
        [
            failed(PUBLIC, J1939Error::Lost),
            failed(PUBLIC, J1939Error::Interrupted),
            failed(PUBLIC, J1939Error::Timeout)
        ]
    );
    assert_eq!(sent(&mut node, ZERO), []); // nobody to tell

    let rts = |number: u8| frame(0x1CEC_8090, &[16, 20, 0, 3, 0xFF, 0, number, 0]);
    node.on_frame(&rts(0xEF), ZERO);
    sent(&mut node, ZERO);
    node.on_frame(&rts(0xD0), ZERO);
    assert_eq!(sent(&mut node, ZERO)[0].1[..2], [255, 1]); // busy
    node.on_timeout(1250 * MS);
    assert_eq!(sent(&mut node, ZERO)[0].1[..2], [255, 3]);
    assert_eq!(events(&mut node), [failed(DIRECT, J1939Error::Timeout)]);

    let too_long = frame(0x1CEC_8090, &[16, 0xFA, 6, 255, 0xFF, 0, 0xEF, 0]);
    node.on_frame(&too_long, ZERO);
    assert_eq!(sent(&mut node, ZERO)[0].1[..2], [255, 9]);
}

#[test]
fn frames_that_could_not_be_sent() {
    let mut node = node(Config::default());
    for len in [1, 20] {
        let id = node.send(&direct(len)).unwrap();
        assert!(node.poll_transmit(ZERO).is_some());
        assert_eq!(node.on_send_error(ZERO), Some(id));
        assert_eq!(events(&mut node), []);
        assert_eq!(node.next_wakeup(), None);
    }
    let mut node = claiming(5, Config::default());
    assert_eq!(node.on_send_error(ZERO), None);
    node.on_timeout(250 * MS);
    assert_eq!(node.address(), None);
    assert_eq!(sent(&mut node, 250 * MS).len(), 1);
    node.on_timeout(500 * MS);
    assert_eq!(node.address(), Some(0x80));
}

#[test]
fn invalid_input() {
    let name = Name::from_raw(1);
    let default = Config::default;
    for config in [
        Config {
            address: Some(254),
            ..default()
        },
        Config {
            other_addresses: 1..=255,
            ..default()
        },
        Config {
            packets_per_block: 0,
            ..default()
        },
        Config {
            broadcast_interval: 201 * MS,
            ..default()
        },
    ] {
        assert!(Node::new(name, config).is_err());
    }
    let mut node = node(default());
    let long = |len| J1939Message::new(pgn(DIRECT), vec![0; len]);
    assert_eq!(node.send(&long(1786)), Err(J1939Error::TooLong));
    assert!(node.send(&long(1785)).is_ok());
    assert!(node.send(&long(9).with_priority(8)).is_err());
    assert!(node.send(&long(9).with_destination(254)).is_err());
}

proptest! {
    /// Every message arrives, though some packets to one node are lost once.
    #[test]
    fn round_trip(
        messages in prop::collection::vec((0..=1785_usize, any::<bool>()), 1..5),
        packets_per_block in 2..=255_u8,
        lose in 5..200_usize,
    ) {
        let config = Config { packets_per_block, ..Config::default() };
        let mut left = node(config.clone());
        let mut right = Node::new(Name::from_raw(9), Config { address: Some(0x90), ..config }).unwrap();
        sent(&mut right, ZERO);
        right.on_timeout(250 * MS);
        events(&mut right);

        let mut expected = Vec::new();
        for (len, broadcast) in &messages {
            let mut message = J1939Message::new(pgn(DIRECT), vec![7; *len]);
            message.destination = (!broadcast).then_some(0x90);
            left.send(&message).unwrap();
            expected.push((*len, message.destination));
        }
        let mut now = 250 * MS;
        let mut count = 0;
        let mut lost = BTreeSet::new();
        loop {
            let (to_right, to_left) = (left.poll_transmit(now), right.poll_transmit(now));
            if let Some(frame) = &to_right {
                count += 1;
                // Not the first or last of a block, for which there is no second attempt.
                let id = frame.id().unwrap().as_raw();
                let middle = left.next_wakeup().is_some_and(|t| t <= now);
                let first = frame.data().first() == Some(&1);
                let lose = id == 0x1CEB_9080 && count % lose == 0 && middle && !first;
                if !(lose && lost.insert(frame.data()[0])) {
                    right.on_frame(frame, now);
                }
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
        let results = events(&mut left);
        prop_assert_eq!(results.len(), messages.len());
        prop_assert!(results.iter().all(|e| matches!(e, Event::Sent(_))), "{results:?}");
        let mut received: Vec<_> = events(&mut right)
            .into_iter()
            .map(|e| match e {
                Event::Received(m) => (m.data.len(), m.destination),
                other => panic!("{other:?}"),
            })
            .collect();
        received.sort_unstable();
        expected.sort_unstable();
        prop_assert_eq!(received, expected);
    }

    /// Nothing the others send makes it panic.
    #[test]
    fn garbage(frames in prop::collection::vec(
        (
            prop::sample::select(vec![0x1CEC_8090, 0x1CEC_FF90, 0x1CEB_8090, 0x1CEB_FF90, 0x18EE_FF80, 0x18EA_FF90]),
            prop::sample::select(vec![0, 1, 2, 3, 16, 17, 19, 32, 255]),
            prop_oneof![Just([20, 0, 3, 5, 0, 0xEF, 0]), any::<[u8; 7]>()],
            0..=8_usize,
        ),
        0..60,
    )) {
        let mut node = node(Config::default());
        node.send(&direct(100)).unwrap();
        for (id, first, rest, len) in frames {
            node.poll_transmit(ZERO);
            let mut data = vec![first];
            data.extend(rest);
            // Mostly complete ones.
            let len = if len < 4 { len } else { 8 };
            node.on_frame(&frame(id, &data[..len]), ZERO);
        }
        node.on_timeout(5000 * MS);
    }
}
