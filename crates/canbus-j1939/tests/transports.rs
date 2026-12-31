//! The extended transport protocol, J1939-22 and fast packets: two nodes, frames that get lost,
//! and what other programs send.
#![cfg(feature = "decode")]

use std::time::Duration;

use canbus_core::decoder::{Confidence, Limits};
use canbus_core::{DataFrame, Decoder as _, FdFrame, Frame, IdExt as _, Message, Timestamp, id};
use canbus_j1939::{
    Assurance, Config, Event, Group, J1939Decoder, J1939Error, J1939Message, Name, Node, Pgn,
};
use proptest::prelude::*;

const MS: Duration = Duration::from_millis(1);
/// To one node, to all, and one that goes as a fast packet.
const DIRECT: u32 = 0xEF00;
const PUBLIC: u32 = 0xFEEC;
const FAST: u32 = 0x1_F805;

fn pgn(raw: u32) -> Pgn {
    Pgn::new(raw).unwrap()
}

fn node(name: u64, address: u8, config: Config) -> Node {
    let config = config.with_fast_packets([pgn(FAST)]);
    let mut node = Node::new(Name::from_raw(name), config.with_address(address)).unwrap();
    while node.poll_transmit(Duration::ZERO).is_some() {}
    node.on_timeout(250 * MS);
    assert_eq!(node.poll_event(), Some(Event::AddressClaimed(address)));
    node
}

/// Two nodes, with the addresses 80 and 90.
struct Network {
    nodes: [Node; 2],
    now: Duration,
    log: Vec<Frame>,
}

impl Network {
    fn new(config: &Config) -> Self {
        Self {
            nodes: [node(1, 0x80, config.clone()), node(2, 0x90, config.clone())],
            now: Duration::from_secs(1),
            log: Vec::new(),
        }
    }

    /// Goes on until nothing is left to do. Of the frames that `lose` says, the other node gets
    /// none.
    fn run(&mut self, mut lose: impl FnMut(&Frame) -> bool) -> [Vec<Event>; 2] {
        let end = self.now + Duration::from_secs(3600);
        loop {
            let mut idle = true;
            for from in 0..2 {
                while let Some(frame) = self.nodes[from].poll_transmit(self.now) {
                    idle = false;
                    if !lose(&frame) {
                        self.nodes[1 - from].on_frame(&frame, self.now);
                    }
                    self.log.push(frame);
                }
            }
            if !idle {
                continue;
            }
            let Some(next) = self.nodes.iter().filter_map(Node::next_wakeup).min() else {
                break;
            };
            assert!(next < end, "it goes on forever");
            self.now = self.now.max(next);
            for node in &mut self.nodes {
                node.on_timeout(self.now);
            }
        }
        [0, 1].map(|i| std::iter::from_fn(|| self.nodes[i].poll_event()).collect())
    }

    /// What a decoder reads from it.
    fn decoded(&self) -> Vec<Vec<u8>> {
        let mut decoder = J1939Decoder::new().with_fast_packets([pgn(FAST)]);
        let messages = self.log.iter().filter_map(|frame| {
            let message = Message::new(frame.clone(), Timestamp::ZERO);
            decoder.feed(&message).unwrap().payload
        });
        messages.collect()
    }
}

fn data(len: usize) -> Vec<u8> {
    (0..=250).cycle().take(len).collect()
}

fn raw(frame: &Frame) -> u32 {
    frame.id().unwrap().as_raw()
}

fn received(events: &[Event]) -> Vec<&[u8]> {
    let messages = events.iter().filter_map(|event| match event {
        Event::Received(message) => Some(&message.data[..]),
        _ => None,
    });
    messages.collect()
}

#[test]
fn extended_transport() {
    let mut network = Network::new(&Config::default().with_packets_per_block(200));
    let message = J1939Message::new(pgn(DIRECT), data(1786)).with_destination(0x90);
    network.nodes[0].send(&message).unwrap();
    let [sender, receiver] = network.run(|_| false);
    assert!(matches!(sender[..], [Event::Sent(_)]));
    assert_eq!(received(&receiver), [&message.data[..]]);
    assert_eq!(network.decoded(), [message.data]);
    let frames: Vec<_> = network.log.iter().map(|f| (raw(f), f.data())).collect();
    // 256 packets, of which the second block has the last 56
    assert_eq!(
        frames[..4],
        [
            (0x1CC8_9080, &[20, 0xFA, 6, 0, 0, 0, 0xEF, 0][..]),
            (0x1CC8_8090, &[21, 200, 1, 0, 0, 0, 0xEF, 0]),
            (0x1CC8_9080, &[22, 200, 0, 0, 0, 0, 0xEF, 0]),
            (0x1CC7_9080, &[1, 0, 1, 2, 3, 4, 5, 6]),
        ]
    );
    assert_eq!(
        frames[203..206],
        [
            (0x1CC8_8090, &[21, 56, 201, 0, 0, 0, 0xEF, 0][..]),
            (0x1CC8_9080, &[22, 56, 200, 0, 0, 0, 0xEF, 0]),
            (0x1CC7_9080, &[1, 145, 146, 147, 148, 149, 150, 151]),
        ]
    );
    assert_eq!(
        frames.last().unwrap(),
        &(0x1CC8_8090, &[23, 0xFA, 6, 0, 0, 0, 0xEF, 0][..])
    );
}

#[test]
fn a_megabyte() {
    let mut network = Network::new(&Config::default().with_packets_per_block(255));
    let message = J1939Message::new(pgn(DIRECT), data(1_000_000)).with_destination(0x90);
    network.nodes[0].send(&message).unwrap();
    let [_, receiver] = network.run(|_| false);
    assert_eq!(received(&receiver), [&message.data[..]]);
    assert_eq!(network.decoded(), [message.data]);
}

#[test]
fn only_to_one_node() {
    let mut node = node(1, 0x80, Config::default());
    let message = J1939Message::new(pgn(PUBLIC), data(1786));
    assert_eq!(node.send(&message), Err(J1939Error::TooLong));
}

/// The announcement alone takes no memory, and a limit refuses it.
#[test]
fn limited_length() {
    let mut node = node(1, 0x80, Config::default().with_max_len(5000));
    for (len, answer) in [(5000_u32, 21), (5001, 255)] {
        let [a, b, c, d] = len.to_le_bytes();
        let announcement = [20, a, b, c, d, 0, 0xEF, 0];
        let frame = DataFrame::new(id::extended(0x1CC8_8090).unwrap(), &announcement).unwrap();
        node.on_frame(&frame.into(), MS);
        assert_eq!(node.poll_transmit(MS).unwrap().data()[0], answer);
    }
}

#[test]
fn a_receiver_that_goes_silent() {
    for config in [Config::default(), Config::default().with_fd(true)] {
        let mut network = Network::new(&config);
        let message = J1939Message::new(pgn(DIRECT), data(5000)).with_destination(0x90);
        let id = network.nodes[0].send(&message).unwrap();
        let mut answers = 0;
        let [sender, receiver] = network.run(|frame| {
            answers += u32::from(raw(frame) & 0xFF == 0x90);
            answers > 2
        });
        assert_eq!(sender, [Event::SendFailed(id, J1939Error::Timeout)]);
        assert!(
            matches!(
                receiver[..],
                [Event::ReceiveFailed {
                    error: J1939Error::Timeout,
                    ..
                }]
            ),
            "{receiver:?}"
        );
    }
}

fn unhex(text: &str) -> Vec<u8> {
    let digits: String = text.split_whitespace().collect();
    let bytes = (0..digits.len()).step_by(2);
    bytes
        .map(|i| u8::from_str_radix(&digits[i..i + 2], 16).unwrap())
        .collect()
}

fn fd_frame(id: u32, data: &[u8]) -> Frame {
    FdFrame::new(id::extended(id).unwrap(), data)
        .unwrap()
        .into()
}

/// The frames of can-j1939, another implementation of J1939-22.
fn recorded() -> Vec<(u32, Vec<u8>)> {
    let lines = include_str!("data/fd.txt").lines();
    let lines = lines.filter(|line| !line.starts_with('#'));
    lines
        .map(|line| {
            let (id, data) = line.split_once(' ').unwrap();
            (u32::from_str_radix(&id[2..], 16).unwrap(), unhex(data))
        })
        .collect()
}

#[test]
fn what_can_j1939_sends_is_understood() {
    let mut node = node(2, 0x42, Config::default().with_packets_per_block(3));
    let mut decoder = J1939Decoder::new();
    let (mut ours, mut texts, mut payloads) = (Vec::new(), Vec::new(), Vec::new());
    let mut theirs = Vec::new();
    for (id, data) in recorded() {
        let frame = fd_frame(id, &data);
        let info = decoder
            .feed(&Message::new(frame.clone(), Timestamp::ZERO))
            .unwrap();
        texts.push(info.to_string());
        payloads.extend(info.payload);
        if id & 0xFF == 0x42 {
            theirs.push((id, data)); // the answers of their receiver
            continue;
        }
        node.on_frame(&frame, MS);
        while let Some(frame) = node.poll_transmit(MS) {
            ours.push((raw(&frame), frame.data().to_vec()));
        }
    }
    assert_eq!(ours, theirs);
    let events: Vec<_> = std::iter::from_fn(|| node.poll_event()).collect();
    let summary: Vec<_> = events
        .iter()
        .map(|event| match event {
            Event::Received(m) => (m.pgn.as_raw(), m.destination, m.data.len()),
            other => panic!("{other:?}"),
        })
        .collect();
    assert_eq!(
        summary,
        [
            (0xFEF1, None, 8),
            (0xF004, None, 8),
            (0xEA00, Some(0x42), 3),
            (0xFEEC, None, 130),
            (0xEF00, Some(0x42), 150),
        ]
    );
    let vin = b"1HGCM82633A004352*".repeat(8);
    assert_eq!(received(&events)[3][..126], vin[..126]);
    assert_eq!(payloads, received(&events)[3..]);
    assert_eq!(
        texts[..4],
        [
            "J1939 2500 Multi-PG 00 to all, P3: FEF1: FF 00 3C 00 00 00 00 FF; \
             F004: 01 02 03 04 05 06 07 08",
            "J1939 2500 Multi-PG 00 to 42, P6: EA00 Request: FEEC Vehicle Identification",
            "J1939 4D00 FD.TP.CM 00 to all, P6: BAM 130 B in 3 packets for \
             FEEC Vehicle Identification",
            "J1939 4E00 FD.TP.DT 00 to all, P7: #1/3",
        ]
    );
}

/// Our frames for the same messages, compared with theirs.
#[test]
fn it_sends_what_can_j1939_sends() {
    let theirs = recorded();
    let config = Config::default().with_fd(false).with_packets_per_block(3);
    let mut sender = node(1, 0x00, config);
    let first = [
        Group::new(pgn(0xFEF1), theirs[0].1[4..12].to_vec()),
        Group::new(pgn(0xF004), theirs[0].1[16..24].to_vec()),
    ];
    sender.send_groups(None, 3, &first).unwrap();
    sender
        .send(&J1939Message::request(pgn(PUBLIC), Some(0x42)))
        .unwrap();
    for (expected_id, expected) in &theirs[..2] {
        let frame = sender.poll_transmit(MS).unwrap();
        assert_eq!(raw(&frame), *expected_id);
        assert_eq!(frame.data()[..expected.len()], expected[..]);
    }
    // Both use session 0 for the first message.
    let message = J1939Message::new(
        pgn(DIRECT),
        theirs[9..12]
            .iter()
            .fold(Vec::new(), |mut data, (_, frame)| {
                data.extend(&frame[4..]);
                data.truncate(150);
                data
            }),
    );
    sender.send(&message.with_destination(0x42)).unwrap();
    for (expected_id, expected) in &theirs[7..] {
        if expected_id & 0xFF == 0x42 {
            sender.on_frame(&fd_frame(*expected_id, expected), MS);
            continue;
        }
        let frame = sender.poll_transmit(MS).unwrap();
        assert_eq!(raw(&frame) & 0x03FF_FFFF, expected_id & 0x03FF_FFFF);
        let mut data = frame.data().to_vec();
        if data[0] == 0 && data.len() == 12 {
            // We allow any number of packets at once, and they allow 3.
            assert_eq!((data[7], expected[7]), (0xFF, 3));
            data[7] = 3;
        }
        assert_eq!(data, *expected);
    }
    assert!(matches!(sender.poll_event(), Some(Event::Sent(_))));
}

/// In a frame without CAN FD, these numbers can mean something else.
#[test]
fn j1939_22_needs_fd_frames() {
    let mut node = node(1, 0x80, Config::default());
    for number in [0x2500_u32, 0x4D00, 0x4E00] {
        let id = id::extended(0x1800_0000 | number << 8 | 0x8090).unwrap();
        node.on_frame(&DataFrame::new(id, &[1; 8]).unwrap().into(), MS);
        let Some(Event::Received(message)) = node.poll_event() else {
            panic!("nothing was received");
        };
        assert_eq!((message.pgn, message.data), (pgn(number), vec![1; 8]));
    }
}

#[test]
fn assurance() {
    let mut network = Network::new(&Config::default().with_fd(true));
    let assurance = Assurance {
        security: vec![1; 4],
        safety: vec![2; 4],
    };
    let group = Group::new(pgn(DIRECT), data(20)).with_assurance(assurance.clone());
    network.nodes[0]
        .send_groups(Some(0x90), 6, std::slice::from_ref(&group))
        .unwrap();
    let [_, receiver] = network.run(|_| false);
    let [Event::ReceivedWithAssurance(message, with)] = &receiver[..] else {
        panic!("{receiver:?}");
    };
    assert_eq!((&message.data, with), (&data(20), &assurance));

    let mut wrong = group;
    wrong.assurance.as_mut().unwrap().safety.pop();
    let node = &mut network.nodes[0];
    assert_eq!(
        node.send_groups(None, 6, &[wrong]),
        Err(J1939Error::InvalidAssurance)
    );
    let long = [
        Group::new(pgn(DIRECT), data(30)),
        Group::new(pgn(DIRECT), data(27)),
    ];
    assert_eq!(node.send_groups(None, 6, &long), Err(J1939Error::TooLong));
}

/// Recordings of real boats. What the messages are, another program has found out.
#[cfg(feature = "nmea2000")]
#[test]
fn boats() {
    use canbus_j1939::nmea2000;

    let config = Config::default().with_fast_packets(nmea2000::fast_packets());
    let mut listener = Node::new(Name::from_raw(1), config).unwrap();
    let mut decoder = J1939Decoder::new()
        .with_fast_packets(nmea2000::fast_packets())
        .with_names(nmea2000::name);
    let (mut found, mut expected, mut events) = (Vec::new(), Vec::new(), Vec::new());
    let mut broadcast = Vec::new();
    let mut last = 0;
    for line in include_str!("data/nmea2000.txt").lines() {
        if line.starts_with('#') {
            continue;
        }
        let (id, data) = line.split_once(' ').unwrap();
        let data = unhex(data);
        if id == "=" {
            if last >> 16 & 0xFF >= 0xF0 || last >> 8 & 0xFF == 0xFF {
                broadcast.push(data.clone());
            }
            expected.push(data);
            continue;
        }
        last = u32::from_str_radix(id, 16).unwrap();
        let frame = DataFrame::new(id::extended(last).unwrap(), &data).unwrap();
        listener.on_frame(&frame.into(), MS);
        while let Some(event) = listener.poll_event() {
            if let Event::Received(message) = event {
                if nmea2000::is_fast_packet(message.pgn) {
                    events.push(message.data);
                }
            }
        }
        let info = decoder.feed(&Message::new(frame.into(), Timestamp::ZERO));
        found.extend(info.unwrap().payload);
    }
    assert!(expected.len() > 40);
    assert_eq!(found, expected);
    assert_eq!(events, broadcast);
}

#[test]
fn a_fast_packet() {
    let mut network = Network::new(&Config::default());
    // Even if it would fit in a frame
    for len in [0, 8, 223] {
        let message = J1939Message::new(pgn(FAST), data(len));
        network.nodes[0].send(&message).unwrap();
        let [sender, receiver] = network.run(|_| false);
        assert!(matches!(sender[..], [Event::Sent(_)]));
        assert_eq!(received(&receiver), [&message.data[..]]);
    }
    assert_eq!(network.log.len(), 1 + 2 + 32);
    let first = network.log[1].data();
    assert_eq!(first, [0x20, 8, 0, 1, 2, 3, 4, 5]); // the second message
    let long = J1939Message::new(pgn(FAST), data(224));
    assert_eq!(network.nodes[0].send(&long), Err(J1939Error::TooLong));
}

#[test]
fn a_long_transfer_is_given_up_by_the_decoder() {
    let mut network = Network::new(&Config::default());
    let message = J1939Message::new(pgn(DIRECT), data(3000)).with_destination(0x90);
    network.nodes[0].send(&message).unwrap();
    network.run(|_| false);
    let limits = Limits::default().with_transfer_bytes(2000);
    let mut decoder = J1939Decoder::with_limits(limits);
    let mut texts = Vec::new();
    for frame in &network.log {
        let info = decoder
            .feed(&Message::new(frame.clone(), Timestamp::ZERO))
            .unwrap();
        assert!(info.payload.is_none());
        if info.to_string().contains("too long") {
            assert_eq!(info.confidence, Confidence::High);
            texts.push(info.to_string());
        }
    }
    assert_eq!(
        texts,
        ["J1939 C700 ETP.DT 80 to 90, P7: #286 (too long to put together)"]
    );
}

fn config() -> impl Strategy<Value = Config> {
    (any::<bool>(), 1_u8..=255).prop_map(|(fd, block)| {
        let config = Config::default().with_packets_per_block(block);
        if fd { config.with_fd(true) } else { config }
    })
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn any_length_arrives(
        config in config(),
        lens in prop::collection::vec(0..6000_usize, 1..4),
        kind in 0..3,
    ) {
        let mut network = Network::new(&config);
        let mut expected = Vec::new();
        for len in lens {
            let message = match kind {
                0 => J1939Message::new(pgn(DIRECT), data(len)).with_destination(0x90),
                1 => J1939Message::new(pgn(PUBLIC), data(len % 1786)),
                _ => J1939Message::new(pgn(FAST), data(len % 224)),
            };
            network.nodes[0].send(&message).unwrap();
            let [_, receiver] = network.run(|_| false);
            prop_assert_eq!(received(&receiver), [&message.data[..]]);
            expected.push(message.data);
        }
        // Short ones in a frame of their own are no payload.
        let is_long = |data: &Vec<u8>| data.len() > if config.fd { 60 } else { 8 };
        if kind < 2 {
            expected.retain(is_long);
        }
        prop_assert_eq!(network.decoded(), expected);
    }

    /// Whatever gets lost: the message arrives as it was, or both sides hear that it didn't, or
    /// the sender doesn't know that it did.
    #[test]
    fn nothing_arrives_damaged(
        config in config(),
        len in 61..6000_usize,
        lost in prop::collection::btree_set(0..300_usize, 0..4),
    ) {
        let mut network = Network::new(&config);
        let message = J1939Message::new(pgn(DIRECT), data(len)).with_destination(0x90);
        network.nodes[0].send(&message).unwrap();
        let mut count = 0;
        let [sender, receiver] = network.run(|_| {
            count += 1;
            lost.contains(&(count - 1))
        });
        prop_assert_eq!(sender.len(), 1);
        let messages = received(&receiver);
        prop_assert!(messages.iter().all(|data| *data == &message.data[..]));
        if matches!(sender[0], Event::Sent(_)) {
            prop_assert_eq!(messages.len(), 1);
        }
        for data in network.decoded() {
            prop_assert_eq!(&data, &message.data);
        }
    }

    #[test]
    fn any_frames(
        frames in prop::collection::vec(
            (any::<u32>(), 0..12_u8, prop::collection::vec(any::<u8>(), 0..=64)),
            0..200,
        ),
    ) {
        let mut node = node(1, 0x80, Config::default());
        let limits = Limits::default().with_transfers(3).with_total_bytes(500);
        let mut decoder = J1939Decoder::with_limits(limits).with_fast_packets([pgn(FAST)]);
        let mut now = MS;
        for (n, first, mut data) in frames {
            let destination = if n & 1 == 0 { 0x80 } else { 0xFF };
            let source = 0x90 + (n >> 1 & 1);
            let group = [0x25, 0x4D, 0x4E, 0xC7, 0xC8, 0xEB, 0xEC][(n >> 8) as usize % 7];
            let id = match n >> 28 {
                0 => 0x1800_0000 | FAST << 8 | source,
                _ => 0x1800_0000 | group << 16 | destination << 8 | source,
            };
            if let Some(byte) = data.first_mut() {
                // Mostly a control byte or packet number that means something
                *byte = [0, 1, 2, 3, 4, 15, 16, 20, 21, 22, 32, 255][usize::from(first)];
            }
            let id_ = id::extended(id).unwrap();
            let frame: Frame = match n >> 16 & 1 {
                0 => FdFrame::new(id_, &data).unwrap().into(),
                _ => DataFrame::new(id_, &data[..data.len().min(8)]).unwrap().into(),
            };
            node.on_frame(&frame, now);
            while node.poll_transmit(now).is_some() {}
            while node.poll_event().is_some() {}
            now += Duration::from_millis(u64::from(n >> 20 & 0xFF));
            node.on_timeout(now);
            if let Some(info) = decoder.feed(&Message::new(frame, Timestamp::ZERO)) {
                prop_assert!(!info.to_string().is_empty());
                info.fields();
            }
            prop_assert!(decoder.unfinished() <= 6);
        }
    }
}
