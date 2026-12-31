//! J1939 between others: what `Node` sends, damaged traffic, and any data at all.

use std::time::Duration;

use canbus_core::decoder::{Confidence, Limits};
use canbus_core::{DataFrame, Decoder as _, Frame, Message, Timestamp, id};
use canbus_j1939::{Config, J1939Decoder, J1939Message, Name, Node, Pgn};
use proptest::prelude::*;

fn msg(id: u32, data: &[u8]) -> Message {
    let frame = DataFrame::new(id::extended(id).unwrap(), data).unwrap();
    Message::new(frame.into(), Timestamp::ZERO)
}

fn node(name: u64, address: u8) -> Node {
    let config = Config::default().with_address(address);
    let mut node = Node::new(Name::from_raw(name), config).unwrap();
    while node.poll_transmit(Duration::ZERO).is_some() {}
    node.on_timeout(Duration::from_millis(250));
    node
}

/// All frames of a message from 80 to 90 or all. Of those that `lose` says, 90 gets none.
fn conversation(message: &J1939Message, mut lose: impl FnMut(&Frame) -> bool) -> Vec<Frame> {
    let mut nodes = [node(1, 0x80), node(2, 0x90)];
    let mut now = Duration::from_secs(1);
    let mut log = Vec::new();
    nodes[0].send(message).unwrap();
    for _ in 0..20_000 {
        for from in 0..2 {
            while let Some(frame) = nodes[from].poll_transmit(now) {
                if !lose(&frame) {
                    nodes[1 - from].on_frame(&frame, now);
                }
                log.push(frame);
            }
        }
        now += Duration::from_millis(1);
        for node in &mut nodes {
            node.on_timeout(now);
        }
        if nodes.iter().all(|n| n.next_wakeup().is_none()) {
            break;
        }
    }
    log
}

fn payloads(decoder: &mut J1939Decoder, frames: &[Frame]) -> Vec<Vec<u8>> {
    let msgs = frames
        .iter()
        .map(|f| Message::new(f.clone(), Timestamp::ZERO));
    let infos = msgs.map(|msg| decoder.feed(&msg).unwrap());
    infos.filter_map(|info| info.payload).collect()
}

#[test]
fn texts() {
    let mut decoder = J1939Decoder::new();
    let mut check = |id, data: &[u8], text: &str| {
        let info = decoder.feed(&msg(id, data)).unwrap();
        assert_eq!(info.to_string(), format!("J1939 {text}"));
        info
    };
    let info = check(0x0CF0_0400, &[1, 2], "F004 00 to all, P3: 01 02");
    assert_eq!(info.confidence, Confidence::Low);
    check(
        0x18EE_FF80,
        &0xA308_0537_FFE1_2345_u64.to_le_bytes(),
        "EE00 Address Claimed 80 to all, P6: NAME A3080537FFE12345",
    );
    check(
        0x18E8_FF00,
        &[1, 0xFF, 0xFF, 0xFF, 0xF9, 0xEC, 0xFE, 0],
        "E800 Acknowledgment 00 to all, P6: NACK for FEEC Vehicle Identification",
    );
    let info = check(
        0x18FE_CA00,
        &[0x04, 0xFF, 0x6E, 0x00, 0x03, 0x05, 0xFF, 0xFF],
        "FECA DM1 00 to all, P6: lamps amber warning, SPN 110 FMI 3 (5x)",
    );
    assert_eq!(info.field("spn"), Some(110_u32.into()));
    check(
        0x18FE_CA00,
        &[0, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF],
        "FECA DM1 00 to all, P6: no faults",
    );
    check(
        0x1CEC_FF00,
        &[32, 9, 0, 2, 0xFF, 0xEC, 0xFE, 0],
        "EC00 TP.CM 00 to all, P7: BAM 9 B in 2 packets for FEEC Vehicle Identification",
    );
    check(
        0x1CEB_FF00,
        b"\x01WVWZZZ1",
        "EB00 TP.DT 00 to all, P7: #1/2",
    );
    let info = check(
        0x1CEB_FF00,
        b"\x02A*\xFF\xFF\xFF\xFF\xFF",
        "EB00 TP.DT 00 to all, P7: #2, complete FEEC Vehicle Identification (9 B): \"WVWZZZ1A*\"",
    );
    assert_eq!(info.payload.as_deref(), Some(&b"WVWZZZ1A*"[..]));
    assert_eq!(info.field("pgn"), Some(0xFEEC_u32.into()));
    check(
        0x1CEB_FF00,
        &[3; 8],
        "EB00 TP.DT 00 to all, P7: #3 (no transfer in progress)",
    );
    // Not a connection management frame
    check(0x1CEC_FF00, &[99], "EC00 TP.CM 00 to all, P7: 63");

    let frame = DataFrame::new(id::standard(1).unwrap(), &[]).unwrap();
    assert!(
        decoder
            .feed(&Message::new(frame.into(), Timestamp::ZERO))
            .is_none()
    );
}

#[test]
fn wrong_lengths_are_not_followed() {
    let mut decoder = J1939Decoder::new();
    for (len, packets) in [(5_u16, 1), (1785, 3), (2000, 255), (u16::MAX, 255)] {
        let [low, high] = len.to_le_bytes();
        decoder.feed(&msg(
            0x1CEC_FF00,
            &[32, low, high, packets, 0xFF, 0xEC, 0xFE, 0],
        ));
        assert_eq!(decoder.unfinished(), 0);
    }
}

fn message() -> impl Strategy<Value = J1939Message> {
    (prop::collection::vec(any::<u8>(), 9..700), any::<bool>()).prop_map(|(data, direct)| {
        let message = J1939Message::new(Pgn::new(0xEF00).unwrap(), data);
        if direct {
            message.with_destination(0x90)
        } else {
            message
        }
    })
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn what_a_node_sends_is_put_together(message in message()) {
        let frames = conversation(&message, |_| false);
        let mut decoder = J1939Decoder::new();
        prop_assert_eq!(payloads(&mut decoder, &frames), [message.data]);
        prop_assert_eq!(decoder.unfinished(), 0);
    }

    /// The receiver asks for them again, which the decoder follows.
    #[test]
    fn repeated_packets(message in message(), lost in 1_u8..100) {
        let mut once = true;
        let frames = conversation(&message, |frame| {
            let is_it = matches!(frame.data(), [n, ..] if *n == lost)
                && frame.id() == Some(id::extended(0x1CEB_9080).unwrap());
            is_it && core::mem::take(&mut once)
        });
        let found = payloads(&mut J1939Decoder::new(), &frames);
        // Without the last packet of a block, the receiver gives up.
        let aborted = frames.iter().any(|f| {
            f.id() == Some(id::extended(0x1CEC_8090).unwrap()) && f.data()[0] == 255
        });
        if aborted && found.is_empty() {
            return Ok(());
        }
        prop_assert_eq!(&found[0], &message.data);
    }

    #[test]
    fn any_data(
        frames in prop::collection::vec((any::<u32>(), prop::collection::vec(any::<u8>(), 0..=8)), 0..300),
    ) {
        let limits = Limits::default().with_transfers(3).with_total_bytes(100);
        let mut decoder = J1939Decoder::with_limits(limits);
        for (n, data) in frames {
            // Mostly the transport protocol, between a few nodes
            let id = match n % 4 {
                0 => n & 0x1FFF_FFFF,
                kind => 0x1CEB_0000 | (kind / 2) << 16 | (n >> 8 & 3) << 8 | n >> 16 & 3,
            };
            if let Some(info) = decoder.feed(&msg(id, &data)) {
                prop_assert!(!info.to_string().is_empty());
                info.fields();
            }
            prop_assert!(decoder.unfinished() <= 3);
        }
    }
}
