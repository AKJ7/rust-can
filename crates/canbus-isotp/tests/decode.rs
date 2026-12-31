//! ISO-TP between others: what `Link` sends, damaged traffic, and any data at all.

use std::time::Duration;

use canbus_core::decoder::{Confidence, Info, Limits};
use canbus_core::{DataFrame, Decoder as _, FdFrame, Frame, Id, Message, Timestamp, id};
use canbus_isotp::{Address, Config, Format, IsoTpDecoder, Link};
use proptest::prelude::*;

fn std_id(raw: u16) -> Id {
    id::standard(raw).unwrap()
}

fn msg(frame: Frame) -> Message {
    Message::new(frame, Timestamp::ZERO)
}

fn data(id: u16, data: &[u8]) -> Message {
    msg(DataFrame::new(std_id(id), data).unwrap().into())
}

/// All frames of a message from one side to the other.
fn conversation(address: Address, back: Address, config: &Config, message: &[u8]) -> Vec<Frame> {
    let mut sender = Link::new(address, config.clone()).unwrap();
    let mut receiver = Link::new(back, config.clone()).unwrap();
    let mut now = Duration::ZERO;
    let mut log = Vec::new();
    sender.send(message).unwrap();
    while sender.is_sending() || receiver.is_receiving() {
        now += Duration::from_millis(1);
        while let Some(frame) = sender.poll_transmit(now) {
            receiver.on_frame(&frame, now);
            log.push(frame);
        }
        while let Some(frame) = receiver.poll_transmit(now) {
            sender.on_frame(&frame, now);
            log.push(frame);
        }
    }
    log
}

fn payloads(decoder: &mut IsoTpDecoder, frames: &[Frame]) -> Vec<Vec<u8>> {
    let infos = frames.iter().map(|f| decoder.feed(&msg(f.clone())));
    infos.filter_map(|info| info?.payload).collect()
}

#[test]
fn texts_and_fields() {
    let mut decoder = IsoTpDecoder::new();
    let mut text = |bytes: &[u8]| decoder.feed(&data(0x7E8, bytes)).map(|i| i.to_string());
    let some = |text: &str| Some(text.to_owned());
    assert_eq!(
        text(&[3, 0x22, 0xF1, 0x90, 0xCC]),
        some("ISO-TP SF (3 B): 22 F1 90")
    );
    assert_eq!(
        text(&[0x10, 10, 1, 2, 3, 4, 5, 6]),
        some("ISO-TP FF (total 10 B)")
    );
    assert_eq!(
        text(&[0x30, 8, 0xF1]),
        some("ISO-TP FC CTS BS=8 STmin=0xf1")
    );
    assert_eq!(
        text(&[0x21, 7, 8, 9, 10, 0xCC]),
        some("ISO-TP complete (10 B): 01 02 03 04 05 06 07 08 09 0A")
    );
    assert_eq!(
        text(&[0x22, 0]),
        some("ISO-TP CF sn=2 (no transfer in progress)")
    );
    text(&[0x10, 30, 1, 2, 3, 4, 5, 6]);
    assert_eq!(
        text(&[0x21, 0, 0, 0, 0, 0, 0, 0]),
        some("ISO-TP CF sn=1 (13/30 B)")
    );
    assert_eq!(
        text(&[0x23, 0, 0, 0, 0, 0, 0, 0]),
        some("ISO-TP CF sn=3 (expected 2, transfer aborted)")
    );
    for nothing in [&[][..], &[0, 1], &[0x40, 1], &[0x35, 0, 0], &[9, 1]] {
        assert_eq!(text(nothing), None, "{nothing:02X?}");
    }

    let info = decoder.feed(&data(1, &[2, 0x3E, 0])).unwrap();
    assert_eq!(info.field("length"), Some(2_u8.into()));
    assert_eq!(info.field("type"), Some("SF".into()));
    assert_eq!(info.confidence, Confidence::Low);
}

#[test]
fn channels_and_addresses_are_apart() {
    let mut decoder = IsoTpDecoder::new();
    let first = |n| data(1, &[0x10, 9, n, n, n, n, n, n]);
    let last = |n| data(1, &[0x21, n, n, n]);
    decoder.feed(&first(1).with_channel("a"));
    decoder.feed(&first(2).with_channel("b"));
    let mut end = |n, channel| {
        decoder
            .feed(&last(n).with_channel(channel))
            .unwrap()
            .payload
    };
    assert_eq!(end(1, "a"), Some(vec![1; 9]));
    assert_eq!(end(2, "b"), Some(vec![2; 9]));

    let mut decoder = IsoTpDecoder::new().with_address_byte();
    for address in [0xF1, 0x10] {
        decoder.feed(&data(1, &[address, 0x10, 8, 1, 2, 3, 4, 5]));
    }
    let info = decoder.feed(&data(1, &[0x10, 0x21, 6, 7, 8])).unwrap();
    assert_eq!(
        info.to_string(),
        "ISO-TP [10] complete (8 B): 01 02 03 04 05 06 07 08"
    );
    assert_eq!(decoder.unfinished(), 1);
    decoder.reset();
    assert_eq!(decoder.unfinished(), 0);
}

#[test]
fn announced_lengths_take_no_memory() {
    let limits = Limits::default().with_transfer_bytes(100);
    let mut decoder = IsoTpDecoder::with_limits(limits);
    let huge = [0x10, 0, 0xFF, 0xFF, 0xFF, 0xFF, 1, 2];
    let info = decoder.feed(&data(1, &huge)).unwrap();
    assert_eq!(info.to_string(), "ISO-TP FF (total 4294967295 B, too long)");
    assert_eq!(decoder.unfinished(), 0);
}

fn parts() -> impl Strategy<Value = (Vec<u8>, bool, bool)> {
    let message = prop::collection::vec(any::<u8>(), 1..600);
    (message, any::<bool>(), any::<bool>())
}

proptest! {
    #[test]
    fn what_a_link_sends_is_put_together((message, is_fd, extended) in parts()) {
        let config = if is_fd {
            Config::default().with_format(Format::Fd { max_len: 64, brs: true })
        } else {
            Config::default()
        };
        let (a, b) = (std_id(0x7E0), std_id(0x7E8));
        let (address, back) = if extended {
            (Address::extended(a, b, 1, 2), Address::extended(b, a, 2, 1))
        } else {
            (Address::normal(a, b), Address::normal(b, a))
        };
        let frames = conversation(address, back, &config, &message);
        let mut decoder = IsoTpDecoder::new();
        if extended {
            decoder = decoder.with_address_byte();
        }
        prop_assert_eq!(payloads(&mut decoder, &frames), [message]);
        prop_assert_eq!(decoder.unfinished(), 0);
    }

    /// A message with a gap is never returned.
    #[test]
    fn lost_frames((message, _, _) in parts(), lost in any::<prop::sample::Index>()) {
        let (a, b) = (std_id(0x7E0), std_id(0x7E8));
        let config = Config::default();
        let mut frames =
            conversation(Address::normal(a, b), Address::normal(b, a), &config, &message);
        let lost = frames.remove(lost.index(frames.len()));
        let found = payloads(&mut IsoTpDecoder::new(), &frames);
        // Flow control doesn't matter.
        if lost.id() == Some(a) {
            prop_assert!(found.is_empty());
        } else {
            prop_assert_eq!(found, [message]);
        }
    }

    #[test]
    fn any_data(
        frames in prop::collection::vec(
            (0_u16..4, prop::collection::vec(any::<u8>(), 0..=64)), 0..200),
    ) {
        let limits = Limits::default()
            .with_transfers(3)
            .with_transfer_bytes(200)
            .with_total_bytes(300);
        let mut decoder = IsoTpDecoder::with_limits(limits);
        for (id, bytes) in frames {
            let len = (0..=bytes.len()).rev().find(|len| FdFrame::new(std_id(id), &bytes[..*len]).is_ok());
            let frame = FdFrame::new(std_id(id), &bytes[..len.unwrap()]).unwrap();
            let info: Option<Info> = decoder.feed(&msg(frame.into()));
            if let Some(info) = info {
                prop_assert!(info.payload.as_ref().is_none_or(|p| p.len() <= 200));
                prop_assert!(!info.to_string().is_empty());
                info.fields();
            }
            prop_assert!(decoder.unfinished() <= 3);
        }
    }
}
