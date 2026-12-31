//! Diagnostics between others: TP 2.0, K-Line, KW1281 and GMLAN.

use std::time::Duration;

use canbus_core::decoder::{Confidence, Info};
use canbus_core::{DataFrame, Decoder, FdFrame, Frame, Message, Timestamp, id};
use canbus_uds::gmlan::{GmlanAddress, GmlanDecoder};
use canbus_uds::kw1281::Kw1281Decoder;
use canbus_uds::kwp::{KLineDecoder, KwpDecoder};
use canbus_uds::obd::ObdDecoder;
use canbus_uds::tp20::{Channel, Config, Tp20Decoder};
use proptest::prelude::*;

fn standard(id: u16, data: &[u8]) -> Message {
    let frame = DataFrame::new(id::standard(id).unwrap(), data).unwrap();
    Message::new(frame.into(), Timestamp::ZERO)
}

fn extended(id: u32, data: &[u8]) -> Message {
    let id = id::extended(id).unwrap();
    let frame: Frame = if data.len() > 8 {
        FdFrame::new(id, data).unwrap().into()
    } else {
        DataFrame::new(id, data).unwrap().into()
    };
    Message::new(frame, Timestamp::ZERO)
}

#[track_caller]
fn check(decoder: &mut dyn Decoder, msg: &Message, expected: &str) -> Info {
    let info = decoder.feed(msg).unwrap();
    assert_eq!(info.to_string(), expected);
    info
}

#[test]
fn k_line() {
    let mut decoder = KLineDecoder::new()
        .carrying(KwpDecoder::new())
        .carrying(ObdDecoder::new());
    let info = check(
        &mut decoder,
        &extended(0x0082_11F1, &[0x1A, 0x9B]),
        "K-Line F1 to 11: 1A 9B | KWP2000 ReadECUIdentification 9B",
    );
    assert_eq!(info.confidence, Confidence::Medium);
    // CAN FD has no 9 bytes, so there are zeros.
    let data = [0x5A, 0x9B, 1, 2, 3, 4, 5, 6, 7, 0, 0, 0];
    let info = check(
        &mut decoder,
        &extended(0x0089_F111, &data),
        "K-Line 11 to F1: 5A 9B 01 02 03 04 05 06 07 | KWP2000 ReadECUIdentification answer \
         9B: 01 02 03 04 05 06 07",
    );
    assert_eq!(info.payload.unwrap().len(), 9);
    // A header from before KWP2000
    check(
        &mut decoder,
        &extended(0x0048_6B10, &[0x41, 0x05, 0x7B]),
        "K-Line 10 to 6B: 41 05 7B | OBD-II current values: Coolant temperature: 83 °C",
    );
    assert!(decoder.feed(&extended(0x1882_11F1, &[1])).is_none());
    assert!(decoder.feed(&standard(1, &[1])).is_none());
}

#[test]
fn kw1281() {
    let mut decoder = Kw1281Decoder::new();
    for (id, data, expected) in [
        (0x1281_0017, &[0x07][..], "module 17: ReadFaultCodes"),
        (
            0x1281_0117,
            b"\xF6\xB1J0920905L ",
            "module 17: AsciiData: 1J0920905L",
        ),
        (
            0x1281_0017,
            &[0xFC, 0x01, 0xF4, 0x23, 0x02, 0x80, 0xA3],
            "module 17: FaultCodes: 00500 status 23, 00640 status A3",
        ),
        (
            0x1281_0017,
            &[0xFC, 0xFF, 0xFF, 0x88],
            "module 17: FaultCodes: none",
        ),
        (
            0x1281_0017,
            &[0xE7, 1, 200, 24],
            "module 17: GroupReadResponse: 960 /min",
        ),
        (0x1281_0017, &[0x29, 1], "module 17: GroupRead: 01"),
    ] {
        check(
            &mut decoder,
            &extended(id, data),
            &format!("KW1281 {expected}"),
        );
    }
    assert!(decoder.feed(&extended(0x1282_0017, &[9])).is_none());
    assert!(decoder.feed(&extended(0x1281_0017, &[])).is_none());
}

#[test]
fn gmlan() {
    let mut decoder = GmlanDecoder::new([GmlanAddress::from_request(0x241).unwrap()]);
    for (id, data, expected) in [
        (
            0x241,
            &[2, 0x1A, 0x90][..],
            "ISO-TP SF (2 B): 1A 90 | GMLAN ReadDataByIdentifier 90",
        ),
        (
            0x641,
            &[3, 0x7F, 0x1A, 0x31],
            "ISO-TP SF (3 B): 7F 1A 31 | GMLAN ReadDataByIdentifier refused: requestOutOfRange",
        ),
        (
            0x101,
            &[0xFE, 1, 0x3E],
            "ISO-TP [FE] SF (1 B): 3E | GMLAN TesterPresent",
        ),
        (
            0x541,
            &[0x81, 0x01, 0x23, 0x04, 0x12],
            "GMLAN fault code P0123-04, status 12",
        ),
        (0x541, &[0x81, 0, 0, 0, 0xFF], "GMLAN end of fault codes"),
        (0x541, &[0x05, 1, 2], "GMLAN packet 05: 01 02"),
    ] {
        check(&mut decoder, &standard(id, data), expected);
    }
    // Of nobody
    assert!(decoder.feed(&standard(0x242, &[2, 0x1A, 0x90])).is_none());
    let mut usual = GmlanDecoder::usual();
    assert!(usual.feed(&standard(0x7E8, &[2, 0x5A, 0x90])).is_some());
}

/// All frames between a tester and a module that send these messages in turns.
fn conversation(messages: &[Vec<u8>], block_size: u8) -> Vec<Frame> {
    let config = || Config::default().with_block_size(block_size);
    let mut sides = [
        Channel::open(1, config()).unwrap(),
        Channel::module(1, 0x740, config()).unwrap(),
    ];
    let mut messages = messages.iter().enumerate();
    let mut log = Vec::new();
    let mut now = Duration::ZERO;
    let mut idle = 0;
    // As long as nothing is sent, for a short time only, so that no tests are.
    while idle < 20 {
        now += Duration::from_millis(5);
        idle += 1;
        for from in 0..2 {
            while let Some(frame) = sides[from].poll_transmit(now) {
                sides[1 - from].on_frame(&frame, now);
                log.push(frame);
                idle = 0;
            }
        }
        if idle > 2 && sides[0].is_open() {
            if let Some((turn, message)) = messages.next() {
                sides[turn % 2].send(message).unwrap();
            }
        }
    }
    sides[0].close();
    log.extend(std::iter::from_fn(|| sides[0].poll_transmit(now)));
    log
}

#[test]
fn tp20() {
    let frames = conversation(
        &[vec![0x1A, 0x9B], [&[0x5A, 0x9B][..], &[7; 9]].concat()],
        15,
    );
    let mut decoder = Tp20Decoder::new().carrying(KwpDecoder::new());
    let msgs = frames
        .iter()
        .map(|f| Message::new(f.clone(), Timestamp::ZERO));
    let texts: Vec<_> = msgs
        .map(|msg| decoder.feed(&msg).unwrap().to_string())
        .collect();
    let expected = [
        "channel to module 01?",
        "channel to module 01: 740, and back 300",
        "to module 01: parameters?",
        "from module 01: parameters",
        "to module 01: message (2 B): 1A 9B | KWP2000 ReadECUIdentification 9B",
        "from module 01: confirmed, next #1",
        "from module 01: #0",
        "from module 01: message (11 B): 5A 9B 07 07 07 07 07 07 07 07 07 | KWP2000 \
         ReadECUIdentification answer 9B: 07 07 07 07 07 07 07 07 07",
        "to module 01: confirmed, next #2",
        "to module 01: disconnect",
    ];
    let expected: Vec<_> = expected
        .iter()
        .map(|text| format!("TP 2.0 {text}"))
        .collect();
    assert_eq!(texts, expected);
    decoder.reset();
    // Without the opening, nothing is known.
    assert!(
        decoder
            .feed(&standard(0x740, &[0x10, 0, 1, 0x3E]))
            .is_none()
    );
    check(
        &mut decoder,
        &standard(0x203, &[0, 0xD8, 0, 0x10, 0, 0x10, 1]),
        "TP 2.0 module 03 refused a channel: D8",
    );
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn tp20_messages_are_put_together(
        messages in prop::collection::vec(prop::collection::vec(any::<u8>(), 1..400), 1..5),
        block_size in 1_u8..16,
    ) {
        let mut decoder = Tp20Decoder::new();
        let frames = conversation(&messages, block_size);
        let infos = frames.into_iter().map(|f| decoder.feed(&Message::new(f, Timestamp::ZERO)));
        let found: Vec<_> = infos.filter_map(|info| info?.payload).collect();
        prop_assert_eq!(found, messages);
    }

    #[test]
    fn any_data(
        frames in prop::collection::vec((any::<u32>(), prop::collection::vec(any::<u8>(), 0..=8)), 0..300),
    ) {
        let mut decoders: [Box<dyn Decoder>; 4] = [
            Box::new(Tp20Decoder::new().carrying(KwpDecoder::new())),
            Box::new(KLineDecoder::new().carrying(KwpDecoder::new()).carrying(ObdDecoder::new())),
            Box::new(Kw1281Decoder::new()),
            Box::new(GmlanDecoder::usual()),
        ];
        for decoder in &mut decoders {
            // So that there is a channel
            decoder.feed(&standard(0x201, &[0, 0xD0, 0, 3, 0x40, 7, 1]));
        }
        for (n, data) in frames {
            let msg = match n % 6 {
                0 => standard(0x300, &data),
                1 => standard(0x740, &data),
                2 => standard((n >> 21) as u16, &data),
                3 => extended(0x1281_0000 | n >> 23, &data),
                4 => extended(n >> 8, &data),
                _ => standard(0x541, &data),
            };
            for decoder in &mut decoders {
                if let Some(info) = decoder.feed(&msg) {
                    prop_assert!(!info.to_string().is_empty());
                    info.layers().for_each(|layer| drop(layer.fields()));
                }
            }
        }
    }
}
