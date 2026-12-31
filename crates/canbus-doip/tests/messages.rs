//! The messages, without a network.

use canbus_doip::{
    ActivationCode, ActivationType, Announcement, Assembler, DiagnosticNackCode, EntityStatus,
    Identification, Message, NackCode, NodeType, PowerMode, Version,
};
use proptest::prelude::*;

fn all() -> Vec<Message> {
    let mut announcement =
        Announcement::new("WVWZZZ1JZXW000001", 0x1000).with_eid([1, 2, 3, 4, 5, 6]);
    let old = Message::Announcement(announcement);
    announcement.sync_status = Some(0x10);
    let mut status = EntityStatus::new(NodeType::NODE, 4, 1);
    let old_status = Message::Status(status);
    status.max_data_size = Some(4095);
    let activation = |oem| Message::ActivationRequest {
        source: 0x0E00,
        kind: ActivationType::CENTRAL_SECURITY,
        oem,
    };
    let activated = |oem| Message::ActivationResponse {
        tester: 0x0E00,
        entity: 0x1000,
        code: ActivationCode::ACTIVATED,
        oem,
    };
    vec![
        Message::Nack(NackCode::TOO_LARGE),
        Message::IdentificationRequest(Identification::All),
        Message::IdentificationRequest(Identification::Eid([9; 6])),
        Message::IdentificationRequest(Identification::Vin([b'V'; 17])),
        old,
        Message::Announcement(announcement),
        activation(None),
        activation(Some([1, 2, 3, 4])),
        activated(None),
        activated(Some([1, 2, 3, 4])),
        Message::AliveRequest,
        Message::AliveResponse(0x0E01),
        Message::StatusRequest,
        old_status,
        Message::Status(status),
        Message::PowerModeRequest,
        Message::PowerMode(PowerMode::READY),
        Message::Diagnostic {
            source: 0x0E00,
            target: 0x1001,
            data: vec![0x22, 0xF1, 0x90],
        },
        Message::DiagnosticAck {
            source: 0x1001,
            target: 0x0E00,
        },
        Message::DiagnosticNack {
            source: 0x1001,
            target: 0x0E00,
            code: DiagnosticNackCode::UNREACHABLE,
        },
        Message::Other {
            kind: 0xF001,
            payload: vec![1, 2],
        },
    ]
}

#[test]
fn bytes() {
    let message = Message::Diagnostic {
        source: 0x0E00,
        target: 0x1001,
        data: vec![0x3E, 0x00],
    };
    let bytes = [2, 0xFD, 0x80, 1, 0, 0, 0, 6, 0x0E, 0, 0x10, 1, 0x3E, 0];
    assert_eq!(message.encode(Version::V2012), bytes);
}

#[test]
fn there_and_back_however_they_are_split() {
    let messages = all();
    let stream: Vec<u8> = messages
        .iter()
        .flat_map(|m| m.encode(Version::V2019))
        .collect();
    for size in [1, 2, 3, 7, 8, 9, 50, stream.len()] {
        let mut assembler = Assembler::new(100);
        let mut found = Vec::new();
        for piece in stream.chunks(size) {
            assembler.push(piece);
            while let Some((version, message)) = assembler.next_message().unwrap() {
                assert_eq!(version, Version::V2019);
                found.push(message);
            }
        }
        assert_eq!(found, messages, "in pieces of {size}");
    }
}

#[test]
fn what_is_refused() {
    let decode = |bytes: &[u8]| Message::decode(bytes).unwrap_err();
    assert_eq!(
        decode(&[2, 2, 0, 1, 0, 0, 0, 0]),
        NackCode::INCORRECT_PATTERN
    );
    assert_eq!(
        decode(&[9, 0xF6, 0, 1, 0, 0, 0, 0]),
        NackCode::INCORRECT_PATTERN
    );
    // Shorter than it says, an empty diagnostic message, and data where there is none.
    for bytes in [
        &[2, 0xFD, 0, 1][..],
        &[2, 0xFD, 0x80, 1, 0, 0, 0, 9, 1, 2],
        &[2, 0xFD, 0x80, 1, 0, 0, 0, 4, 1, 2, 3, 4],
        &[2, 0xFD, 0, 1, 0, 0, 0, 1, 1],
    ] {
        assert_eq!(decode(bytes), NackCode::INVALID_LENGTH);
    }
    let mut assembler = Assembler::new(1000);
    assembler.push(&[2, 0xFD, 0x80, 1, 0xFF, 0xFF, 0xFF, 0xFF]);
    assert_eq!(assembler.next_message(), Err(NackCode::TOO_LARGE));
}

#[test]
fn a_vin_that_is_not_set() {
    let mut announcement = Announcement::new("", 1);
    assert_eq!(announcement.vin(), "");
    announcement.vin = [0xFF; 17];
    assert_eq!(announcement.vin(), "");
    announcement.vin = *b"WVWZZZ1JZXW000001";
    assert_eq!(announcement.vin(), "WVWZZZ1JZXW000001");
}

proptest! {
    #[test]
    fn nonsense_does_no_harm(bytes: Vec<u8>, kind: u16, payload: Vec<u8>) {
        let _ = Message::decode(&bytes);
        let mut assembler = Assembler::new(64);
        assembler.push(&bytes);
        let _ = assembler.next_message();

        // With a header that is right.
        let encoded = Message::Other { kind, payload }.encode(Version::V2012);
        if let Ok((_, message)) = Message::decode(&encoded) {
            // What was understood means the same when sent on.
            let again = Message::decode(&message.encode(Version::V2012));
            prop_assert_eq!(again.unwrap().1, message);
        }
    }
}
