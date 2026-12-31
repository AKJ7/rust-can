//! What is in messages: fault codes, and J1587.
#![cfg(all(feature = "diagnostics", feature = "j1587"))]

use canbus_j1939::j1587::{J1587Message, Parameter};
use canbus_j1939::{
    DiagnosticMessage, Fault, Flash, J1939Error, J1939Message, Lamp, LampState, Pgn,
};
use proptest::prelude::*;

/// The bytes are those of an example in the documentation of can-j1939.
#[test]
fn lamps_and_faults() {
    let message = DiagnosticMessage::decode(&[0x44, 0xDF, 0x6E, 0, 0xE3, 0x85, 1, 0, 0, 1]);
    let message = message.unwrap();
    let lamps = message.lamps;
    assert_eq!(lamps.malfunction, Lamp::ON);
    assert_eq!(lamps.red_stop.state, LampState::Off);
    assert_eq!(lamps.red_stop.flash, Flash::Fast);
    assert_eq!(
        lamps.on().collect::<Vec<_>>(),
        ["malfunction", "amber warning"]
    );
    let [first, second] = message.faults[..] else {
        panic!("{message:?}");
    };
    assert_eq!(
        (first.spn, first.failure_mode, first.count),
        (0x7_006E, 3, 5)
    );
    assert!(first.old_format);
    assert_eq!(
        first.failure_text(),
        Some("voltage too high, or shorted to high")
    );
    assert_eq!(second, Fault::new(1, 0, 1));
}

#[test]
fn no_faults() {
    let none = DiagnosticMessage::default();
    let data = none.encode().unwrap();
    assert_eq!(data, [0, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF]);
    assert_eq!(none.to_string(), "no faults");
    for data in [
        &data[..],
        &[0, 0xFF],
        &[0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
    ] {
        assert_eq!(DiagnosticMessage::decode(data).as_ref(), Some(&none));
    }
    assert_eq!(DiagnosticMessage::decode(&[0]), None);
    let other = J1939Message::new(Pgn::REQUEST, data);
    assert_eq!(DiagnosticMessage::from_message(&other), None);
}

#[test]
fn numbers_out_of_range() {
    for fault in [
        Fault::new(0x8_0000, 0, 0),
        Fault::new(1, 32, 0),
        Fault::new(1, 0, 128),
    ] {
        let message = DiagnosticMessage {
            faults: vec![fault],
            ..DiagnosticMessage::default()
        };
        assert_eq!(message.encode(), Err(J1939Error::InvalidFault));
    }
}

#[test]
fn j1587_parameters() {
    let bytes = [84, 100, 245, 4, 1, 2, 3, 4, 255, 5, 9, 254, 128, 1, 2];
    let message = J1587Message::decode(136, &bytes);
    let expected = J1587Message::new(136)
        .with(Parameter::new(84, [100]))
        .with(Parameter::new(245, [1, 2, 3, 4]))
        .with(Parameter::new(261, [9]))
        .with(Parameter::new(254, [128, 1, 2]));
    assert_eq!(message, expected);
    assert_eq!(expected.encode().unwrap(), bytes);
    assert_eq!(
        message.to_string(),
        "MID 136 Brakes, Power Unit (ABS): PID 84 Road Speed 50 mph, \
         PID 245 Total Vehicle Distance 01 02 03 04, PID 261 09, PID 254 80 01 02"
    );
    let cut = J1587Message::decode(5, &[190, 1]);
    assert_eq!((cut.parameters.len(), &cut.rest[..]), (0, &[190, 1][..]));
    assert_eq!(cut.to_string(), "MID 5, incomplete: BE 01");
    for wrong in [
        Parameter::new(84, [1, 2]),
        Parameter::new(255, []),
        Parameter::new(512, [1]),
    ] {
        let error = J1939Error::InvalidParameter(wrong.pid);
        assert_eq!(J1587Message::new(1).with(wrong).encode(), Err(error));
    }
}

proptest! {
    #[test]
    fn faults_survive(
        lamps in any::<[u8; 2]>(),
        faults in prop::collection::vec((1..0x7_FFFF_u32, 0..32_u8, 0..128_u8), 0..50),
    ) {
        let mut message = DiagnosticMessage::decode(&lamps).unwrap();
        message.faults = faults.iter().map(|&(spn, mode, count)| Fault::new(spn, mode, count)).collect();
        let data = message.encode().unwrap();
        prop_assert_eq!(&data[..2], &lamps);
        prop_assert_eq!(DiagnosticMessage::decode(&data), Some(message));
    }

    #[test]
    fn any_j1587_message(mid: u8, data in prop::collection::vec(any::<u8>(), 0..40)) {
        let message = J1587Message::decode(mid, &data);
        prop_assert_eq!(message.encode().unwrap(), data);
        message.to_string();
    }
}
