//! Decoding the kernel's CAN error messages (`linux/can/error.h`), which `SocketCAN`
//! delivers as frames and socketcand by their class alone.

use crate::{ControllerState, ErrorClass, ErrorFrame, ProtocolViolation};

const COUNTERS: u32 = 0x200;

/// The error in a message of the given class (`CAN_ERR_*`) and data.
pub(crate) fn decode(class: u32, data: [u8; 8]) -> ErrorFrame {
    // The first nine classes have the same values here.
    #[allow(clippy::cast_possible_truncation)] // masked
    let mut error = ErrorFrame::new(ErrorClass::from_bits_truncate((class & 0x1FF) as u16));

    if error.class.contains(ErrorClass::LOST_ARBITRATION) && data[0] != 0 {
        error.arbitration_lost_bit = Some(data[0]);
    }
    if error.class.contains(ErrorClass::CONTROLLER) {
        let status = data[1];
        error.class.set(ErrorClass::RX_OVERFLOW, status & 0x01 != 0);
        error.class.set(ErrorClass::TX_OVERFLOW, status & 0x02 != 0);
        error.controller_state = if status & 0x30 != 0 {
            Some(ControllerState::Passive)
        } else if status & 0x0C != 0 {
            Some(ControllerState::Warning)
        } else if status & 0x40 != 0 {
            Some(ControllerState::Active)
        } else {
            None
        };
    }
    if error.class.contains(ErrorClass::BUS_OFF) {
        error.controller_state = Some(ControllerState::BusOff);
    }
    if error.class.contains(ErrorClass::PROTOCOL) {
        error.protocol_violation = Some(violation(data[2], data[3]));
    }
    if class & COUNTERS != 0 {
        error.tx_error_count = Some(data[6]);
        error.rx_error_count = Some(data[7]);
    }
    error
}

fn violation(kind: u8, location: u8) -> ProtocolViolation {
    // The most specific first: drivers may set `BIT` along with `BIT0`.
    for (bit, violation) in [
        (0x08, ProtocolViolation::Bit0),
        (0x10, ProtocolViolation::Bit1),
        (0x01, ProtocolViolation::Bit),
        (0x04, ProtocolViolation::Stuff),
        (0x02, ProtocolViolation::Form),
        (0x20, ProtocolViolation::Overload),
    ] {
        if kind & bit != 0 {
            return violation;
        }
    }
    // CRC and acknowledgement errors are only told by where they happened.
    match location {
        0x08 | 0x18 => ProtocolViolation::Crc,
        0x19 | 0x1B => ProtocolViolation::Ack,
        _ => ProtocolViolation::Unspecified,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn controller_problems() {
        let e = decode(0x204, [0, 0x08, 0, 0, 0, 0, 97, 3]);
        assert_eq!(e.class, ErrorClass::CONTROLLER);
        assert_eq!(e.controller_state, Some(ControllerState::Warning));
        assert_eq!((e.tx_error_count, e.rx_error_count), (Some(97), Some(3)));

        let e = decode(0x4, [0, 0x21, 0, 0, 0, 0, 9, 9]);
        assert_eq!(e.class, ErrorClass::CONTROLLER | ErrorClass::RX_OVERFLOW);
        assert_eq!(e.controller_state, Some(ControllerState::Passive));
        assert_eq!(e.tx_error_count, None);

        let e = decode(0x40, [0; 8]);
        assert_eq!(e.controller_state, Some(ControllerState::BusOff));
    }

    #[test]
    fn protocol_violations() {
        let of = |kind, location| {
            decode(0x88, [0, 0, kind, location, 0, 0, 0, 0])
                .protocol_violation
                .unwrap()
        };
        assert_eq!(of(0x04, 0), ProtocolViolation::Stuff);
        assert_eq!(of(0x90, 0), ProtocolViolation::Bit1);
        assert_eq!(of(0, 0x08), ProtocolViolation::Crc);
        assert_eq!(of(0, 0x19), ProtocolViolation::Ack);
        assert_eq!(of(0, 0), ProtocolViolation::Unspecified);
        // The class alone, as socketcand sends it.
        assert_eq!(decode(0x2, [0; 8]).arbitration_lost_bit, None);
        assert_eq!(
            decode(0x2, [5, 0, 0, 0, 0, 0, 0, 0]).arbitration_lost_bit,
            Some(5)
        );
    }
}
