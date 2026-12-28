//! The Linux kernel's CAN error messages (`linux/can/error.h`). `SocketCAN` delivers them
//! as frames, socketcand by their class alone, and candump logs contain them.

use crate::error_frame::{ControllerState, ErrorClass, ErrorFrame, ProtocolViolation};

const COUNTERS: u32 = 0x200;

impl ErrorFrame {
    /// The error in a Linux error message, of the given class (`CAN_ERR_*`) and data.
    pub fn from_linux(class: u32, data: [u8; 8]) -> Self {
        decode(class, data)
    }

    /// The class (`CAN_ERR_*`) and data of the Linux error message that says the same.
    /// An error that says nothing becomes `CAN_ERR_BUSERROR`.
    pub fn to_linux(&self) -> (u32, [u8; 8]) {
        encode(self)
    }
}

fn encode(error: &ErrorFrame) -> (u32, [u8; 8]) {
    let mut class = error.class;
    let mut data = [0; 8];
    if class.contains(ErrorClass::LOST_ARBITRATION) {
        data[0] = error.arbitration_lost_bit.unwrap_or(0);
    }
    if class.contains(ErrorClass::RX_OVERFLOW) {
        data[1] |= 0x01;
    }
    if class.contains(ErrorClass::TX_OVERFLOW) {
        data[1] |= 0x02;
    }
    match error.controller_state {
        Some(ControllerState::Active) => data[1] |= 0x40,
        // Which of the two counters it was is not known, so both.
        Some(ControllerState::Warning) => data[1] |= 0x0C,
        Some(ControllerState::Passive) => data[1] |= 0x30,
        Some(ControllerState::BusOff) => class |= ErrorClass::BUS_OFF,
        None => {}
    }
    class.set(
        ErrorClass::CONTROLLER,
        class.contains(ErrorClass::CONTROLLER) || data[1] != 0,
    );
    if let Some(violation) = error.protocol_violation {
        class |= ErrorClass::PROTOCOL;
        match violation {
            ProtocolViolation::Bit => data[2] = 0x01,
            ProtocolViolation::Form => data[2] = 0x02,
            ProtocolViolation::Stuff => data[2] = 0x04,
            ProtocolViolation::Bit0 => data[2] = 0x08,
            ProtocolViolation::Bit1 => data[2] = 0x10,
            ProtocolViolation::Overload => data[2] = 0x20,
            ProtocolViolation::Crc => data[3] = 0x08,
            ProtocolViolation::Ack => data[3] = 0x19,
            ProtocolViolation::Unspecified => {}
        }
    }
    let mut raw = u32::from(class.bits() & 0x1FF);
    if error.tx_error_count.is_some() || error.rx_error_count.is_some() {
        raw |= COUNTERS;
        data[6] = error.tx_error_count.unwrap_or(0);
        data[7] = error.rx_error_count.unwrap_or(0);
    }
    if raw == 0 {
        raw = u32::from(ErrorClass::BUS_ERROR.bits());
    }
    (raw, data)
}

fn decode(class: u32, data: [u8; 8]) -> ErrorFrame {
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

    #[test]
    fn errors_round_trip() {
        use ErrorClass as C;
        for error in [
            ErrorFrame::new(C::BUS_ERROR | C::NO_ACK),
            ErrorFrame::new(C::LOST_ARBITRATION).with_arbitration_lost_bit(7),
            ErrorFrame::new(C::CONTROLLER | C::RX_OVERFLOW | C::TX_OVERFLOW),
            ErrorFrame::new(C::CONTROLLER)
                .with_controller_state(ControllerState::Passive)
                .with_error_counts(130, 5),
            ErrorFrame::new(C::BUS_OFF).with_controller_state(ControllerState::BusOff),
            ErrorFrame::new(C::PROTOCOL).with_protocol_violation(ProtocolViolation::Crc),
            ErrorFrame::new(C::PROTOCOL).with_protocol_violation(ProtocolViolation::Bit0),
        ] {
            let (class, data) = error.to_linux();
            assert_eq!(ErrorFrame::from_linux(class, data), error);
        }
        // An empty class would not be an error message.
        assert_eq!(ErrorFrame::default().to_linux().0, 0x80);
    }
}
