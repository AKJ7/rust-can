//! GMLAN diagnostics (GMW3110): vehicles of GM, such as Opel, Vauxhall, Chevrolet and some
//! Saab, of about 2004 to 2016.
//!
//! [`Gmlan`] asks a control unit. Requests and most answers are ISO-TP messages, as in UDS, but:
//!
//! - Identifiers have one byte, and there are no sessions like those of UDS.
//! - Fault codes and packets come as single frames without ISO-TP, on an identifier of their
//!   own. [`GmlanAddress`] has all three.
//!
//! # Sources
//!
//! The specification isn't public. This has what Scapy and `gocan` agree on, and the services
//! of `CANExplorer`. What differs between control units has a [`Service`], but no method, such as
//! the layout of transfers: send it with [`Gmlan::request`]. None of it has been tried on a real
//! control unit.

#[cfg(feature = "std")]
mod client;
#[cfg(feature = "decode")]
mod decode;

use core::fmt;

use bitflags::bitflags;
use canbus_core::StandardId;

#[cfg(feature = "std")]
pub use client::Gmlan;
#[cfg(feature = "decode")]
pub use decode::GmlanDecoder;

use crate::error::{Result, UdsError};
use crate::numbers::numbers;
pub use crate::sae::SaeCode;

/// The identifier for all control units. Behind the address `FE`, it takes single frames, such
/// as `FE 01 3E` to tell all that a tester is here.
pub const FUNCTIONAL: u16 = 0x101;

numbers! {
    /// A service, by the first byte of its request.
    Service, "service", {
        0x04 CLEAR_DTCS "ClearDiagnosticInformation",
        0x10 INITIATE "InitiateDiagnosticOperation",
        0x12 READ_FAILURE_RECORD "ReadFailureRecordData",
        0x1A READ_DATA "ReadDataByIdentifier",
        0x20 RETURN_TO_NORMAL "ReturnToNormalMode",
        0x22 READ_PARAMETER "ReadDataByParameterIdentifier",
        0x23 READ_MEMORY "ReadMemoryByAddress",
        0x27 SECURITY_ACCESS "SecurityAccess",
        0x28 DISABLE_COMMUNICATION "DisableNormalCommunication",
        0x2C DEFINE_MESSAGE "DynamicallyDefineMessage",
        0x2D DEFINE_PARAMETER "DefinePIDByAddress",
        0x34 REQUEST_DOWNLOAD "RequestDownload",
        0x36 TRANSFER_DATA "TransferData",
        0x3B WRITE_DATA "WriteDataByIdentifier",
        0x3E TESTER_PRESENT "TesterPresent",
        0xA2 PROGRAMMED_STATE "ReportProgrammedState",
        0xA5 PROGRAMMING_MODE "ProgrammingMode",
        0xA9 READ_DTCS "ReadDiagnosticInformation",
        0xAA READ_PACKETS "ReadDataByPacketIdentifier",
        0xAE DEVICE_CONTROL "DeviceControl",
    }
}

numbers! {
    /// Why a request was refused: a return code.
    Nrc, "code", {
        0x11 SERVICE_NOT_SUPPORTED "serviceNotSupported",
        0x12 SUB_FUNCTION_NOT_SUPPORTED "subFunctionNotSupported-invalidFormat",
        0x21 BUSY "busy-repeatRequest",
        0x22 CONDITIONS_NOT_CORRECT "conditionsNotCorrect-requestSequenceError",
        0x31 OUT_OF_RANGE "requestOutOfRange",
        0x33 SECURITY_ACCESS_DENIED "securityAccessDenied",
        0x35 INVALID_KEY "invalidKey",
        0x36 TOO_MANY_ATTEMPTS "exceedNumberOfAttempts",
        0x37 DELAY_NOT_EXPIRED "requiredTimeDelayNotExpired",
        0x78 RESPONSE_PENDING "requestCorrectlyReceived-responsePending",
        0x81 SCHEDULER_FULL "schedulerFull",
        0x83 VOLTAGE_OUT_OF_RANGE "voltageOutOfRange",
        0x85 PROGRAMMING_FAILURE "generalProgrammingFailure",
        0x89 DEVICE_TYPE_ERROR "deviceTypeError",
        0x99 READY_FOR_DOWNLOAD "readyForDownload-DTCStored",
        0xE3 LIMITS_EXCEEDED "deviceControlLimitsExceeded",
    }
}

numbers! {
    /// What of a control unit is programmed.
    ProgrammedState, "state", {
        0x00 FULLY_PROGRAMMED "fully programmed",
        0x01 NO_SOFTWARE_OR_CALIBRATION "no software and no calibration",
        0x02 NO_CALIBRATION "no calibration",
        0x03 DEFAULT_CALIBRATION "only a default or no-start calibration",
        0x50 MEMORY_FAULT "general memory fault",
        0x51 RAM_FAULT "RAM fault",
        0x52 NVRAM_FAULT "NVRAM fault",
        0x53 BOOT_FAULT "fault in the boot memory",
        0x54 FLASH_FAULT "fault in the flash memory",
        0x55 EEPROM_FAULT "EEPROM fault",
    }
}

bitflags! {
    /// What is known about a fault code, and which ones to read.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
    pub struct GmlanStatus: u8 {
        /// The control unit looks for it.
        const SUPPORTED = 1 << 0;
        /// It is there now.
        const CURRENT = 1 << 1;
        /// It wasn't tested since the codes were cleared.
        const NOT_TESTED_SINCE_CLEARED = 1 << 2;
        /// It was there since the codes were cleared.
        const FAILED_SINCE_CLEARED = 1 << 3;
        /// It is stored.
        const HISTORY = 1 << 4;
        /// It wasn't tested since the control unit was switched on.
        const NOT_TESTED_SINCE_POWER_UP = 1 << 5;
        /// It was there since the control unit was switched on.
        const CURRENT_SINCE_POWER_UP = 1 << 6;
        /// The warning lamp is on because of it.
        const WARNING = 1 << 7;
        // All values are allowed.
        const _ = !0;
    }
}

/// A fault code. Displayed with its failure type, such as `P0123-04`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(clippy::exhaustive_structs)]
pub struct GmlanDtc {
    /// The code.
    pub code: SaeCode,
    /// In what way it failed.
    pub failure_type: u8,
    /// What is known about it.
    pub status: GmlanStatus,
}

impl GmlanDtc {
    /// Reads a packet that answers [`Service::READ_DTCS`]. `None` for the last one, which has no
    /// code.
    ///
    /// # Errors
    ///
    /// [`UdsError::Malformed`] if it is something else.
    pub fn from_packet(packet: &[u8]) -> Result<Option<Self>> {
        match *packet {
            [0x81, 0, 0, 0, ..] => Ok(None),
            [0x81, high, low, failure_type, status, ..] => Ok(Some(Self {
                code: SaeCode(u16::from_be_bytes([high, low])),
                failure_type,
                status: GmlanStatus::from_bits_retain(status),
            })),
            _ => Err(UdsError::malformed("a packet has no fault code")),
        }
    }
}

impl fmt::Display for GmlanDtc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}-{:02X}", self.code, self.failure_type)
    }
}

/// The identifiers of a control unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct GmlanAddress {
    request: StandardId,
    response: StandardId,
    packets: StandardId,
}

impl GmlanAddress {
    /// With the identifiers for requests, answers and packets.
    pub const fn new(request: StandardId, response: StandardId, packets: StandardId) -> Self {
        Self {
            request,
            response,
            packets,
        }
    }

    /// Those of most control units: `241` to `25F` for requests, 400 (hexadecimal) more for
    /// answers and 300 more for packets.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if the identifier for requests is not `200` to `2FF`.
    pub fn from_request(request: u16) -> Result<Self> {
        if !(0x200..0x300).contains(&request) {
            return Err(UdsError::invalid(
                "requests have an identifier of 200 to 2FF",
            ));
        }
        Self::from_raw(request, request + 0x400, request + 0x300)
    }

    /// Those of the control units for the engine and gearbox, which also are the ones of
    /// OBD-II: 0 is `7E0`, `7E8` and `5E8`.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if the number is above 7.
    pub fn powertrain(number: u8) -> Result<Self> {
        if number > 7 {
            return Err(UdsError::invalid("there are only the numbers 0 to 7"));
        }
        let number = u16::from(number);
        Self::from_raw(0x7E0 + number, 0x7E8 + number, 0x5E8 + number)
    }

    fn from_raw(request: u16, response: u16, packets: u16) -> Result<Self> {
        let id = |id| StandardId::new(id).ok_or_else(|| UdsError::invalid("not an identifier"));
        Ok(Self::new(id(request)?, id(response)?, id(packets)?))
    }

    /// The identifier for requests.
    pub const fn request(&self) -> StandardId {
        self.request
    }

    /// The identifier of answers.
    pub const fn response(&self) -> StandardId {
        self.response
    }

    /// The identifier of packets.
    pub const fn packets(&self) -> StandardId {
        self.packets
    }
}

#[cfg(test)]
mod tests {
    use alloc::string::ToString as _;

    use super::*;

    #[test]
    fn addresses() {
        let raw = |a: GmlanAddress| [a.request(), a.response(), a.packets()].map(|id| id.as_raw());
        assert_eq!(
            raw(GmlanAddress::from_request(0x241).unwrap()),
            [0x241, 0x641, 0x541]
        );
        assert_eq!(
            raw(GmlanAddress::powertrain(1).unwrap()),
            [0x7E1, 0x7E9, 0x5E9]
        );
        assert!(GmlanAddress::from_request(0x7E0).is_err());
        assert!(GmlanAddress::powertrain(8).is_err());
    }

    #[test]
    fn fault_codes() {
        let dtc = GmlanDtc::from_packet(&[0x81, 0x01, 0x23, 0x04, 0x12, 0, 0, 0]);
        let dtc = dtc.unwrap().unwrap();
        assert_eq!(dtc.to_string(), "P0123-04");
        assert_eq!(dtc.status, GmlanStatus::CURRENT | GmlanStatus::HISTORY);
        assert_eq!(GmlanDtc::from_packet(&[0x81, 0, 0, 0, 0xFF]).unwrap(), None);
        assert!(GmlanDtc::from_packet(&[0x81, 1]).is_err());
        assert!(GmlanDtc::from_packet(&[0x01, 1, 2, 3, 4]).is_err());
    }
}
