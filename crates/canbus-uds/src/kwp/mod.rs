//! KWP2000 (ISO 14230-3): the diagnostics before UDS, in vehicles of about 1996 to 2011.
//!
//! [`KwpClient`] asks a control unit. It works over any [`Transport`](crate::Transport):
//!
//! | Bus | Transport |
//! | --- | --- |
//! | K-Line, through `elm327_kline` or `kline_raw` | [`KLine`] |
//! | CAN, of many manufacturers | [`IsoTp`](canbus_isotp::IsoTp) |
//! | CAN, of the VW group | [`Tp20`](crate::tp20::Tp20), with the feature `tp20` |
//!
//! For async programs and firmware, [`exchange`] is the protocol alone.
//!
//! # Differences to UDS
//!
//! - Identifiers mostly have one byte, and a group of all fault codes two.
//! - Bit 7 of a session or routine is a part of its number. It doesn't ask for silence.
//! - The codes for refusals are others, so they have a type of their own, [`Nrc`].
//!
//! # Sources
//!
//! The standard isn't free. The layouts here are those of `CANExplorer` and those on which
//! Scapy and the crate `ecu_diagnostics` agree: fault codes, memory and transfers. What
//! control units do differently, such as a block counter in transfers, is left to the caller.
//! None of it has been tried on a real control unit.

#[cfg(feature = "std")]
mod client;
#[cfg(feature = "decode")]
mod decode;
#[cfg(feature = "std")]
mod kline;

use alloc::vec::Vec;
use core::time::Duration;

#[cfg(feature = "std")]
pub use client::KwpClient;
#[cfg(feature = "decode")]
pub use decode::{KLineDecoder, KwpDecoder};
#[cfg(feature = "std")]
pub use kline::KLine;

use crate::error::{Result, UdsError};
use crate::exchange::{Exchange, Rules, Timing};
pub use crate::measured::MeasuredValue;
use crate::numbers::numbers;
pub use crate::sae::SaeCode;

numbers! {
    /// A service, by the first byte of its request.
    Service, "service", {
        0x10 START_SESSION "StartDiagnosticSession",
        0x11 ECU_RESET "ECUReset",
        0x12 READ_FREEZE_FRAME "ReadFreezeFrameData",
        0x13 READ_DTCS "ReadDiagnosticTroubleCodes",
        0x14 CLEAR_DTCS "ClearDiagnosticInformation",
        0x17 READ_DTC_STATUS "ReadStatusOfDiagnosticTroubleCodes",
        0x18 READ_DTCS_BY_STATUS "ReadDiagnosticTroubleCodesByStatus",
        0x1A READ_IDENTIFICATION "ReadECUIdentification",
        0x20 STOP_SESSION "StopDiagnosticSession",
        0x21 READ_LOCAL "ReadDataByLocalIdentifier",
        0x22 READ_COMMON "ReadDataByCommonIdentifier",
        0x23 READ_MEMORY "ReadMemoryByAddress",
        0x25 STOP_REPEATED "StopRepeatedDataTransmission",
        0x26 SET_DATA_RATES "SetDataRates",
        0x27 SECURITY_ACCESS "SecurityAccess",
        0x28 DISABLE_COMMUNICATION "DisableNormalMessageTransmission",
        0x29 ENABLE_COMMUNICATION "EnableNormalMessageTransmission",
        0x2C DEFINE_LOCAL "DynamicallyDefineLocalIdentifier",
        0x2E WRITE_COMMON "WriteDataByCommonIdentifier",
        0x2F IO_CONTROL_COMMON "InputOutputControlByCommonIdentifier",
        0x30 IO_CONTROL_LOCAL "InputOutputControlByLocalIdentifier",
        0x31 START_ROUTINE "StartRoutineByLocalIdentifier",
        0x32 STOP_ROUTINE "StopRoutineByLocalIdentifier",
        0x33 ROUTINE_RESULTS "RequestRoutineResultsByLocalIdentifier",
        0x34 REQUEST_DOWNLOAD "RequestDownload",
        0x35 REQUEST_UPLOAD "RequestUpload",
        0x36 TRANSFER_DATA "TransferData",
        0x37 TRANSFER_EXIT "RequestTransferExit",
        0x38 START_ROUTINE_BY_ADDRESS "StartRoutineByAddress",
        0x39 STOP_ROUTINE_BY_ADDRESS "StopRoutineByAddress",
        0x3A ROUTINE_RESULTS_BY_ADDRESS "RequestRoutineResultsByAddress",
        0x3B WRITE_LOCAL "WriteDataByLocalIdentifier",
        0x3D WRITE_MEMORY "WriteMemoryByAddress",
        0x3E TESTER_PRESENT "TesterPresent",
        0x81 START_COMMUNICATION "StartCommunication",
        0x82 STOP_COMMUNICATION "StopCommunication",
        0x83 ACCESS_TIMING "AccessTimingParameter",
        0x85 CONTROL_DTC_SETTING "ControlDTCSetting",
    }
}

numbers! {
    /// Why a request was refused: a negative response code.
    Nrc, "code", {
        0x10 GENERAL_REJECT "generalReject",
        0x11 SERVICE_NOT_SUPPORTED "serviceNotSupported",
        0x12 SUB_FUNCTION_NOT_SUPPORTED "subFunctionNotSupported-invalidFormat",
        0x21 BUSY "busy-repeatRequest",
        0x22 CONDITIONS_NOT_CORRECT "conditionsNotCorrect-requestSequenceError",
        0x23 ROUTINE_NOT_COMPLETE "routineNotComplete-serviceInProgress",
        0x31 OUT_OF_RANGE "requestOutOfRange",
        0x33 SECURITY_ACCESS_DENIED "securityAccessDenied",
        0x35 INVALID_KEY "invalidKey",
        0x36 TOO_MANY_ATTEMPTS "exceedNumberOfAttempts",
        0x37 DELAY_NOT_EXPIRED "requiredTimeDelayNotExpired",
        0x40 DOWNLOAD_NOT_ACCEPTED "downloadNotAccepted",
        0x41 IMPROPER_DOWNLOAD_TYPE "improperDownloadType",
        0x42 CANT_DOWNLOAD_TO_ADDRESS "cantDownloadToSpecifiedAddress",
        0x43 CANT_DOWNLOAD_SIZE "cantDownloadNumberOfBytesRequested",
        0x50 UPLOAD_NOT_ACCEPTED "uploadNotAccepted",
        0x51 IMPROPER_UPLOAD_TYPE "improperUploadType",
        0x71 TRANSFER_SUSPENDED "transferSuspended",
        0x72 PROGRAMMING_FAILURE "generalProgrammingFailure",
        0x73 WRONG_BLOCK_COUNTER "wrongBlockSequenceCounter",
        0x78 RESPONSE_PENDING "requestCorrectlyReceived-responsePending",
        0x7E SUB_FUNCTION_NOT_IN_SESSION "subFunctionNotSupportedInActiveSession",
        0x7F SERVICE_NOT_IN_SESSION "serviceNotSupportedInActiveSession",
    }
}

/// How much of a frame of `len` bytes is the message. Zeros can follow, as CAN FD doesn't have all
/// lengths.
#[cfg(any(feature = "std", feature = "decode"))]
fn k_line_len(format: u8, len: usize) -> usize {
    // Headers before KWP2000 don't have the length.
    match format & 0x3F {
        given if given != 0 && format & 0x80 != 0 => len.min(given.into()),
        _ => len,
    }
}

/// Which fault codes to read or clear.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum DtcGroup {
    /// All of them. The only group that every control unit has to know.
    All,
    /// Those that start with P.
    Powertrain,
    /// Those that start with C.
    Chassis,
    /// Those that start with B.
    Body,
    /// Those that start with U.
    Network,
    /// A single one, where the control unit allows that.
    Code(u16),
}

impl DtcGroup {
    /// How requests have it.
    pub fn to_bytes(self) -> [u8; 2] {
        match self {
            Self::All => 0xFF00_u16,
            Self::Powertrain => 0x0000,
            Self::Chassis => 0x4000,
            Self::Body => 0x8000,
            Self::Network => 0xC000,
            Self::Code(code) => code,
        }
        .to_be_bytes()
    }
}

/// A fault code and its status.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct KwpDtc {
    /// The code. In vehicles of the VW group, it is a number of the manufacturer, usually
    /// written with five decimal digits. In others, see [`KwpDtc::sae`].
    pub code: u16,
    /// Its status. The meaning of the bits differs between manufacturers.
    pub status: u8,
}

impl KwpDtc {
    /// The code as in SAE J2012, such as `P0420`.
    pub const fn sae(&self) -> SaeCode {
        SaeCode(self.code)
    }
}

/// The codes of an answer to [`Service::READ_DTCS_BY_STATUS`], after its first byte.
///
/// # Errors
///
/// [`UdsError::Malformed`] if there are fewer than it says.
pub fn decode_dtcs(response: &[u8]) -> Result<Vec<KwpDtc>> {
    let Some((&count, codes)) = response.split_first() else {
        return Err(UdsError::malformed("the number of fault codes is missing"));
    };
    let codes = codes.chunks_exact(3);
    if codes.len() < count.into() {
        return Err(UdsError::malformed(
            "there are fewer fault codes than announced",
        ));
    }
    let codes = codes.take(count.into());
    Ok(codes
        .map(|c| KwpDtc {
            code: u16::from_be_bytes([c[0], c[1]]),
            status: c[2],
        })
        .collect())
}

/// Whether a message answers a request. Some control units don't repeat what the request was
/// about, so that is no reason to refuse an answer without it.
fn answers(request: &[u8], message: &[u8]) -> bool {
    let (Some(&service), Some(&first)) = (request.first(), message.first()) else {
        return false;
    };
    if first == 0x7F {
        return message.get(1) == Some(&service) && message.len() > 2;
    }
    if first != service.wrapping_add(0x40) {
        return false;
    }
    let repeated = match service {
        0x10 | 0x11 | 0x1A | 0x21 | 0x27 | 0x30..=0x33 | 0x3B => 1,
        0x22 | 0x2E | 0x2F => 2,
        _ => 0,
    };
    let about = |message: &[u8]| {
        message
            .iter()
            .skip(1)
            .take(repeated)
            .copied()
            .collect::<Vec<_>>()
    };
    message.len() == 1 || about(request) == about(message)
}

const RULES: Rules = Rules {
    // "No response required" is 2 for these, not a bit.
    silent: |request| matches!(request, [0x28 | 0x29 | 0x3E | 0x85, 2, ..]),
    answers,
    refusal: |service, code| UdsError::Kwp {
        service: Service(service),
        code: Nrc(code),
    },
};

/// Starts an [`Exchange`] by the rules of KWP2000, with an encoded request.
pub fn exchange(request: &[u8], timing: Timing, now: Duration) -> Exchange {
    Exchange::with_rules(RULES, request, timing, now)
}

/// How long the blocks of a transfer may be, from the answer to a request for it after its
/// first byte. `None` if it doesn't say.
///
/// # Errors
///
/// [`UdsError::Malformed`] if the number is too long.
pub fn decode_block_len(answer: &[u8]) -> Result<Option<usize>> {
    if answer.is_empty() {
        return Ok(None);
    }
    if answer.len() > 4 {
        return Err(UdsError::malformed(
            "the length of a block has more than 4 bytes",
        ));
    }
    let len = answer.iter().fold(0, |n, byte| n << 8 | u32::from(*byte));
    Ok(usize::try_from(len).ok())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn answers_belong_to_requests() {
        for (request, message, expected) in [
            (&[0x21, 1][..], &[0x61, 1, 5][..], true),
            (&[0x21, 1], &[0x61, 2, 5], false),
            (&[0x21, 1], &[0x7F, 0x21, 0x10], true),
            (&[0x21, 1], &[0x7F, 0x10, 0x10], false),
            (&[0x21, 1], &[0x7F, 0x21], false),
            (&[0x22, 1, 2], &[0x62, 1, 3], false),
            (&[0x11, 1], &[0x51], true),
            (&[0x83, 0], &[0xC3, 0], true),
            (&[], &[], false),
        ] {
            assert_eq!(
                answers(request, message),
                expected,
                "{request:X?} {message:X?}"
            );
        }
    }

    #[test]
    fn fault_codes() {
        let codes = decode_dtcs(&[2, 0x04, 0x20, 0x60, 0x46, 0x57, 0x23, 0, 0]).unwrap();
        assert_eq!(codes.len(), 2);
        assert_eq!((codes[0].sae(), codes[0].status), (SaeCode(0x0420), 0x60));
        assert_eq!(codes[1].code, 18007);
        assert!(decode_dtcs(&[]).is_err() && decode_dtcs(&[1, 2, 3]).is_err());
        assert!(decode_dtcs(&[0]).unwrap().is_empty());
    }

    #[test]
    fn block_lengths() {
        assert_eq!(decode_block_len(&[]).unwrap(), None);
        assert_eq!(decode_block_len(&[0xFF]).unwrap(), Some(255));
        assert_eq!(decode_block_len(&[0x01, 0x02]).unwrap(), Some(258));
        assert!(decode_block_len(&[1; 5]).is_err());
    }
}
