//! The numbers of XCP that have names.

use bitflags::bitflags;

/// A number with names for some of its values. All others are allowed too.
macro_rules! numbers {
    ($(#[$doc:meta])* $name:ident, $unknown:literal, {
        $($value:literal $constant:ident $text:literal,)*
    }) => {
        $(#[$doc])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(pub u8);

        impl $name {
            $(
                #[doc = concat!("`", stringify!($value), "`: ", $text, ".")]
                pub const $constant: Self = Self($value);
            )*
        }

        impl ::std::fmt::Display for $name {
            fn fmt(&self, f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {
                match self.0 {
                    $($value => f.write_str($text),)*
                    other => write!(f, concat!($unknown, " {:#04X}"), other),
                }
            }
        }
    };
}
pub(crate) use numbers;

numbers! {
    /// A command of XCP.
    Command, "command", {
        0xFF CONNECT "CONNECT",
        0xFE DISCONNECT "DISCONNECT",
        0xFD GET_STATUS "GET_STATUS",
        0xFC SYNCH "SYNCH",
        0xFB GET_COMM_MODE_INFO "GET_COMM_MODE_INFO",
        0xFA GET_ID "GET_ID",
        0xF9 SET_REQUEST "SET_REQUEST",
        0xF8 GET_SEED "GET_SEED",
        0xF7 UNLOCK "UNLOCK",
        0xF6 SET_MTA "SET_MTA",
        0xF5 UPLOAD "UPLOAD",
        0xF4 SHORT_UPLOAD "SHORT_UPLOAD",
        0xF3 BUILD_CHECKSUM "BUILD_CHECKSUM",
        0xF2 TRANSPORT_LAYER_CMD "TRANSPORT_LAYER_CMD",
        0xF1 USER_CMD "USER_CMD",
        0xF0 DOWNLOAD "DOWNLOAD",
        0xEF DOWNLOAD_NEXT "DOWNLOAD_NEXT",
        0xEE DOWNLOAD_MAX "DOWNLOAD_MAX",
        0xED SHORT_DOWNLOAD "SHORT_DOWNLOAD",
        0xEC MODIFY_BITS "MODIFY_BITS",
        0xEB SET_CAL_PAGE "SET_CAL_PAGE",
        0xEA GET_CAL_PAGE "GET_CAL_PAGE",
        0xE9 GET_PAG_PROCESSOR_INFO "GET_PAG_PROCESSOR_INFO",
        0xE8 GET_SEGMENT_INFO "GET_SEGMENT_INFO",
        0xE7 GET_PAGE_INFO "GET_PAGE_INFO",
        0xE6 SET_SEGMENT_MODE "SET_SEGMENT_MODE",
        0xE5 GET_SEGMENT_MODE "GET_SEGMENT_MODE",
        0xE4 COPY_CAL_PAGE "COPY_CAL_PAGE",
        0xE3 CLEAR_DAQ_LIST "CLEAR_DAQ_LIST",
        0xE2 SET_DAQ_PTR "SET_DAQ_PTR",
        0xE1 WRITE_DAQ "WRITE_DAQ",
        0xE0 SET_DAQ_LIST_MODE "SET_DAQ_LIST_MODE",
        0xDF GET_DAQ_LIST_MODE "GET_DAQ_LIST_MODE",
        0xDE START_STOP_DAQ_LIST "START_STOP_DAQ_LIST",
        0xDD START_STOP_SYNCH "START_STOP_SYNCH",
        0xDC GET_DAQ_CLOCK "GET_DAQ_CLOCK",
        0xDB READ_DAQ "READ_DAQ",
        0xDA GET_DAQ_PROCESSOR_INFO "GET_DAQ_PROCESSOR_INFO",
        0xD9 GET_DAQ_RESOLUTION_INFO "GET_DAQ_RESOLUTION_INFO",
        0xD8 GET_DAQ_LIST_INFO "GET_DAQ_LIST_INFO",
        0xD7 GET_DAQ_EVENT_INFO "GET_DAQ_EVENT_INFO",
        0xD6 FREE_DAQ "FREE_DAQ",
        0xD5 ALLOC_DAQ "ALLOC_DAQ",
        0xD4 ALLOC_ODT "ALLOC_ODT",
        0xD3 ALLOC_ODT_ENTRY "ALLOC_ODT_ENTRY",
        0xD2 PROGRAM_START "PROGRAM_START",
        0xD1 PROGRAM_CLEAR "PROGRAM_CLEAR",
        0xD0 PROGRAM "PROGRAM",
        0xCF PROGRAM_RESET "PROGRAM_RESET",
        0xCE GET_PGM_PROCESSOR_INFO "GET_PGM_PROCESSOR_INFO",
        0xCD GET_SECTOR_INFO "GET_SECTOR_INFO",
        0xCC PROGRAM_PREPARE "PROGRAM_PREPARE",
        0xCB PROGRAM_FORMAT "PROGRAM_FORMAT",
        0xCA PROGRAM_NEXT "PROGRAM_NEXT",
        0xC9 PROGRAM_MAX "PROGRAM_MAX",
        0xC8 PROGRAM_VERIFY "PROGRAM_VERIFY",
    }
}

numbers! {
    /// Why a slave refused a command of XCP.
    ErrorCode, "error", {
        0x00 COMMAND_SYNCH "command synchronisation",
        0x10 BUSY "busy",
        0x11 DAQ_ACTIVE "a measurement is running",
        0x12 PROGRAM_ACTIVE "programming is active",
        0x20 UNKNOWN "unknown command",
        0x21 SYNTAX "invalid syntax",
        0x22 OUT_OF_RANGE "out of range",
        0x23 WRITE_PROTECTED "write protected",
        0x24 ACCESS_DENIED "access denied",
        0x25 ACCESS_LOCKED "locked, a key is needed",
        0x26 INVALID_PAGE "invalid page",
        0x27 INVALID_MODE "invalid mode",
        0x28 INVALID_SEGMENT "invalid segment",
        0x29 SEQUENCE "wrong sequence",
        0x2A DAQ_CONFIG "invalid measurement list",
        0x30 MEMORY_OVERFLOW "not enough memory",
        0x31 GENERIC "error of the slave",
        0x32 VERIFY "verification failed",
        0x33 TEMPORARILY_NOT_ACCESSIBLE "temporarily not accessible",
    }
}

numbers! {
    /// What a slave reports by itself.
    EventCode, "event", {
        0x00 RESUME "started in resume mode",
        0x01 DAQ_CLEARED "the stored measurement was cleared",
        0x02 DAQ_STORED "the measurement was stored",
        0x03 CALIBRATION_STORED "the calibration was stored",
        0x05 COMMAND_PENDING "a command takes longer",
        0x06 DAQ_OVERLOAD "too much is measured",
        0x07 SESSION_TERMINATED "the session was ended",
        0x08 TIME_SYNC "time synchronisation",
        0x09 STIM_TIMEOUT "data for stimulation are missing",
        0x0A SLEEP "going to sleep",
        0x0B WAKE_UP "woke up",
        0xFE USER "a user's event",
        0xFF TRANSPORT_LAYER "an event of the transport layer",
    }
}

numbers! {
    /// How a slave computes a checksum.
    ChecksumType, "checksum", {
        0x01 ADD_11 "sum of bytes, 8 bits",
        0x02 ADD_12 "sum of bytes, 16 bits",
        0x03 ADD_14 "sum of bytes, 32 bits",
        0x04 ADD_22 "sum of words, 16 bits",
        0x05 ADD_24 "sum of words, 32 bits",
        0x06 ADD_44 "sum of double words, 32 bits",
        0x07 CRC_16 "CRC-16",
        0x08 CRC_16_CITT "CRC-16-CCITT",
        0x09 CRC_32 "CRC-32",
        0xFF USER "a function of the manufacturer",
    }
}

bitflags! {
    /// What a slave can do, and what a key is needed for.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    pub struct Resources: u8 {
        /// Calibration and pages.
        const CALIBRATION = 0x01;
        /// Measurement.
        const DAQ = 0x04;
        /// Stimulation.
        const STIM = 0x08;
        /// Programming.
        const PROGRAMMING = 0x10;
    }
}

impl ChecksumType {
    /// Computes it, unless only the manufacturer knows how.
    pub fn compute(self, data: &[u8], big_endian: bool) -> Option<u32> {
        let sum = |size: usize| {
            // A part of a word at the end doesn't count.
            data.chunks_exact(size).fold(0_u32, |sum, word| {
                let value = word.iter().enumerate().fold(0_u32, |value, (i, byte)| {
                    let shift = if big_endian { size - 1 - i } else { i };
                    value | u32::from(*byte) << (8 * shift)
                });
                sum.wrapping_add(value)
            })
        };
        Some(match self {
            Self::ADD_11 => sum(1) & 0xFF,
            Self::ADD_12 => sum(1) & 0xFFFF,
            Self::ADD_14 => sum(1),
            Self::ADD_22 => sum(2) & 0xFFFF,
            Self::ADD_24 => sum(2),
            Self::ADD_44 => sum(4),
            Self::CRC_16 => reflected_crc(data, 0, 0xA001),
            Self::CRC_16_CITT => data.iter().fold(0xFFFF, |crc, byte| {
                (0..8).fold(crc ^ u32::from(*byte) << 8, |crc, _| {
                    let next = crc << 1;
                    (if crc & 0x8000 == 0 {
                        next
                    } else {
                        next ^ 0x1021
                    }) & 0xFFFF
                })
            }),
            Self::CRC_32 => !reflected_crc(data, u32::MAX, 0xEDB8_8320),
            _ => return None,
        })
    }
}

fn reflected_crc(data: &[u8], start: u32, polynomial: u32) -> u32 {
    data.iter().fold(start, |crc, byte| {
        (0..8).fold(crc ^ u32::from(*byte), |crc, _| {
            let next = crc >> 1;
            if crc & 1 == 0 {
                next
            } else {
                next ^ polynomial
            }
        })
    })
}

#[cfg(test)]
mod tests {
    use super::ChecksumType;

    #[test]
    fn checksums() {
        // The usual check values of these CRCs.
        let compute = |kind: ChecksumType| kind.compute(b"123456789", false).unwrap();
        assert_eq!(compute(ChecksumType::CRC_16), 0xBB3D);
        assert_eq!(compute(ChecksumType::CRC_16_CITT), 0x29B1);
        assert_eq!(compute(ChecksumType::CRC_32), 0xCBF4_3926);
        assert_eq!(compute(ChecksumType::ADD_11), 0xDD);
        assert_eq!(compute(ChecksumType::ADD_14), 477);
        let words = [1, 2, 3, 4, 5];
        assert_eq!(ChecksumType::ADD_22.compute(&words, false), Some(0x0604));
        assert_eq!(ChecksumType::ADD_24.compute(&words, true), Some(0x0406));
        let long = ChecksumType::ADD_44.compute(&words, true);
        assert_eq!(long, Some(0x0102_0304));
        assert_eq!(ChecksumType::USER.compute(&words, true), None);
    }
}
