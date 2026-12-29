//! What can go wrong.

use core::fmt;

use canbus_core::{Error, ErrorKind};

/// Why something failed.
///
/// [`Network`](crate::Network) returns it as the source of an [`Error`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum CanOpenError {
    /// A node-ID must be 1–127.
    InvalidNodeId(u8),
    /// The other node didn't answer in time.
    Timeout,
    /// The other node refused to transfer an object, or gave up.
    Aborted {
        /// The object's index.
        index: u16,
        /// Its sub-index.
        subindex: u8,
        /// Why.
        code: AbortCode,
    },
    /// The other node's answers made no sense, so the transfer was given up for this reason.
    InvalidResponse(AbortCode),
    /// The data of an object doesn't have the type that was asked for.
    WrongType {
        /// The object's index.
        index: u16,
        /// Its sub-index.
        subindex: u8,
    },
    /// This device's object dictionary doesn't have the object.
    NoSuchObject {
        /// The object's index.
        index: u16,
        /// Its sub-index.
        subindex: u8,
    },
    /// There is no such PDO, or it is not in use.
    NoSuchPdo(u16),
    /// The mapping of a PDO is longer than 64 bits or 64 objects.
    MappingTooLong,
    /// The device can't do this in its NMT state.
    WrongState,
    /// An LSS slave refused, with its error code and its manufacturer's.
    LssRefused(u8, u8),
    /// A setting is out of its range.
    InvalidConfig(&'static str),
}

impl fmt::Display for CanOpenError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidNodeId(raw) => write!(f, "{raw} is not a node-ID"),
            Self::Timeout => f.write_str("the other node didn't answer in time"),
            Self::Aborted {
                index,
                subindex,
                code,
            } => write!(f, "object {index:04X}:{subindex:02X}: {code}"),
            Self::InvalidResponse(code) => write!(f, "the other node answered wrongly: {code}"),
            Self::WrongType { index, subindex } => {
                write!(f, "object {index:04X}:{subindex:02X} has another type")
            }
            Self::NoSuchObject { index, subindex } => {
                write!(f, "there is no object {index:04X}:{subindex:02X}")
            }
            Self::NoSuchPdo(number) => write!(f, "PDO {number} is not in use"),
            Self::MappingTooLong => f.write_str("a PDO can have at most 64 bits"),
            Self::WrongState => f.write_str("the device can't do this in its NMT state"),
            Self::LssRefused(code, specific) => {
                write!(f, "the LSS slave refused with error {code} ({specific})")
            }
            Self::InvalidConfig(why) => f.write_str(why),
        }
    }
}

impl core::error::Error for CanOpenError {}

impl From<CanOpenError> for Error {
    fn from(e: CanOpenError) -> Self {
        let kind = match e {
            CanOpenError::InvalidNodeId(_)
            | CanOpenError::InvalidConfig(_)
            | CanOpenError::MappingTooLong
            | CanOpenError::NoSuchObject { .. }
            | CanOpenError::NoSuchPdo(_) => ErrorKind::InvalidInput,
            CanOpenError::Timeout => ErrorKind::Timeout,
            _ => ErrorKind::Operation,
        };
        Self::new(kind, alloc::format!("{e}")).with_source(e)
    }
}

/// Why an SDO transfer was given up.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct AbortCode(pub u32);

macro_rules! abort_codes {
    ($($name:ident = $code:literal, $text:literal;)*) => {
        impl AbortCode {
            $(
                #[doc = concat!("“", $text, "”.")]
                pub const $name: Self = Self($code);
            )*

            /// What it means, if the standard says.
            pub const fn description(self) -> Option<&'static str> {
                match self.0 {
                    $($code => Some($text),)*
                    _ => None,
                }
            }
        }
    };
}

abort_codes! {
    TOGGLE_BIT = 0x0503_0000, "the toggle bit didn't alternate";
    TIMEOUT = 0x0504_0000, "the SDO protocol timed out";
    UNKNOWN_COMMAND = 0x0504_0001, "the command is not valid or unknown";
    INVALID_BLOCK_SIZE = 0x0504_0002, "the block size is invalid";
    INVALID_SEQUENCE_NUMBER = 0x0504_0003, "the sequence number is invalid";
    CRC = 0x0504_0004, "the CRC is wrong";
    OUT_OF_MEMORY = 0x0504_0005, "out of memory";
    UNSUPPORTED_ACCESS = 0x0601_0000, "this access to the object is not supported";
    WRITE_ONLY = 0x0601_0001, "the object is write-only";
    READ_ONLY = 0x0601_0002, "the object is read-only";
    NO_OBJECT = 0x0602_0000, "the object does not exist";
    NOT_MAPPABLE = 0x0604_0041, "the object can't be mapped to the PDO";
    PDO_LENGTH = 0x0604_0042, "the mapped objects are longer than a PDO";
    INCOMPATIBLE_PARAMETER = 0x0604_0043, "the parameter is incompatible";
    INCOMPATIBLE_DEVICE = 0x0604_0047, "the device is internally incompatible";
    HARDWARE = 0x0606_0000, "the hardware failed";
    LENGTH = 0x0607_0010, "the length doesn't match the data type";
    TOO_LONG = 0x0607_0012, "the data is too long for the data type";
    TOO_SHORT = 0x0607_0013, "the data is too short for the data type";
    NO_SUBINDEX = 0x0609_0011, "the sub-index does not exist";
    INVALID_VALUE = 0x0609_0030, "the value is invalid";
    VALUE_TOO_HIGH = 0x0609_0031, "the value is too high";
    VALUE_TOO_LOW = 0x0609_0032, "the value is too low";
    MAXIMUM_BELOW_MINIMUM = 0x0609_0036, "the maximum is less than the minimum";
    NO_CONNECTION = 0x060A_0023, "the resource is not available";
    GENERAL = 0x0800_0000, "general error";
    CANNOT_STORE = 0x0800_0020, "the data can't be transferred or stored";
    LOCAL_CONTROL = 0x0800_0021, "the data can't be stored because of local control";
    DEVICE_STATE = 0x0800_0022, "the data can't be stored in the present state of the device";
    NO_DICTIONARY = 0x0800_0023, "there is no object dictionary";
    NO_DATA = 0x0800_0024, "no data is available";
}

impl fmt::Display for AbortCode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let text = self.description().unwrap_or("unknown reason");
        write!(f, "{text} ({:#010X})", self.0)
    }
}

impl fmt::Debug for AbortCode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "AbortCode({self})")
    }
}
