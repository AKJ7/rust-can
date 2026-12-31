//! MF4, the measurement files of ASAM MDF 4: only the part for bus logging, which holds
//! frames and not decoded signals.
//!
//! The names of LIN channels are those that both asammdf and mdflib read.
//!
//! A file consists of blocks that link to each other by their position. The header leads to
//! data groups, those to channel groups, which describe one type of record each, and to the
//! data, which is records one after another.

mod read;
mod write;

pub(crate) use read::Reader;
pub(crate) use write::Writer;

/// The size of the block at the start that says what the file is.
const ID_SIZE: usize = 64;
/// What every block starts with: its type, its length and how many links it has.
const HEADER_SIZE: usize = 24;

const FINISHED: &[u8; 8] = b"MDF     ";
const UNFINISHED: &[u8; 8] = b"UnFinMF ";
/// What is left to do in an unfinished file: to count the records...
const COUNTS_MISSING: u16 = 1;
/// ... or to set the length of the last data block.
const LENGTH_MISSING: u16 = 1 << 2;

const LOCAL_TIME: u8 = 1;
const OFFSETS_VALID: u8 = 2;

/// The flags of a channel group.
const VARIABLE_LENGTH: u16 = 1;
const BUS_EVENT: u16 = 2;
const PLAIN_BUS_EVENT: u16 = 4;

/// The types of channels.
const FIXED: u8 = 0;
const VARIABLE: u8 = 1;
const MASTER: u8 = 2;

const LITTLE_ENDIAN: u8 = 0;
const BIG_ENDIAN: u8 = 1;
const FLOAT: u8 = 4;
const FLOAT_BIG_ENDIAN: u8 = 5;
const BYTES: u8 = 10;

const DEFLATE: u8 = 0;
const TRANSPOSED: u8 = 1;

/// How many types of records there are.
const KINDS: usize = 9;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Data,
    Error,
    Remote,
    LinFrame,
    LinNoResponse,
    LinChecksumError,
    LinSyncError,
    LinReceiveError,
    LinWakeUp,
}

impl Kind {
    const ALL: [Self; KINDS] = [
        Self::Data,
        Self::Error,
        Self::Remote,
        Self::LinFrame,
        Self::LinNoResponse,
        Self::LinChecksumError,
        Self::LinSyncError,
        Self::LinReceiveError,
        Self::LinWakeUp,
    ];

    fn is_lin(self) -> bool {
        !matches!(self, Self::Data | Self::Error | Self::Remote)
    }

    fn name(self) -> &'static str {
        match self {
            Self::Data => "CAN_DataFrame",
            Self::Error => "CAN_ErrorFrame",
            Self::Remote => "CAN_RemoteFrame",
            Self::LinFrame => "LIN_Frame",
            Self::LinNoResponse => "LIN_TransmissionError",
            Self::LinChecksumError => "LIN_ChecksumError",
            Self::LinSyncError => "LIN_SyncError",
            Self::LinReceiveError => "LIN_ReceiveError",
            Self::LinWakeUp => "LIN_WakeUp",
        }
    }
}
