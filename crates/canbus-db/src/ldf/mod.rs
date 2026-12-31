//! [`Ldf`]: the description of a LIN network.
//!
//! LIN 2.1 and its successors are free or in open implementations. The syntax of the versions
//! is that of `ldfparser`.

#[cfg(feature = "lin")]
mod commands;
mod convert;
mod read;
mod write;

use std::fs;
use std::path::Path;
use std::time::Duration;

use canbus_core::lin::{Checksum, LinId};

pub use convert::LdfValue;
pub(crate) use convert::contents;
pub(crate) use read::read;

use crate::error::{Problem, Report, Result};
use crate::format::LoadOptions;
use crate::signal::ByteOrder;

/// A LIN description file (LDF): the nodes, frames, signals and schedules of a network.
///
/// This has all that is in the file, to read and change it, and [`Ldf::to_text`] writes it.
/// Comments are lost. [`Database::open`](crate::Database::open) also reads such files, for
/// programs that only need signals.
///
/// ```no_run
/// use canbus_db::Ldf;
/// use canbus_core::lin::LinFrame;
///
/// # fn example(frame: LinFrame) -> Result<(), canbus_db::DbError> {
/// let ldf = Ldf::open("door.ldf")?;
/// for (signal, value) in ldf.decode(&frame)? {
///     println!("{}: {value}", signal.name);
/// }
/// let frame = ldf.encode("WindowControl", &[("Direction", "up")])?;
/// # Ok(())
/// # }
/// ```
///
/// With the feature `lin`, `Ldf::schedule` makes a schedule that a master can run.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct Ldf {
    /// The version of LIN, such as `2.1`, `J2602_1_1.0` or `ISO17987:2015`.
    pub protocol_version: String,
    /// The version of the file's language.
    pub language_version: String,
    /// The revision of the file.
    pub file_revision: Option<String>,
    /// In bits per second.
    pub baudrate: u32,
    /// The name of the network.
    pub channel_name: Option<String>,
    /// The order of the bytes in signals, if the file says it. It is only known what little
    /// endian means, so that other files can't be used to decode and encode.
    pub byte_order: Option<ByteOrder>,
    /// The master.
    pub master: LdfMaster,
    /// The names of the slaves.
    pub slaves: Vec<String>,
    /// Which slaves are in one device, for each variant of the network.
    pub compositions: Vec<LdfConfiguration>,
    /// The signals.
    pub signals: Vec<LdfSignal>,
    /// Those of the diagnostic frames. They have no publisher.
    pub diagnostic_signals: Vec<LdfSignal>,
    /// The unconditional frames, which have a slot of their own.
    pub frames: Vec<LdfFrame>,
    /// Slots for frames of the master that are only sent after a change.
    pub sporadic_frames: Vec<SporadicFrame>,
    /// Slots that several slaves share.
    pub event_triggered_frames: Vec<EventTriggeredFrame>,
    /// The frames for diagnostics. They have no publisher.
    pub diagnostic_frames: Vec<LdfFrame>,
    /// The addresses of nodes, in LIN 1.3.
    pub diagnostic_addresses: Vec<(String, u8)>,
    /// More about each slave, from LIN 2.0 on.
    pub node_attributes: Vec<NodeAttributes>,
    /// The schedules.
    pub schedules: Vec<LdfSchedule>,
    /// Signals that belong together, in LIN 1.3.
    pub signal_groups: Vec<SignalGroup>,
    /// What values mean.
    pub encodings: Vec<Encoding>,
    /// Which signals have which encoding.
    pub representations: Vec<Representation>,
    /// What was wrong in the file, if that was tolerated.
    pub warnings: Vec<Problem>,
}

/// The master of a LIN network.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct LdfMaster {
    /// The name.
    pub name: String,
    /// The delays in schedules are multiples of this.
    pub time_base: Duration,
    /// How late a header may be.
    pub jitter: Duration,
    /// The longest header in bits, in SAE J2602.
    pub header_bits: Option<u32>,
    /// How much longer than the shortest time a response may take in percent, in SAE J2602.
    pub response_tolerance: Option<f64>,
}

/// A variant of the network.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct LdfConfiguration {
    /// Its name.
    pub name: String,
    /// Each device with the slaves in it.
    pub devices: Vec<(String, Vec<String>)>,
}

/// The value of a signal as long as there is no other.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Initial {
    /// A number.
    Number(u64),
    /// The bytes of a signal that is an array.
    Bytes(Vec<u8>),
}

/// A signal in an LDF file.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct LdfSignal {
    /// The name.
    pub name: String,
    /// How many bits it has: up to 16, or up to 64 if it is an array of bytes.
    pub width: u32,
    /// The value as long as there is no other. Its kind says whether this is an array.
    pub initial: Initial,
    /// The node that sends it.
    pub publisher: String,
    /// Those that use it.
    pub subscribers: Vec<String>,
}

impl LdfSignal {
    /// A signal that nobody receives.
    pub fn new(name: impl Into<String>, width: u32, publisher: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            width,
            initial: Initial::Number(0),
            publisher: publisher.into(),
            subscribers: Vec::new(),
        }
    }
}

/// A frame in an LDF file.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct LdfFrame {
    /// The name.
    pub name: String,
    /// The identifier.
    pub id: LinId,
    /// The node that sends it.
    pub publisher: String,
    /// How many bytes it has, if the file says it: see [`LdfFrame::len`].
    pub size: Option<u8>,
    /// The names of its signals, and the first bit of each.
    pub signals: Vec<(String, u32)>,
}

impl LdfFrame {
    /// A frame without signals.
    pub fn new(name: impl Into<String>, id: LinId, publisher: impl Into<String>, len: u8) -> Self {
        Self {
            name: name.into(),
            id,
            publisher: publisher.into(),
            size: Some(len),
            signals: Vec::new(),
        }
    }

    /// How many bytes it has. Without a size in the file, the identifier says so.
    #[allow(clippy::len_without_is_empty)] // never empty
    pub fn len(&self) -> u8 {
        self.size.unwrap_or(match self.id.as_raw() {
            0..=0x1F => 2,
            0x20..=0x2F => 4,
            _ => 8,
        })
    }
}

/// A slot for frames of the master that are only sent after a change.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SporadicFrame {
    /// The name.
    pub name: String,
    /// The frames, the most important one first.
    pub frames: Vec<String>,
}

/// A slot that several slaves share: each only answers when its frame has changed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EventTriggeredFrame {
    /// The name.
    pub name: String,
    /// The identifier.
    pub id: LinId,
    /// The schedule that asks for the frames one by one after a collision.
    pub collision_schedule: Option<String>,
    /// The frames. The first byte of each is its protected identifier.
    pub frames: Vec<String>,
}

/// What an LDF file says about a slave, from LIN 2.0 on.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct NodeAttributes {
    /// The name.
    pub name: String,
    /// The version of LIN that it knows.
    pub protocol: Option<String>,
    /// Its address (NAD), after it was assigned.
    pub configured_nad: Option<u8>,
    /// Its address before that. If there is none, it is the same.
    pub initial_nad: Option<u8>,
    /// Which product it is: the numbers of the supplier, the function, and the variant.
    pub product_id: Option<(u16, u16, Option<u8>)>,
    /// The signal that tells of an error in a response.
    pub response_error: Option<String>,
    /// The signals that tell of faults.
    pub fault_state_signals: Vec<String>,
    /// How long it takes from a request to the answer.
    pub p2_min: Option<Duration>,
    /// How long it needs between two frames.
    pub st_min: Option<Duration>,
    /// How long sending a frame may take.
    pub n_as_timeout: Option<Duration>,
    /// How long the next part of a message may take.
    pub n_cr_timeout: Option<Duration>,
    /// The frames whose identifiers can be changed, and in LIN 2.0 their message identifiers.
    pub configurable_frames: Vec<(String, Option<u16>)>,
    /// How much longer than the shortest time a response may take in percent, in SAE J2602.
    pub response_tolerance: Option<f64>,
    /// How long it takes to wake up.
    pub wakeup_time: Option<Duration>,
    /// How long it takes to start.
    pub poweron_time: Option<Duration>,
}

/// A schedule: slots, each with the time until the next.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct LdfSchedule {
    /// The name.
    pub name: String,
    /// The slots.
    pub slots: Vec<(LdfCommand, Duration)>,
}

/// What a slot of a schedule does.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum LdfCommand {
    /// Sends the header of a frame of any kind, and the response if it is the master's.
    Frame(String),
    /// Sends a request for diagnostics, if there is one.
    MasterRequest,
    /// Asks for an answer.
    SlaveResponse,
    /// Gives a node its configured address.
    AssignNad(String),
    /// Gives an address to nodes on a condition: the address so far, what to read, the byte in
    /// it, the mask, what to invert, and the new address.
    ConditionalChangeNad([u8; 6]),
    /// Sends five bytes that only the node's supplier knows.
    DataDump(String, [u8; 5]),
    /// Has a node keep its configuration.
    SaveConfiguration(String),
    /// Gives a node the identifiers of up to four frames, from this one in its list on. Without
    /// protected identifiers, they are those in the file.
    AssignFrameIdRange(String, u8, Option<[u8; 4]>),
    /// Gives a node the identifier of a frame, in LIN 2.0.
    AssignFrameId(String, String),
    /// Takes it away, in LIN 2.0.
    UnassignFrameId(String, String),
    /// Sends these bytes as a request.
    FreeFormat([u8; 8]),
}

/// Signals that belong together, in LIN 1.3.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SignalGroup {
    /// The name.
    pub name: String,
    /// How many bits they have together.
    pub width: u32,
    /// The names of the signals, and the first bit of each.
    pub signals: Vec<(String, u32)>,
}

/// What the values of a signal mean.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Encoding {
    /// The name.
    pub name: String,
    /// The meanings. The first one that has a value counts.
    pub values: Vec<EncodingValue>,
}

/// What some values mean.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum EncodingValue {
    /// One value has a name.
    Logical(u64, Option<String>),
    /// Values are numbers.
    Physical(PhysicalRange),
    /// Each byte of the signal is a decimal digit.
    Bcd,
    /// The signal is a text.
    Ascii,
}

/// Values that are numbers.
#[derive(Debug, Clone, PartialEq)]
pub struct PhysicalRange {
    /// The smallest value as it is in the data,
    pub minimum: u64,
    /// and the largest.
    pub maximum: u64,
    /// What it is multiplied with,
    pub scale: f64,
    /// and what is then added.
    pub offset: f64,
    /// The unit.
    pub unit: Option<String>,
}

/// Which signals have an encoding.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Representation {
    /// The name of the encoding.
    pub encoding: String,
    /// The names of the signals.
    pub signals: Vec<String>,
}

impl Ldf {
    /// Reads a file. The first mistake ends it.
    ///
    /// # Errors
    ///
    /// [`DbError::Io`](crate::DbError::Io) if the file can't be read, and those of
    /// [`Ldf::parse`].
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        Self::open_with(path, &LoadOptions::new())
    }

    /// Reads a file with options. If they are lenient, [`Ldf::warnings`] says what was left out.
    ///
    /// # Errors
    ///
    /// Those of [`Ldf::open`], and [`DbError::UnknownEncoding`](crate::DbError::UnknownEncoding).
    pub fn open_with(path: impl AsRef<Path>, options: &LoadOptions) -> Result<Self> {
        let bytes = fs::read(path)?;
        Self::parse_with(&options.decode(&bytes)?, options)
    }

    /// Reads the text of a file.
    ///
    /// # Errors
    ///
    /// [`DbError::Invalid`](crate::DbError::Invalid) if it has a mistake.
    pub fn parse(text: &str) -> Result<Self> {
        Self::parse_with(text, &LoadOptions::new())
    }

    /// Reads the text of a file with options.
    ///
    /// # Errors
    ///
    /// Those of [`Ldf::parse`].
    pub fn parse_with(text: &str, options: &LoadOptions) -> Result<Self> {
        let mut report = Report {
            strict: !options.lenient,
            warnings: Vec::new(),
        };
        let mut ldf = read(text, &mut report)?;
        ldf.warnings = report.warnings;
        Ok(ldf)
    }

    /// The signal with this name.
    pub fn signal(&self, name: &str) -> Option<&LdfSignal> {
        self.signals.iter().find(|signal| signal.name == name)
    }

    /// The unconditional frame with this name.
    pub fn frame(&self, name: &str) -> Option<&LdfFrame> {
        self.frames.iter().find(|frame| frame.name == name)
    }

    /// What the values of a signal mean, if the file says it.
    pub fn encoding(&self, signal: &str) -> Option<&Encoding> {
        let has = |r: &&Representation| r.signals.iter().any(|name| name == signal);
        let name = &self.representations.iter().find(has)?.encoding;
        self.encodings.iter().find(|e| e.name == *name)
    }

    /// What the file says about a slave.
    pub fn node(&self, name: &str) -> Option<&NodeAttributes> {
        self.node_attributes.iter().find(|node| node.name == name)
    }

    /// The checksum that a frame has: the classic one if a slave that sends or receives it only
    /// knows LIN 1.
    pub fn checksum(&self, frame: &LdfFrame) -> Checksum {
        let is_old = |node: &str| {
            let own = self.node(node).and_then(|node| node.protocol.as_deref());
            own.unwrap_or(&self.protocol_version).starts_with("1.")
        };
        let signals = frame.signals.iter();
        let signals = signals.filter_map(|(name, _)| self.signal(name));
        let mut nodes = signals
            .flat_map(|signal| &signal.subscribers)
            .chain([&frame.publisher])
            .filter(|node| **node != self.master.name);
        let classic = self.protocol_version.starts_with("1.") || nodes.any(|node| is_old(node));
        let checksum = if classic {
            Checksum::Classic
        } else {
            Checksum::Enhanced
        };
        checksum.for_id(frame.id)
    }
}
