//! Fault codes (DTCs) and the reports about them.

use alloc::format;
use alloc::vec::Vec;
use core::fmt;

use crate::codec::Reader;
use crate::error::{Result, UdsError};

bitflags::bitflags! {
    /// The status of a fault code, or a mask to select some by.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    pub struct StatusMask: u8 {
        /// The latest test failed.
        const TEST_FAILED = 0x01;
        /// A test failed in this operation cycle.
        const TEST_FAILED_THIS_CYCLE = 0x02;
        /// A test failed in this operation cycle or the last.
        const PENDING = 0x04;
        /// The fault was there long enough to be stored.
        const CONFIRMED = 0x08;
        /// No test was completed since the codes were cleared.
        const NOT_TESTED_SINCE_CLEAR = 0x10;
        /// A test failed since the codes were cleared.
        const FAILED_SINCE_CLEAR = 0x20;
        /// No test was completed in this operation cycle.
        const NOT_TESTED_THIS_CYCLE = 0x40;
        /// It turns on a warning lamp.
        const WARNING_LAMP = 0x80;
    }
}

/// A fault code of three bytes.
///
/// Displayed as in SAE J2012, such as `P0123-45`: what was bad, and after the dash how.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DtcCode(u32);

impl DtcCode {
    /// All codes, for [`Request::ClearDtcs`](crate::Request::ClearDtcs).
    pub const ALL: Self = Self(0xFF_FFFF);

    /// From a number of three bytes.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if it is larger.
    pub fn new(raw: u32) -> Result<Self> {
        if raw > Self::ALL.0 {
            return Err(UdsError::invalid(format!(
                "the fault code {raw:#X} is too large"
            )));
        }
        Ok(Self(raw))
    }

    /// As a number.
    pub const fn as_raw(self) -> u32 {
        self.0
    }

    pub(crate) fn read(reader: &mut Reader<'_>) -> Result<Self> {
        Ok(Self(reader.u24("fault code")?))
    }

    pub(crate) fn put(self, to: &mut Vec<u8>) {
        to.extend_from_slice(&self.0.to_be_bytes()[1..]);
    }
}

impl fmt::Display for DtcCode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let letter = ['P', 'C', 'B', 'U'][(self.0 >> 22) as usize & 3];
        let (digit, rest) = (self.0 >> 20 & 3, self.0 >> 8 & 0xFFF);
        write!(f, "{letter}{digit}{rest:03X}-{:02X}", self.0 & 0xFF)
    }
}

/// A fault code, and what a report says about it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Dtc {
    /// The code.
    pub code: DtcCode,
    /// Its status, except from [`DtcQuery::Snapshots`] and [`DtcQuery::FaultCounters`].
    pub status: Option<StatusMask>,
    /// How severe it is, if asked for by severity.
    pub severity: Option<u8>,
    /// The functional unit, if asked for by severity.
    pub functional_unit: Option<u8>,
    /// The number of a snapshot record, from [`DtcQuery::Snapshots`].
    pub record: Option<u8>,
    /// How near the fault is to be found: from -128, which is passed, to 127, which is failed.
    /// From [`DtcQuery::FaultCounters`].
    pub fault_counter: Option<i8>,
}

impl Dtc {
    /// A code without anything else.
    pub const fn new(code: DtcCode) -> Self {
        Self {
            code,
            status: None,
            severity: None,
            functional_unit: None,
            record: None,
            fault_counter: None,
        }
    }

    /// With a status.
    #[must_use]
    pub const fn with_status(mut self, status: StatusMask) -> Self {
        self.status = Some(status);
        self
    }

    /// With a severity.
    #[must_use]
    pub const fn with_severity(mut self, severity: u8) -> Self {
        self.severity = Some(severity);
        self
    }

    /// With a functional unit.
    #[must_use]
    pub const fn with_functional_unit(mut self, unit: u8) -> Self {
        self.functional_unit = Some(unit);
        self
    }

    /// With the number of a snapshot record.
    #[must_use]
    pub const fn with_record(mut self, record: u8) -> Self {
        self.record = Some(record);
        self
    }

    /// With a fault detection counter.
    #[must_use]
    pub const fn with_fault_counter(mut self, counter: i8) -> Self {
        self.fault_counter = Some(counter);
        self
    }
}

impl fmt::Display for Dtc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.code)?;
        if let Some(status) = self.status {
            write!(f, ", status {:02X}", status.bits())?;
        }
        if let Some(severity) = self.severity {
            write!(f, ", severity {severity:02X}")?;
        }
        if let Some(record) = self.record {
            write!(f, ", snapshot {record:02X}")?;
        }
        if let Some(counter) = self.fault_counter {
            write!(f, ", fault counter {counter}")?;
        }
        Ok(())
    }
}

/// What to report about fault codes: the sub-functions of `ReadDTCInformation`.
///
/// A record number of `0xFF` asks for all records.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum DtcQuery {
    /// `0x01`: how many have one of these bits in their status.
    CountByStatus(StatusMask),
    /// `0x02`: those that have one of these bits in their status.
    ByStatus(StatusMask),
    /// `0x03`: which snapshots there are.
    Snapshots,
    /// `0x04`: snapshots of the data when a fault was found.
    Snapshot {
        /// The fault.
        code: DtcCode,
        /// Which snapshot.
        record: u8,
    },
    /// `0x06`: other data about a fault, such as how often it was found.
    ExtendedData {
        /// The fault.
        code: DtcCode,
        /// Which record.
        record: u8,
    },
    /// `0x07`: how many have such a severity and status.
    CountBySeverity {
        /// Bits of the severity.
        severity: u8,
        /// Bits of the status.
        status: StatusMask,
    },
    /// `0x08`: those with such a severity and status.
    BySeverity {
        /// Bits of the severity.
        severity: u8,
        /// Bits of the status.
        status: StatusMask,
    },
    /// `0x09`: the severity of one.
    Severity(DtcCode),
    /// `0x0A`: all that the control unit knows.
    Supported,
    /// `0x0B`: the first that failed since the codes were cleared.
    FirstFailed,
    /// `0x0C`: the first that was confirmed.
    FirstConfirmed,
    /// `0x0D`: the one that failed last.
    LastFailed,
    /// `0x0E`: the one that was confirmed last.
    LastConfirmed,
    /// `0x14`: those that are failing, but not failed yet.
    FaultCounters,
    /// `0x15`: those that clearing doesn't remove.
    Permanent,
    /// `0x17`: as [`DtcQuery::ByStatus`], in a memory of the manufacturer.
    InMemory {
        /// Bits of the status.
        status: StatusMask,
        /// Which memory.
        memory: u8,
    },
    /// `0x18`: as [`DtcQuery::Snapshot`], in a memory of the manufacturer.
    SnapshotInMemory {
        /// The fault.
        code: DtcCode,
        /// Which snapshot.
        record: u8,
        /// Which memory.
        memory: u8,
    },
    /// `0x19`: as [`DtcQuery::ExtendedData`], in a memory of the manufacturer.
    ExtendedDataInMemory {
        /// The fault.
        code: DtcCode,
        /// Which record.
        record: u8,
        /// Which memory.
        memory: u8,
    },
    /// `0x42`: those of a group for the worldwide OBD (ISO 27145), such as `0x33` for
    /// emissions.
    WwhObd {
        /// The group.
        group: u8,
        /// Bits of the status.
        status: StatusMask,
        /// Bits of the severity.
        severity: u8,
    },
    /// `0x55`: as [`DtcQuery::Permanent`], of a group for the worldwide OBD. The response has no
    /// severities, as AUTOSAR says; `udsoncan` expects them.
    WwhObdPermanent {
        /// The group.
        group: u8,
    },
    /// Any other, with its parameters as they are.
    Other {
        /// The sub-function.
        report: u8,
        /// What follows it.
        data: Vec<u8>,
    },
}

impl DtcQuery {
    /// The sub-function.
    pub const fn report(&self) -> u8 {
        match self {
            Self::CountByStatus(_) => 0x01,
            Self::ByStatus(_) => 0x02,
            Self::Snapshots => 0x03,
            Self::Snapshot { .. } => 0x04,
            Self::ExtendedData { .. } => 0x06,
            Self::CountBySeverity { .. } => 0x07,
            Self::BySeverity { .. } => 0x08,
            Self::Severity(_) => 0x09,
            Self::Supported => 0x0A,
            Self::FirstFailed => 0x0B,
            Self::FirstConfirmed => 0x0C,
            Self::LastFailed => 0x0D,
            Self::LastConfirmed => 0x0E,
            Self::FaultCounters => 0x14,
            Self::Permanent => 0x15,
            Self::InMemory { .. } => 0x17,
            Self::SnapshotInMemory { .. } => 0x18,
            Self::ExtendedDataInMemory { .. } => 0x19,
            Self::WwhObd { .. } => 0x42,
            Self::WwhObdPermanent { .. } => 0x55,
            Self::Other { report, .. } => *report,
        }
    }

    pub(crate) fn put(&self, to: &mut Vec<u8>) {
        match self {
            Self::CountByStatus(status) | Self::ByStatus(status) => to.push(status.bits()),
            Self::Snapshot { code, record } | Self::ExtendedData { code, record } => {
                code.put(to);
                to.push(*record);
            }
            Self::CountBySeverity { severity, status } | Self::BySeverity { severity, status } => {
                to.extend([*severity, status.bits()]);
            }
            Self::Severity(code) => code.put(to),
            Self::InMemory { status, memory } => to.extend([status.bits(), *memory]),
            Self::SnapshotInMemory {
                code,
                record,
                memory,
            }
            | Self::ExtendedDataInMemory {
                code,
                record,
                memory,
            } => {
                code.put(to);
                to.extend([*record, *memory]);
            }
            Self::WwhObd {
                group,
                status,
                severity,
            } => {
                to.extend([*group, status.bits(), *severity]);
            }
            Self::WwhObdPermanent { group } => to.push(*group),
            Self::Other { data, .. } => to.extend_from_slice(data),
            _ => {}
        }
    }

    pub(crate) fn read(report: u8, r: &mut Reader<'_>) -> Result<Self> {
        let status = |r: &mut Reader<'_>| r.u8("status mask").map(StatusMask::from_bits_retain);
        Ok(match report {
            0x01 => Self::CountByStatus(status(r)?),
            0x02 => Self::ByStatus(status(r)?),
            0x03 => Self::Snapshots,
            0x04 => Self::Snapshot {
                code: DtcCode::read(r)?,
                record: r.u8("record number")?,
            },
            0x06 => Self::ExtendedData {
                code: DtcCode::read(r)?,
                record: r.u8("record number")?,
            },
            0x07 => Self::CountBySeverity {
                severity: r.u8("severity mask")?,
                status: status(r)?,
            },
            0x08 => Self::BySeverity {
                severity: r.u8("severity mask")?,
                status: status(r)?,
            },
            0x09 => Self::Severity(DtcCode::read(r)?),
            0x0A => Self::Supported,
            0x0B => Self::FirstFailed,
            0x0C => Self::FirstConfirmed,
            0x0D => Self::LastFailed,
            0x0E => Self::LastConfirmed,
            0x14 => Self::FaultCounters,
            0x15 => Self::Permanent,
            0x17 => Self::InMemory {
                status: status(r)?,
                memory: r.u8("memory")?,
            },
            0x18 => Self::SnapshotInMemory {
                code: DtcCode::read(r)?,
                record: r.u8("record number")?,
                memory: r.u8("memory")?,
            },
            0x19 => Self::ExtendedDataInMemory {
                code: DtcCode::read(r)?,
                record: r.u8("record number")?,
                memory: r.u8("memory")?,
            },
            0x42 => Self::WwhObd {
                group: r.u8("functional group")?,
                status: status(r)?,
                severity: r.u8("severity mask")?,
            },
            0x55 => Self::WwhObdPermanent {
                group: r.u8("functional group")?,
            },
            _ => Self::Other {
                report,
                data: r.rest(),
            },
        })
    }
}

/// A report about fault codes. Which kind it is follows from the [`DtcQuery`].
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum DtcReport {
    /// How many there are.
    Count {
        /// The sub-function.
        report: u8,
        /// Which bits of the status the control unit has.
        available: StatusMask,
        /// What kind of codes they are, such as 1 for ISO 14229-1.
        format: u8,
        /// How many.
        count: u16,
    },
    /// A list of them.
    List {
        /// The sub-function.
        report: u8,
        /// Which bits of the status the control unit has, if the report says so.
        available: Option<StatusMask>,
        /// The memory or functional group that was asked for.
        group: Option<u8>,
        /// Which bits of the severity it has, for [`DtcQuery::WwhObd`].
        severity_available: Option<u8>,
        /// What kind of codes they are, for the worldwide OBD.
        format: Option<u8>,
        /// The codes.
        dtcs: Vec<Dtc>,
    },
    /// Records about one of them.
    Details {
        /// The sub-function.
        report: u8,
        /// The memory that was asked for.
        memory: Option<u8>,
        /// The code.
        code: DtcCode,
        /// Its status.
        status: StatusMask,
        /// The records, as they are. How long each is, only the manufacturer knows; see
        /// [`snapshots`] and [`extended_data`].
        records: Vec<u8>,
    },
    /// Any other report, as it is.
    Other {
        /// The sub-function.
        report: u8,
        /// What follows it.
        data: Vec<u8>,
    },
}

impl DtcReport {
    /// The sub-function.
    pub const fn report(&self) -> u8 {
        match self {
            Self::Count { report, .. }
            | Self::List { report, .. }
            | Self::Details { report, .. }
            | Self::Other { report, .. } => *report,
        }
    }

    /// An answer to a query that lists codes.
    pub fn list(query: &DtcQuery, available: StatusMask, dtcs: Vec<Dtc>) -> Self {
        let (group, severity_available, format) = match query {
            DtcQuery::InMemory { memory, .. } => (Some(*memory), None, None),
            DtcQuery::WwhObd { group, .. } => (Some(*group), Some(0xFF), Some(4)),
            DtcQuery::WwhObdPermanent { group } => (Some(*group), None, Some(4)),
            _ => (None, None, None),
        };
        let has_status = !matches!(query, DtcQuery::Snapshots | DtcQuery::FaultCounters);
        Self::List {
            report: query.report(),
            available: has_status.then_some(available),
            group,
            severity_available,
            format,
            dtcs,
        }
    }

    pub(crate) fn put(&self, to: &mut Vec<u8>) {
        match self {
            Self::Count {
                available,
                format,
                count,
                ..
            } => {
                to.extend([available.bits(), *format]);
                to.extend(count.to_be_bytes());
            }
            Self::List {
                report,
                available,
                group,
                severity_available,
                format,
                dtcs,
            } => {
                to.extend(group);
                to.extend(available.map(|a| a.bits()));
                to.extend(severity_available);
                to.extend(format);
                for dtc in dtcs {
                    let status = dtc.status.unwrap_or_default().bits();
                    match report {
                        0x08 | 0x09 => {
                            to.extend([
                                dtc.severity.unwrap_or(0),
                                dtc.functional_unit.unwrap_or(0),
                            ]);
                            dtc.code.put(to);
                            to.push(status);
                        }
                        0x42 => {
                            to.push(dtc.severity.unwrap_or(0));
                            dtc.code.put(to);
                            to.push(status);
                        }
                        0x03 => {
                            dtc.code.put(to);
                            to.push(dtc.record.unwrap_or(0));
                        }
                        0x14 => {
                            dtc.code.put(to);
                            to.push(dtc.fault_counter.unwrap_or(0).to_be_bytes()[0]);
                        }
                        _ => {
                            dtc.code.put(to);
                            to.push(status);
                        }
                    }
                }
            }
            Self::Details {
                memory,
                code,
                status,
                records,
                ..
            } => {
                to.extend(memory);
                code.put(to);
                to.push(status.bits());
                to.extend_from_slice(records);
            }
            Self::Other { data, .. } => to.extend_from_slice(data),
        }
    }

    pub(crate) fn read(report: u8, r: &mut Reader<'_>) -> Result<Self> {
        let status = |r: &mut Reader<'_>| r.u8("status").map(StatusMask::from_bits_retain);
        match report {
            0x01 | 0x07 => Ok(Self::Count {
                report,
                available: status(r)?,
                format: r.u8("format")?,
                count: r.u16("count")?,
            }),
            0x04 | 0x06 | 0x18 | 0x19 => Ok(Self::Details {
                report,
                memory: match report {
                    0x18 | 0x19 => Some(r.u8("memory")?),
                    _ => None,
                },
                code: DtcCode::read(r)?,
                status: status(r)?,
                records: r.rest(),
            }),
            0x02 | 0x03 | 0x08..=0x0E | 0x14 | 0x15 | 0x17 | 0x42 | 0x55 => {
                let group = match report {
                    0x17 | 0x42 | 0x55 => Some(r.u8("memory or group")?),
                    _ => None,
                };
                let available = match report {
                    0x03 | 0x14 => None,
                    _ => Some(status(r)?),
                };
                let severity_available = match report {
                    0x42 => Some(r.u8("severity")?),
                    _ => None,
                };
                let format = match report {
                    0x42 | 0x55 => Some(r.u8("format")?),
                    _ => None,
                };
                let mut dtcs = Vec::new();
                while !r.is_empty() {
                    dtcs.push(read_dtc(report, r)?);
                }
                Ok(Self::List {
                    report,
                    available,
                    group,
                    severity_available,
                    format,
                    dtcs,
                })
            }
            _ => Ok(Self::Other {
                report,
                data: r.rest(),
            }),
        }
    }
}

fn read_dtc(report: u8, r: &mut Reader<'_>) -> Result<Dtc> {
    let severity = match report {
        0x08 | 0x09 | 0x42 => Some(r.u8("severity")?),
        _ => None,
    };
    let functional_unit = match report {
        0x08 | 0x09 => Some(r.u8("functional unit")?),
        _ => None,
    };
    let mut dtc = Dtc::new(DtcCode::read(r)?);
    dtc.severity = severity;
    dtc.functional_unit = functional_unit;
    let last = r.u8("status")?;
    match report {
        0x03 => dtc.record = Some(last),
        0x14 => dtc.fault_counter = Some(i8::from_be_bytes([last])),
        _ => dtc.status = Some(StatusMask::from_bits_retain(last)),
    }
    Ok(dtc)
}

/// A snapshot: the values of some data when a fault was found.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Snapshot {
    /// The number of the record.
    pub record: u8,
    /// The data, by identifier.
    pub values: Vec<(u16, Vec<u8>)>,
}

/// Splits the records of a [`DtcQuery::Snapshot`]. The response doesn't say how long the data
/// of each identifier is, so `length` has to.
///
/// # Errors
///
/// [`UdsError::Invalid`] if `length` doesn't know an identifier, and [`UdsError::Malformed`] if
/// the data ends too early.
pub fn snapshots(records: &[u8], length: impl Fn(u16) -> Option<usize>) -> Result<Vec<Snapshot>> {
    let mut r = Reader::new(records);
    let mut snapshots = Vec::new();
    while !r.is_empty() {
        let record = r.u8("record number")?;
        let count = r.u8("number of identifiers")?;
        let mut values = Vec::new();
        for _ in 0..count {
            let id = r.u16("identifier")?;
            let length = length(id).ok_or_else(|| {
                UdsError::invalid(format!("the length of the data {id:#06X} is not known"))
            })?;
            values.push((id, r.take(length, "snapshot data")?.to_vec()));
        }
        snapshots.push(Snapshot { record, values });
    }
    Ok(snapshots)
}

/// Splits the records of a [`DtcQuery::ExtendedData`] into their numbers and data. As with
/// [`snapshots`], `length` has to say how long each is.
///
/// # Errors
///
/// Those of [`snapshots`].
pub fn extended_data(
    records: &[u8],
    length: impl Fn(u8) -> Option<usize>,
) -> Result<Vec<(u8, Vec<u8>)>> {
    let mut r = Reader::new(records);
    let mut split = Vec::new();
    while !r.is_empty() {
        let record = r.u8("record number")?;
        let length = length(record).ok_or_else(|| {
            UdsError::invalid(format!(
                "the length of the record {record:#04X} is not known"
            ))
        })?;
        split.push((record, r.take(length, "record")?.to_vec()));
    }
    Ok(split)
}
