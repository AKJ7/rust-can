//! [`Request`] and [`Response`]: every message of UDS as a type.

use alloc::format;
use alloc::vec::Vec;
use core::time::Duration;

use crate::auth::{AuthenticationRequest, AuthenticationResponse};
use crate::codec::{Reader, put_number, width};
use crate::dtc::{DtcCode, DtcQuery, DtcReport};
use crate::error::{Result, UdsError};
use crate::event::{EventRequest, EventResponse};
use crate::file::{FileRequest, FileResponse};
use crate::memory::MemoryArea;
use crate::secured::SecuredMessage;
use crate::service::{
    CommunicationControl, CommunicationType, IoControl, Nrc, PeriodicRate, Reset, RoutineControl,
    Service, Session,
};

/// The bit of a sub-function that asks for no positive response.
const SUPPRESS: u8 = 0x80;
const NEGATIVE: u8 = 0x7F;

/// A part of some data, for [`Definition::Data`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(clippy::exhaustive_structs)] // all that the message has
pub struct DataPart {
    /// The data.
    pub id: u16,
    /// Its first byte, counted from 1.
    pub position: u8,
    /// How many bytes.
    pub size: u8,
}

/// A change to the identifiers that a client can define.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Definition {
    /// `0x01`: put it together from other data.
    Data {
        /// The identifier to define.
        id: u16,
        /// What it consists of.
        parts: Vec<DataPart>,
    },
    /// `0x02`: put it together from memory.
    Memory {
        /// The identifier to define.
        id: u16,
        /// What it consists of. All need addresses and sizes of the same lengths.
        areas: Vec<MemoryArea>,
    },
    /// `0x03`: forget one, or all.
    Clear {
        /// Which.
        id: Option<u16>,
    },
}

impl Definition {
    const fn kind(&self) -> u8 {
        match self {
            Self::Data { .. } => 1,
            Self::Memory { .. } => 2,
            Self::Clear { .. } => 3,
        }
    }
}

/// Changes the bitrate for diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum LinkControl {
    /// `0x01`: ask whether one is possible, by its number, such as `0x12` for 500 kbit/s.
    VerifyFixed(u8),
    /// `0x02`: ask whether one is possible, in bit/s.
    Verify(u32),
    /// `0x03`: change to the one that was asked for.
    Transition,
}

impl LinkControl {
    pub(crate) const fn kind(self) -> u8 {
        match self {
            Self::VerifyFixed(_) => 1,
            Self::Verify(_) => 2,
            Self::Transition => 3,
        }
    }
}

/// A request to a control unit.
///
/// [`Request::encode`] and [`Request::decode`] are the inverse of each other.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Request {
    /// `0x10`: change the session.
    SessionControl(Session),
    /// `0x11`: restart.
    EcuReset(Reset),
    /// `0x14`: forget fault codes.
    ClearDtcs {
        /// One, a group of them, or [`DtcCode::ALL`].
        group: DtcCode,
        /// The memory of the manufacturer to clear, instead of the usual one.
        memory: Option<u8>,
    },
    /// `0x19`: report fault codes.
    ReadDtcs(DtcQuery),
    /// `0x22`: read data by identifiers.
    ReadData(Vec<u16>),
    /// `0x23`: read memory.
    ReadMemory(MemoryArea),
    /// `0x24`: how to understand some data.
    ReadScaling(u16),
    /// `0x27`: ask for a seed, with an odd level, or send the key, with the even one after it.
    SecurityAccess {
        /// The level.
        level: u8,
        /// The key, or what the seed depends on.
        data: Vec<u8>,
    },
    /// `0x28`: which messages may be received and sent.
    CommunicationControl {
        /// What is allowed.
        control: CommunicationControl,
        /// For which messages.
        kind: CommunicationType,
        /// The node behind it, for the controls that are about one.
        node: Option<u16>,
    },
    /// `0x29`: prove who the client is.
    Authentication(AuthenticationRequest),
    /// `0x2A`: send data again and again.
    ReadPeriodic {
        /// How often, or to stop.
        rate: PeriodicRate,
        /// The last bytes of the identifiers `0xF200` to `0xF2FF`. To stop, none means all.
        ids: Vec<u8>,
    },
    /// `0x2C`: define an identifier.
    DefineData(Definition),
    /// `0x2E`: write data.
    WriteData {
        /// The identifier.
        id: u16,
        /// The data.
        data: Vec<u8>,
    },
    /// `0x2F`: control an input or output.
    IoControl {
        /// The identifier.
        id: u16,
        /// Who controls it.
        control: IoControl,
        /// The state it should have and which parts are meant, if needed.
        data: Vec<u8>,
    },
    /// `0x31`: run a routine.
    RoutineControl {
        /// What to do with it.
        control: RoutineControl,
        /// Which one.
        id: u16,
        /// Its parameters.
        data: Vec<u8>,
    },
    /// `0x34`: announce data for the memory.
    RequestDownload {
        /// How it is compressed, in the upper half, and encrypted. 0 for not at all.
        format: u8,
        /// Where it goes.
        area: MemoryArea,
    },
    /// `0x35`: ask for the data of the memory.
    RequestUpload {
        /// How it is compressed, in the upper half, and encrypted. 0 for not at all.
        format: u8,
        /// Where it is.
        area: MemoryArea,
    },
    /// `0x36`: a block of data, or the request for one.
    TransferData {
        /// Counts the blocks, from 1, and goes on with 0 after 255.
        counter: u8,
        /// The data.
        data: Vec<u8>,
    },
    /// `0x37`: end of the data.
    TransferExit(Vec<u8>),
    /// `0x38`: do something with a file.
    FileTransfer(FileRequest),
    /// `0x3D`: write memory.
    WriteMemory {
        /// Where.
        area: MemoryArea,
        /// The data, as long as the area.
        data: Vec<u8>,
    },
    /// `0x3E`: keep the session.
    TesterPresent,
    /// `0x84`: a protected request.
    Secured(SecuredMessage),
    /// `0x85`: whether to notice faults.
    ControlDtcSetting {
        /// 1 for on and 2 for off; the manufacturer may have others.
        setting: u8,
        /// For which.
        data: Vec<u8>,
    },
    /// `0x86`: answer by itself when something happens.
    ResponseOnEvent(EventRequest),
    /// `0x87`: change the bitrate.
    LinkControl(LinkControl),
    /// Any other, as it is.
    Other {
        /// The service.
        service: Service,
        /// What follows it.
        data: Vec<u8>,
    },
}

impl Request {
    /// The service.
    pub const fn service(&self) -> Service {
        match self {
            Self::SessionControl(_) => Service::SESSION_CONTROL,
            Self::EcuReset(_) => Service::ECU_RESET,
            Self::ClearDtcs { .. } => Service::CLEAR_DTCS,
            Self::ReadDtcs(_) => Service::READ_DTCS,
            Self::ReadData(_) => Service::READ_DATA,
            Self::ReadMemory(_) => Service::READ_MEMORY,
            Self::ReadScaling(_) => Service::READ_SCALING,
            Self::SecurityAccess { .. } => Service::SECURITY_ACCESS,
            Self::CommunicationControl { .. } => Service::COMMUNICATION_CONTROL,
            Self::Authentication(_) => Service::AUTHENTICATION,
            Self::ReadPeriodic { .. } => Service::READ_PERIODIC,
            Self::DefineData(_) => Service::DEFINE_DATA,
            Self::WriteData { .. } => Service::WRITE_DATA,
            Self::IoControl { .. } => Service::IO_CONTROL,
            Self::RoutineControl { .. } => Service::ROUTINE_CONTROL,
            Self::RequestDownload { .. } => Service::REQUEST_DOWNLOAD,
            Self::RequestUpload { .. } => Service::REQUEST_UPLOAD,
            Self::TransferData { .. } => Service::TRANSFER_DATA,
            Self::TransferExit(_) => Service::TRANSFER_EXIT,
            Self::FileTransfer(_) => Service::FILE_TRANSFER,
            Self::WriteMemory { .. } => Service::WRITE_MEMORY,
            Self::TesterPresent => Service::TESTER_PRESENT,
            Self::Secured(_) => Service::SECURED_DATA,
            Self::ControlDtcSetting { .. } => Service::CONTROL_DTC_SETTING,
            Self::ResponseOnEvent(_) => Service::RESPONSE_ON_EVENT,
            Self::LinkControl(_) => Service::LINK_CONTROL,
            Self::Other { service, .. } => *service,
        }
    }

    /// The message for a transport.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if a value doesn't fit.
    #[allow(clippy::too_many_lines)] // one arm for each service
    pub fn encode(&self) -> Result<Vec<u8>> {
        let mut to = alloc::vec![self.service().0];
        match self {
            Self::SessionControl(session) => sub(&mut to, session.0)?,
            Self::EcuReset(reset) => sub(&mut to, reset.0)?,
            Self::ClearDtcs { group, memory } => {
                group.put(&mut to);
                to.extend(memory);
            }
            Self::ReadDtcs(query) => {
                sub(&mut to, query.report())?;
                query.put(&mut to);
            }
            Self::ReadData(ids) => {
                if ids.is_empty() {
                    return Err(UdsError::invalid("there is no identifier to read"));
                }
                to.extend(ids.iter().flat_map(|id| id.to_be_bytes()));
            }
            Self::ReadMemory(area) => area.put(&mut to)?,
            Self::ReadScaling(id) => to.extend(id.to_be_bytes()),
            Self::SecurityAccess { level, data } => {
                sub(&mut to, *level)?;
                to.extend_from_slice(data);
            }
            Self::CommunicationControl {
                control,
                kind,
                node,
            } => {
                sub(&mut to, control.0)?;
                to.push(kind.0);
                if node.is_some() != matches!(control.0, 4 | 5) {
                    return Err(UdsError::invalid(
                        "a node belongs to the controls that are about one, and only to them",
                    ));
                }
                to.extend(node.iter().flat_map(|node| node.to_be_bytes()));
            }
            Self::Authentication(request) => {
                sub(&mut to, request.task())?;
                request.put(&mut to)?;
            }
            Self::ReadPeriodic { rate, ids } => {
                if ids.is_empty() && *rate != PeriodicRate::STOP {
                    return Err(UdsError::invalid("there is no identifier to send"));
                }
                to.push(rate.0);
                to.extend_from_slice(ids);
            }
            Self::DefineData(definition) => {
                sub(&mut to, definition.kind())?;
                put_definition(definition, &mut to)?;
            }
            Self::WriteData { id, data } => {
                to.extend(id.to_be_bytes());
                to.extend_from_slice(data);
            }
            Self::IoControl { id, control, data } => {
                to.extend(id.to_be_bytes());
                to.push(control.0);
                to.extend_from_slice(data);
            }
            Self::RoutineControl { control, id, data } => {
                sub(&mut to, control.0)?;
                to.extend(id.to_be_bytes());
                to.extend_from_slice(data);
            }
            Self::RequestDownload { format, area } | Self::RequestUpload { format, area } => {
                to.push(*format);
                area.put(&mut to)?;
            }
            Self::TransferData { counter, data } => {
                to.push(*counter);
                to.extend_from_slice(data);
            }
            Self::FileTransfer(request) => request.put(&mut to)?,
            Self::WriteMemory { area, data } => {
                if area.size != data.len() as u64 {
                    return Err(UdsError::invalid("the data is not as long as the area"));
                }
                area.put(&mut to)?;
                to.extend_from_slice(data);
            }
            Self::TesterPresent => to.push(0),
            Self::Secured(message) => message.put(&mut to)?,
            Self::ControlDtcSetting { setting, data } => {
                sub(&mut to, *setting)?;
                to.extend_from_slice(data);
            }
            Self::ResponseOnEvent(request) => {
                sub(&mut to, request.kind())?;
                request.put(&mut to)?;
            }
            Self::LinkControl(control) => {
                sub(&mut to, control.kind())?;
                match control {
                    LinkControl::VerifyFixed(number) => to.push(*number),
                    LinkControl::Verify(rate) => {
                        put_number(&mut to, u64::from(*rate), 3, "bitrate")?;
                    }
                    LinkControl::Transition => {}
                }
            }
            Self::TransferExit(data) | Self::Other { data, .. } => to.extend_from_slice(data),
        }
        Ok(to)
    }

    /// The message that asks for no positive response. A refusal comes even so.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if the service always answers, and those of [`Request::encode`].
    pub fn encode_without_response(&self) -> Result<Vec<u8>> {
        let mut message = self.encode()?;
        match message.get_mut(1) {
            Some(sub) if self.service().has_sub_function() => *sub |= SUPPRESS,
            _ => {
                let service = self.service();
                return Err(UdsError::invalid(format!(
                    "{service} always has a response"
                )));
            }
        }
        Ok(message)
    }

    /// Reads a message, and whether it asks for no positive response.
    ///
    /// # Errors
    ///
    /// [`UdsError::Malformed`] if it ends too early or is too long, or has an unknown part.
    #[allow(clippy::too_many_lines)] // one arm for each service
    pub fn decode(message: &[u8]) -> Result<(Self, bool)> {
        let r = &mut Reader::new(message);
        let service = Service(r.u8("service")?);
        let mut suppressed = false;
        let mut sub = |r: &mut Reader<'_>| -> Result<u8> {
            let sub = r.u8("sub-function")?;
            suppressed = sub & SUPPRESS != 0;
            Ok(sub & !SUPPRESS)
        };
        let request = match service {
            Service::SESSION_CONTROL => Self::SessionControl(Session(sub(r)?)),
            Service::ECU_RESET => Self::EcuReset(Reset(sub(r)?)),
            Service::CLEAR_DTCS => Self::ClearDtcs {
                group: DtcCode::read(r)?,
                memory: optional(r)?,
            },
            Service::READ_DTCS => Self::ReadDtcs(DtcQuery::read(sub(r)?, r)?),
            Service::READ_DATA => {
                let mut ids = alloc::vec![r.u16("identifier")?];
                while !r.is_empty() {
                    ids.push(r.u16("identifier")?);
                }
                Self::ReadData(ids)
            }
            Service::READ_MEMORY => Self::ReadMemory(MemoryArea::read(r)?),
            Service::READ_SCALING => Self::ReadScaling(r.u16("identifier")?),
            Service::SECURITY_ACCESS => Self::SecurityAccess {
                level: sub(r)?,
                data: r.rest(),
            },
            Service::COMMUNICATION_CONTROL => {
                let control = CommunicationControl(sub(r)?);
                Self::CommunicationControl {
                    control,
                    kind: CommunicationType(r.u8("communication type")?),
                    node: match control.0 {
                        4 | 5 => Some(r.u16("node")?),
                        _ => None,
                    },
                }
            }
            Service::AUTHENTICATION => {
                Self::Authentication(AuthenticationRequest::read(sub(r)?, r)?)
            }
            Service::READ_PERIODIC => {
                let (rate, ids) = (PeriodicRate(r.u8("rate")?), r.rest());
                if ids.is_empty() && rate != PeriodicRate::STOP {
                    return Err(UdsError::malformed("there is no identifier to send"));
                }
                Self::ReadPeriodic { rate, ids }
            }
            Service::DEFINE_DATA => Self::DefineData(read_definition(sub(r)?, r)?),
            Service::WRITE_DATA => Self::WriteData {
                id: r.u16("identifier")?,
                data: r.rest(),
            },
            Service::IO_CONTROL => Self::IoControl {
                id: r.u16("identifier")?,
                control: IoControl(r.u8("control")?),
                data: r.rest(),
            },
            Service::ROUTINE_CONTROL => Self::RoutineControl {
                control: RoutineControl(sub(r)?),
                id: r.u16("routine")?,
                data: r.rest(),
            },
            Service::REQUEST_DOWNLOAD => Self::RequestDownload {
                format: r.u8("format")?,
                area: MemoryArea::read(r)?,
            },
            Service::REQUEST_UPLOAD => Self::RequestUpload {
                format: r.u8("format")?,
                area: MemoryArea::read(r)?,
            },
            Service::TRANSFER_DATA => Self::TransferData {
                counter: r.u8("counter")?,
                data: r.rest(),
            },
            Service::TRANSFER_EXIT => Self::TransferExit(r.rest()),
            Service::FILE_TRANSFER => Self::FileTransfer(FileRequest::read(r)?),
            Service::WRITE_MEMORY => {
                let (area, data) = (MemoryArea::read(r)?, r.rest());
                if area.size != data.len() as u64 {
                    return Err(UdsError::malformed("the data is not as long as the area"));
                }
                Self::WriteMemory { area, data }
            }
            Service::TESTER_PRESENT => match sub(r)? {
                0 => Self::TesterPresent,
                _ => return Err(UdsError::malformed("TesterPresent has no sub-functions")),
            },
            Service::SECURED_DATA => Self::Secured(SecuredMessage::read(r)?),
            Service::CONTROL_DTC_SETTING => Self::ControlDtcSetting {
                setting: sub(r)?,
                data: r.rest(),
            },
            Service::RESPONSE_ON_EVENT => Self::ResponseOnEvent(EventRequest::read(sub(r)?, r)?),
            Service::LINK_CONTROL => Self::LinkControl(match sub(r)? {
                1 => LinkControl::VerifyFixed(r.u8("bitrate")?),
                2 => LinkControl::Verify(r.u24("bitrate")?),
                3 => LinkControl::Transition,
                other => {
                    let what = format!("there is no link control {other:#04X}");
                    return Err(UdsError::malformed(what));
                }
            }),
            _ => Self::Other {
                service,
                data: r.rest(),
            },
        };
        r.finish()?;
        Ok((request, suppressed))
    }
}

/// Appends a sub-function, which has seven bits.
fn sub(to: &mut Vec<u8>, value: u8) -> Result<()> {
    if value & SUPPRESS != 0 {
        return Err(UdsError::invalid(format!(
            "{value:#04X} is no sub-function, as those have seven bits"
        )));
    }
    to.push(value);
    Ok(())
}

fn optional(r: &mut Reader<'_>) -> Result<Option<u8>> {
    if r.is_empty() {
        return Ok(None);
    }
    r.u8("value").map(Some)
}

fn put_definition(definition: &Definition, to: &mut Vec<u8>) -> Result<()> {
    match definition {
        Definition::Data { id, parts } => {
            if parts.is_empty() || parts.iter().any(|p| p.position == 0 || p.size == 0) {
                return Err(UdsError::invalid(
                    "an identifier needs parts, whose positions and sizes start at 1",
                ));
            }
            to.extend(id.to_be_bytes());
            for part in parts {
                to.extend(part.id.to_be_bytes());
                to.extend([part.position, part.size]);
            }
        }
        Definition::Memory { id, areas } => {
            to.extend(id.to_be_bytes());
            MemoryArea::put_all(areas, to)?;
        }
        Definition::Clear { id } => to.extend(id.iter().flat_map(|id| id.to_be_bytes())),
    }
    Ok(())
}

fn read_definition(kind: u8, r: &mut Reader<'_>) -> Result<Definition> {
    Ok(match kind {
        1 => {
            let id = r.u16("identifier")?;
            let mut parts = Vec::new();
            while parts.is_empty() || !r.is_empty() {
                parts.push(DataPart {
                    id: r.u16("source")?,
                    position: r.u8("position")?,
                    size: r.u8("size")?,
                });
            }
            Definition::Data { id, parts }
        }
        2 => Definition::Memory {
            id: r.u16("identifier")?,
            areas: MemoryArea::read_all(r)?,
        },
        3 => Definition::Clear {
            id: if r.is_empty() {
                None
            } else {
                Some(r.u16("identifier")?)
            },
        },
        _ => {
            let what = format!("there is no way {kind:#04X} to define data");
            return Err(UdsError::malformed(what));
        }
    })
}

/// How long a control unit may take in a session, as it says itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(clippy::exhaustive_structs)] // all that the message has
pub struct SessionTiming {
    /// For an answer (P2). Sent in milliseconds.
    pub p2: Duration,
    /// For an answer after it said that it needs longer (P2*). Sent in steps of 10 ms.
    pub p2_extended: Duration,
}

/// An answer of a control unit.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Response {
    /// The request was refused, or needs longer.
    Negative {
        /// The service that was asked for.
        service: Service,
        /// Why.
        code: Nrc,
    },
    /// To [`Request::SessionControl`].
    SessionControl {
        /// The new session.
        session: Session,
        /// How long answers may take in it. Old control units don't say.
        timing: Option<SessionTiming>,
    },
    /// To [`Request::EcuReset`].
    EcuReset {
        /// The kind.
        reset: Reset,
        /// For how many seconds it will stay off, for
        /// [`Reset::ENABLE_RAPID_POWER_SHUTDOWN`]; 255 if it doesn't know.
        power_down_time: Option<u8>,
    },
    /// To [`Request::ClearDtcs`].
    ClearDtcs,
    /// To [`Request::ReadDtcs`].
    ReadDtcs(DtcReport),
    /// To [`Request::ReadData`].
    ReadData(DataRecords),
    /// To [`Request::ReadMemory`].
    ReadMemory(Vec<u8>),
    /// To [`Request::ReadScaling`].
    ReadScaling {
        /// The identifier.
        id: u16,
        /// How to understand it: see [`scaling`].
        scaling: Vec<u8>,
    },
    /// To [`Request::SecurityAccess`].
    SecurityAccess {
        /// The level.
        level: u8,
        /// The seed, or nothing after a key.
        seed: Vec<u8>,
    },
    /// To [`Request::CommunicationControl`].
    CommunicationControl(CommunicationControl),
    /// To [`Request::Authentication`].
    Authentication(AuthenticationResponse),
    /// To [`Request::ReadPeriodic`]. The data comes in messages of its own.
    ReadPeriodic,
    /// Data that was asked for with [`Request::ReadPeriodic`], from control units that send it
    /// like a response.
    PeriodicData {
        /// The last byte of the identifier.
        id: u8,
        /// The data.
        data: Vec<u8>,
    },
    /// To [`Request::DefineData`].
    DefineData {
        /// What was done: 1 and 2 define, and 3 forgets.
        kind: u8,
        /// The identifier, unless it was about all.
        id: Option<u16>,
    },
    /// To [`Request::WriteData`].
    WriteData(u16),
    /// To [`Request::IoControl`].
    IoControl {
        /// The identifier.
        id: u16,
        /// Who controls it now.
        control: IoControl,
        /// The state it has.
        data: Vec<u8>,
    },
    /// To [`Request::RoutineControl`].
    RoutineControl {
        /// What was done.
        control: RoutineControl,
        /// The routine.
        id: u16,
        /// What it says.
        data: Vec<u8>,
    },
    /// To [`Request::RequestDownload`].
    RequestDownload {
        /// How long a [`Request::TransferData`] may be, with its first two bytes.
        max_block_len: u64,
    },
    /// To [`Request::RequestUpload`].
    RequestUpload {
        /// How long a [`Response::TransferData`] may be, with its first two bytes.
        max_block_len: u64,
    },
    /// To [`Request::TransferData`].
    TransferData {
        /// That of the request.
        counter: u8,
        /// The data that was asked for.
        data: Vec<u8>,
    },
    /// To [`Request::TransferExit`].
    TransferExit(Vec<u8>),
    /// To [`Request::FileTransfer`].
    FileTransfer(FileResponse),
    /// To [`Request::WriteMemory`].
    WriteMemory(MemoryArea),
    /// To [`Request::TesterPresent`].
    TesterPresent,
    /// To [`Request::Secured`].
    Secured(SecuredMessage),
    /// To [`Request::ControlDtcSetting`].
    ControlDtcSetting(u8),
    /// To [`Request::ResponseOnEvent`].
    ResponseOnEvent(EventResponse),
    /// To [`Request::LinkControl`].
    LinkControl(u8),
    /// Any other, as it is.
    Other {
        /// The service of the request.
        service: Service,
        /// What follows it.
        data: Vec<u8>,
    },
}

/// The data of a [`Response::ReadData`]: identifiers, each followed by its data. How long
/// that is, the message doesn't say.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct DataRecords(Vec<u8>);

impl DataRecords {
    /// Puts together some data.
    pub fn new<'a>(records: impl IntoIterator<Item = (u16, &'a [u8])>) -> Self {
        let mut all = Vec::new();
        for (id, data) in records {
            all.extend(id.to_be_bytes());
            all.extend_from_slice(data);
        }
        Self(all)
    }

    /// All as it is.
    pub fn as_bytes(&self) -> &[u8] {
        &self.0
    }

    /// The data, if only this one was asked for.
    ///
    /// # Errors
    ///
    /// [`UdsError::Malformed`] if it is for another identifier.
    pub fn single(&self, id: u16) -> Result<&[u8]> {
        self.0.strip_prefix(&id.to_be_bytes()).ok_or_else(|| {
            UdsError::malformed(format!("the answer is not about the data {id:#06X}"))
        })
    }

    /// The data for each of the identifiers that were asked for, in the same order. `length`
    /// says how long each is. Only for the last, it need not know.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Invalid`] if `length` doesn't know one.
    /// - [`UdsError::Malformed`] if the data is not about these.
    pub fn split(
        &self,
        ids: &[u16],
        length: impl Fn(u16) -> Option<usize>,
    ) -> Result<Vec<(u16, Vec<u8>)>> {
        let mut r = Reader::new(&self.0);
        let mut records = Vec::with_capacity(ids.len());
        for (index, id) in ids.iter().enumerate() {
            let found = r.u16("identifier")?;
            if found != *id {
                let what = format!("the data {found:#06X} came instead of {id:#06X}");
                return Err(UdsError::malformed(what));
            }
            let data = match length(*id) {
                Some(length) => r.take(length, "data")?.to_vec(),
                None if index + 1 == ids.len() => r.rest(),
                None => {
                    let what = format!("the length of the data {id:#06X} is not known");
                    return Err(UdsError::invalid(what));
                }
            };
            records.push((*id, data));
        }
        r.finish()?;
        Ok(records)
    }
}

/// One element of the scaling of some data.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Scaling {
    /// What kind of value it is, such as 0 for a number without a sign and 6 for text.
    pub kind: u8,
    /// How many bytes it has.
    pub length: u8,
    /// A formula, or a unit, for the kinds 9 and 10. For 2 and 3, all the rest, as its length
    /// isn't in any free source.
    pub extension: Vec<u8>,
}

/// Splits the scaling of a [`Response::ReadScaling`].
///
/// # Errors
///
/// [`UdsError::Malformed`] if it ends too early.
pub fn scaling(bytes: &[u8]) -> Result<Vec<Scaling>> {
    let mut r = Reader::new(bytes);
    let mut elements = Vec::new();
    while !r.is_empty() {
        let byte = r.u8("scaling")?;
        let (kind, length) = (byte >> 4, byte & 0x0F);
        let extension = match kind {
            2 | 3 => r.rest(),
            9 | 10 => r.take(length.into(), "extension of the scaling")?.to_vec(),
            _ => Vec::new(),
        };
        elements.push(Scaling {
            kind,
            length,
            extension,
        });
    }
    Ok(elements)
}

fn put_block_len(to: &mut Vec<u8>, length: u64) -> Result<()> {
    let bytes = width(length);
    to.push(bytes << 4);
    put_number(to, length, bytes, "block length")
}

fn read_block_len(r: &mut Reader<'_>) -> Result<u64> {
    let bytes = r.u8("length of the block length")? >> 4;
    if bytes == 0 {
        return Err(UdsError::malformed("the block length has no bytes"));
    }
    r.number(bytes.into(), "block length")
}

impl Response {
    /// A refusal.
    pub const fn negative(service: Service, code: Nrc) -> Self {
        Self::Negative { service, code }
    }

    /// The service that is answered.
    pub const fn service(&self) -> Service {
        match self {
            Self::Negative { service, .. } | Self::Other { service, .. } => *service,
            Self::SessionControl { .. } => Service::SESSION_CONTROL,
            Self::EcuReset { .. } => Service::ECU_RESET,
            Self::ClearDtcs => Service::CLEAR_DTCS,
            Self::ReadDtcs(_) => Service::READ_DTCS,
            Self::ReadData(_) => Service::READ_DATA,
            Self::ReadMemory(_) => Service::READ_MEMORY,
            Self::ReadScaling { .. } => Service::READ_SCALING,
            Self::SecurityAccess { .. } => Service::SECURITY_ACCESS,
            Self::CommunicationControl(_) => Service::COMMUNICATION_CONTROL,
            Self::Authentication(_) => Service::AUTHENTICATION,
            Self::ReadPeriodic | Self::PeriodicData { .. } => Service::READ_PERIODIC,
            Self::DefineData { .. } => Service::DEFINE_DATA,
            Self::WriteData(_) => Service::WRITE_DATA,
            Self::IoControl { .. } => Service::IO_CONTROL,
            Self::RoutineControl { .. } => Service::ROUTINE_CONTROL,
            Self::RequestDownload { .. } => Service::REQUEST_DOWNLOAD,
            Self::RequestUpload { .. } => Service::REQUEST_UPLOAD,
            Self::TransferData { .. } => Service::TRANSFER_DATA,
            Self::TransferExit(_) => Service::TRANSFER_EXIT,
            Self::FileTransfer(_) => Service::FILE_TRANSFER,
            Self::WriteMemory(_) => Service::WRITE_MEMORY,
            Self::TesterPresent => Service::TESTER_PRESENT,
            Self::Secured(_) => Service::SECURED_DATA,
            Self::ControlDtcSetting(_) => Service::CONTROL_DTC_SETTING,
            Self::ResponseOnEvent(_) => Service::RESPONSE_ON_EVENT,
            Self::LinkControl(_) => Service::LINK_CONTROL,
        }
    }

    /// The message for a transport.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if a value doesn't fit.
    pub fn encode(&self) -> Result<Vec<u8>> {
        if let Self::Negative { service, code } = self {
            return Ok(alloc::vec![NEGATIVE, service.0, code.0]);
        }
        let mut to = alloc::vec![self.service().response()];
        match self {
            Self::SessionControl { session, timing } => {
                to.push(session.0);
                if let Some(timing) = timing {
                    let (p2, extended) = (timing.p2.as_millis(), timing.p2_extended.as_millis());
                    for number in [p2, extended / 10] {
                        let number = u16::try_from(number).unwrap_or(u16::MAX);
                        to.extend(number.to_be_bytes());
                    }
                }
            }
            Self::EcuReset {
                reset,
                power_down_time,
            } => {
                to.push(reset.0);
                to.extend(power_down_time);
            }
            Self::ReadDtcs(report) => {
                to.push(report.report());
                report.put(&mut to);
            }
            Self::ReadScaling { id, scaling } => {
                to.extend(id.to_be_bytes());
                to.extend_from_slice(scaling);
            }
            Self::SecurityAccess { level, seed } => {
                to.push(*level);
                to.extend_from_slice(seed);
            }
            Self::CommunicationControl(control) => to.push(control.0),
            Self::Authentication(response) => {
                to.push(response.task);
                response.put(&mut to)?;
            }
            Self::PeriodicData { id, data } => {
                to.push(*id);
                to.extend_from_slice(data);
            }
            Self::DefineData { kind, id } => {
                to.push(*kind);
                to.extend(id.iter().flat_map(|id| id.to_be_bytes()));
            }
            Self::WriteData(id) => to.extend(id.to_be_bytes()),
            Self::IoControl { id, control, data } => {
                to.extend(id.to_be_bytes());
                to.push(control.0);
                to.extend_from_slice(data);
            }
            Self::RoutineControl { control, id, data } => {
                to.push(control.0);
                to.extend(id.to_be_bytes());
                to.extend_from_slice(data);
            }
            Self::RequestDownload { max_block_len } | Self::RequestUpload { max_block_len } => {
                put_block_len(&mut to, *max_block_len)?;
            }
            Self::TransferData { counter, data } => {
                to.push(*counter);
                to.extend_from_slice(data);
            }
            Self::FileTransfer(response) => response.put(&mut to)?,
            Self::WriteMemory(area) => area.put(&mut to)?,
            Self::TesterPresent => to.push(0),
            Self::Secured(message) => message.put(&mut to)?,
            Self::ControlDtcSetting(sub) | Self::LinkControl(sub) => to.push(*sub),
            Self::ResponseOnEvent(response) => {
                to.push(response.kind);
                response.put(&mut to);
            }
            Self::ReadData(DataRecords(data))
            | Self::ReadMemory(data)
            | Self::TransferExit(data)
            | Self::Other { data, .. } => to.extend_from_slice(data),
            Self::Negative { .. } | Self::ClearDtcs | Self::ReadPeriodic => {}
        }
        Ok(to)
    }

    /// Reads a message.
    ///
    /// # Errors
    ///
    /// [`UdsError::Malformed`] if it is a request, ends too early or is too long.
    #[allow(clippy::too_many_lines)] // one arm for each service
    pub fn decode(message: &[u8]) -> Result<Self> {
        let r = &mut Reader::new(message);
        let first = r.u8("service")?;
        if first == NEGATIVE {
            let (service, code) = (Service(r.u8("service")?), Nrc(r.u8("code")?));
            // Some control units send more than they should, which says nothing.
            return Ok(Self::Negative { service, code });
        }
        if first & 0x40 == 0 {
            return Err(UdsError::malformed(format!(
                "{first:#04X} starts no response"
            )));
        }
        let service = Service(first & !0x40);
        let response = match service {
            Service::SESSION_CONTROL => {
                let session = Session(r.u8("session")?);
                let timing = if r.is_empty() {
                    None
                } else {
                    Some(SessionTiming {
                        p2: Duration::from_millis(r.u16("P2")?.into()),
                        p2_extended: Duration::from_millis(u64::from(r.u16("P2*")?) * 10),
                    })
                };
                Self::SessionControl { session, timing }
            }
            Service::ECU_RESET => Self::EcuReset {
                reset: Reset(r.u8("reset")?),
                power_down_time: optional(r)?,
            },
            Service::CLEAR_DTCS => Self::ClearDtcs,
            Service::READ_DTCS => Self::ReadDtcs(DtcReport::read(r.u8("report")?, r)?),
            Service::READ_DATA => {
                let data = r.rest();
                if data.len() < 2 {
                    return Err(UdsError::malformed("the data has no identifier"));
                }
                Self::ReadData(DataRecords(data))
            }
            Service::READ_MEMORY => Self::ReadMemory(r.rest()),
            Service::READ_SCALING => Self::ReadScaling {
                id: r.u16("identifier")?,
                scaling: r.rest(),
            },
            Service::SECURITY_ACCESS => Self::SecurityAccess {
                level: r.u8("level")?,
                seed: r.rest(),
            },
            Service::COMMUNICATION_CONTROL => {
                Self::CommunicationControl(CommunicationControl(r.u8("control")?))
            }
            Service::AUTHENTICATION => {
                Self::Authentication(AuthenticationResponse::read(r.u8("task")?, r)?)
            }
            Service::READ_PERIODIC if r.is_empty() => Self::ReadPeriodic,
            Service::READ_PERIODIC => Self::PeriodicData {
                id: r.u8("identifier")?,
                data: r.rest(),
            },
            Service::DEFINE_DATA => Self::DefineData {
                kind: r.u8("definition")?,
                id: if r.is_empty() {
                    None
                } else {
                    Some(r.u16("identifier")?)
                },
            },
            Service::WRITE_DATA => Self::WriteData(r.u16("identifier")?),
            Service::IO_CONTROL => Self::IoControl {
                id: r.u16("identifier")?,
                control: IoControl(r.u8("control")?),
                data: r.rest(),
            },
            Service::ROUTINE_CONTROL => Self::RoutineControl {
                control: RoutineControl(r.u8("control")?),
                id: r.u16("routine")?,
                data: r.rest(),
            },
            Service::REQUEST_DOWNLOAD => Self::RequestDownload {
                max_block_len: read_block_len(r)?,
            },
            Service::REQUEST_UPLOAD => Self::RequestUpload {
                max_block_len: read_block_len(r)?,
            },
            Service::TRANSFER_DATA => Self::TransferData {
                counter: r.u8("counter")?,
                data: r.rest(),
            },
            Service::TRANSFER_EXIT => Self::TransferExit(r.rest()),
            Service::FILE_TRANSFER => Self::FileTransfer(FileResponse::read(r)?),
            Service::WRITE_MEMORY => Self::WriteMemory(MemoryArea::read(r)?),
            Service::TESTER_PRESENT => {
                r.u8("sub-function")?;
                Self::TesterPresent
            }
            Service::SECURED_DATA => Self::Secured(SecuredMessage::read(r)?),
            Service::CONTROL_DTC_SETTING => Self::ControlDtcSetting(r.u8("setting")?),
            Service::RESPONSE_ON_EVENT => {
                Self::ResponseOnEvent(EventResponse::read(r.u8("event")?, r)?)
            }
            Service::LINK_CONTROL => Self::LinkControl(r.u8("control")?),
            _ => Self::Other {
                service,
                data: r.rest(),
            },
        };
        r.finish()?;
        Ok(response)
    }
}

/// Whether a message answers a request: a refusal of its service, or a response that repeats
/// what the request was about. Others are late answers to an earlier request, or were sent by
/// the control unit itself.
pub(crate) fn answers(request: &[u8], message: &[u8]) -> bool {
    let (Some(&service), Some(&first)) = (request.first(), message.first()) else {
        return false;
    };
    if first == NEGATIVE {
        return message.get(1) == Some(&service) && message.len() > 2;
    }
    if first != service | 0x40 {
        return false;
    }
    // How many bytes after the service are repeated.
    let repeated = match service {
        0x10 | 0x11 | 0x19 | 0x27 | 0x28 | 0x29 | 0x2C | 0x36 | 0x38 | 0x3E | 0x85 | 0x86
        | 0x87 => 1,
        0x22 | 0x24 | 0x2E | 0x2F => 2,
        0x31 => 3,
        // With more it is data.
        0x2A => return message.len() == 1,
        _ => 0,
    };
    let (Some(asked), Some(answered)) = (request.get(1..=repeated), message.get(1..=repeated))
    else {
        return repeated == 0;
    };
    let mask = if Service(service).has_sub_function() {
        !SUPPRESS
    } else {
        0xFF
    };
    let mut pairs = asked.iter().zip(answered);
    pairs.next().is_none_or(|(a, b)| a & mask == b & mask) && pairs.all(|(a, b)| a == b)
}
