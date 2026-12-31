//! [`Message`]: what is sent, and [`Assembler`], which finds messages in a stream of bytes.

use crate::codes::{
    ActivationCode, ActivationType, DiagnosticNackCode, NackCode, NodeType, PowerMode, Version,
};

/// Version, inverse version, type and length.
const HEADER: usize = 8;

/// Which vehicles are to answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Identification {
    /// All of them.
    #[default]
    All,
    /// The one with this entity identification, usually a MAC address.
    Eid([u8; 6]),
    /// The one with this vehicle identification number.
    Vin([u8; 17]),
}

/// What a vehicle says about itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Announcement {
    /// The vehicle identification number, as ASCII. All 0x00 or 0xFF if it isn't known yet.
    pub vin: [u8; 17],
    /// The address of the control unit that answers.
    pub address: u16,
    /// Its entity identification, usually its MAC address.
    pub eid: [u8; 6],
    /// The same of the group that it belongs to.
    pub gid: [u8; 6],
    /// 0x10 if the manufacturer's own security has to be activated.
    pub further_action: u8,
    /// 0x00 if all of the vehicle know the VIN, 0x10 if not. Older vehicles don't say.
    pub sync_status: Option<u8>,
}

impl Announcement {
    /// Of a vehicle with this VIN, of which up to 17 characters are used, at this address.
    pub fn new(vin: &str, address: u16) -> Self {
        let mut bytes = [0; 17];
        for (to, from) in bytes.iter_mut().zip(vin.bytes()) {
            *to = from;
        }
        Self {
            vin: bytes,
            address,
            eid: [0; 6],
            gid: [0; 6],
            further_action: 0,
            sync_status: None,
        }
    }

    /// With this entity identification, which is also used for the group.
    #[must_use]
    pub const fn with_eid(mut self, eid: [u8; 6]) -> Self {
        self.eid = eid;
        self.gid = eid;
        self
    }

    /// The VIN as text. Empty if the vehicle doesn't know it.
    pub fn vin(&self) -> String {
        let unset = |b: char| matches!(b, '\0' | '\u{FFFD}' | '\u{FF}');
        let text: String = self.vin.iter().map(|b| char::from(*b)).collect();
        text.trim_matches(unset).to_owned()
    }

    fn matches(&self, which: &Identification) -> bool {
        match which {
            Identification::All => true,
            Identification::Eid(eid) => *eid == self.eid,
            Identification::Vin(vin) => *vin == self.vin,
        }
    }

    /// Whether this vehicle is to answer such a request.
    pub(crate) fn answers(&self, which: &Identification) -> bool {
        self.matches(which)
    }
}

/// What a gateway or node says about its connections.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct EntityStatus {
    /// What it is.
    pub node_type: NodeType,
    /// How many testers can be connected at once.
    pub max_sockets: u8,
    /// How many are.
    pub open_sockets: u8,
    /// The longest diagnostic message that it takes, if it says so.
    pub max_data_size: Option<u32>,
}

impl EntityStatus {
    /// A status without a limit for messages.
    pub const fn new(node_type: NodeType, max_sockets: u8, open_sockets: u8) -> Self {
        Self {
            node_type,
            max_sockets,
            open_sockets,
            max_data_size: None,
        }
    }
}

/// A message of the protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Message {
    /// A message was refused.
    Nack(NackCode),
    /// Vehicles are to say who they are.
    IdentificationRequest(Identification),
    /// A vehicle says who it is, when asked or when it appears.
    Announcement(Announcement),
    /// A tester wants to use its connection.
    ActivationRequest {
        /// The tester's address.
        source: u16,
        /// What for.
        kind: ActivationType,
        /// The manufacturer's own data.
        oem: Option<[u8; 4]>,
    },
    /// The answer to that.
    ActivationResponse {
        /// The tester's address.
        tester: u16,
        /// The address of the gateway or node.
        entity: u16,
        /// What came of it.
        code: ActivationCode,
        /// The manufacturer's own data.
        oem: Option<[u8; 4]>,
    },
    /// Is this connection still used?
    AliveRequest,
    /// Yes, by the tester with this address.
    AliveResponse(u16),
    /// Asks for an [`EntityStatus`].
    StatusRequest,
    /// The answer to that.
    Status(EntityStatus),
    /// Asks for a [`PowerMode`].
    PowerModeRequest,
    /// The answer to that.
    PowerMode(PowerMode),
    /// A UDS message.
    Diagnostic {
        /// Who sent it.
        source: u16,
        /// Who it is for.
        target: u16,
        /// The UDS message.
        data: Vec<u8>,
    },
    /// A diagnostic message is on its way to its control unit.
    DiagnosticAck {
        /// The control unit.
        source: u16,
        /// The tester.
        target: u16,
    },
    /// A diagnostic message was refused.
    DiagnosticNack {
        /// The control unit.
        source: u16,
        /// The tester.
        target: u16,
        /// Why.
        code: DiagnosticNackCode,
    },
    /// A message of another type.
    Other {
        /// Its type.
        kind: u16,
        /// What follows the header.
        payload: Vec<u8>,
    },
}

impl Message {
    /// The number of its type.
    pub const fn kind(&self) -> u16 {
        match self {
            Self::Nack(_) => 0x0000,
            Self::IdentificationRequest(Identification::All) => 0x0001,
            Self::IdentificationRequest(Identification::Eid(_)) => 0x0002,
            Self::IdentificationRequest(Identification::Vin(_)) => 0x0003,
            Self::Announcement(_) => 0x0004,
            Self::ActivationRequest { .. } => 0x0005,
            Self::ActivationResponse { .. } => 0x0006,
            Self::AliveRequest => 0x0007,
            Self::AliveResponse(_) => 0x0008,
            Self::StatusRequest => 0x4001,
            Self::Status(_) => 0x4002,
            Self::PowerModeRequest => 0x4003,
            Self::PowerMode(_) => 0x4004,
            Self::Diagnostic { .. } => 0x8001,
            Self::DiagnosticAck { .. } => 0x8002,
            Self::DiagnosticNack { .. } => 0x8003,
            Self::Other { kind, .. } => *kind,
        }
    }

    /// The bytes to send. Data of more than 4 GB, which can't be sent, is cut off.
    pub fn encode(&self, version: Version) -> Vec<u8> {
        let mut out = vec![version.0, !version.0];
        out.extend(self.kind().to_be_bytes());
        out.extend([0; 4]);
        self.payload(&mut out);
        let len = u32::try_from(out.len() - HEADER).unwrap_or(u32::MAX);
        out[4..HEADER].copy_from_slice(&len.to_be_bytes());
        out
    }

    fn payload(&self, out: &mut Vec<u8>) {
        let addresses = |out: &mut Vec<u8>, a: u16, b: u16| {
            out.extend(a.to_be_bytes());
            out.extend(b.to_be_bytes());
        };
        match self {
            Self::Nack(code) => out.push(code.0),
            Self::IdentificationRequest(Identification::Eid(eid)) => out.extend(eid),
            Self::IdentificationRequest(Identification::Vin(vin)) => out.extend(vin),
            Self::Announcement(a) => {
                out.extend(a.vin);
                out.extend(a.address.to_be_bytes());
                out.extend(a.eid);
                out.extend(a.gid);
                out.push(a.further_action);
                out.extend(a.sync_status);
            }
            Self::ActivationRequest { source, kind, oem } => {
                out.extend(source.to_be_bytes());
                out.push(kind.0);
                out.extend([0; 4]);
                out.extend(oem.iter().flatten());
            }
            Self::ActivationResponse {
                tester,
                entity,
                code,
                oem,
            } => {
                addresses(out, *tester, *entity);
                out.push(code.0);
                out.extend([0; 4]);
                out.extend(oem.iter().flatten());
            }
            Self::AliveResponse(source) => out.extend(source.to_be_bytes()),
            Self::Status(s) => {
                out.extend([s.node_type.0, s.max_sockets, s.open_sockets]);
                out.extend(s.max_data_size.iter().flat_map(|n| n.to_be_bytes()));
            }
            Self::PowerMode(mode) => out.push(mode.0),
            Self::Diagnostic {
                source,
                target,
                data,
            } => {
                addresses(out, *source, *target);
                out.extend(data);
            }
            Self::DiagnosticAck { source, target } => {
                addresses(out, *source, *target);
                out.push(0);
            }
            Self::DiagnosticNack {
                source,
                target,
                code,
            } => {
                addresses(out, *source, *target);
                out.push(code.0);
            }
            Self::Other { payload, .. } => out.extend(payload),
            Self::IdentificationRequest(Identification::All)
            | Self::AliveRequest
            | Self::StatusRequest
            | Self::PowerModeRequest => {}
        }
    }

    /// The message that a datagram holds. What follows it is ignored.
    ///
    /// # Errors
    ///
    /// The code to refuse it with.
    pub fn decode(datagram: &[u8]) -> Result<(Version, Self), NackCode> {
        let header = Header::decode(datagram)?.ok_or(NackCode::INVALID_LENGTH)?;
        let payload = datagram[HEADER..]
            .get(..header.len)
            .ok_or(NackCode::INVALID_LENGTH)?;
        Ok((header.version, Self::decode_payload(header.kind, payload)?))
    }

    fn decode_payload(kind: u16, payload: &[u8]) -> Result<Self, NackCode> {
        let invalid = NackCode::INVALID_LENGTH;
        let oem = |at: usize| match payload.len().checked_sub(at) {
            Some(0) => Ok(None),
            Some(4) => Ok(payload[at..].first_chunk().copied()),
            _ => Err(invalid),
        };
        let word = |at: usize| {
            let bytes = payload.get(at..).and_then(<[u8]>::first_chunk);
            bytes.map(|b| u16::from_be_bytes(*b)).ok_or(invalid)
        };
        let byte = |at: usize| payload.get(at).copied().ok_or(invalid);
        let exactly = |message: Self| payload.is_empty().then_some(message).ok_or(invalid);
        Ok(match kind {
            0x0000 => Self::Nack(NackCode(byte(0)?)),
            0x0001 => exactly(Self::IdentificationRequest(Identification::All))?,
            0x0002 => {
                let eid = payload.try_into().map_err(|_| invalid)?;
                Self::IdentificationRequest(Identification::Eid(eid))
            }
            0x0003 => {
                let vin = payload.try_into().map_err(|_| invalid)?;
                Self::IdentificationRequest(Identification::Vin(vin))
            }
            0x0004 => {
                let (32 | 33, Some(vin)) = (payload.len(), payload.first_chunk()) else {
                    return Err(invalid);
                };
                let id = |at: usize| payload[at..].first_chunk().copied().ok_or(invalid);
                Self::Announcement(Announcement {
                    vin: *vin,
                    address: word(17)?,
                    eid: id(19)?,
                    gid: id(25)?,
                    further_action: byte(31)?,
                    sync_status: payload.get(32).copied(),
                })
            }
            0x0005 => Self::ActivationRequest {
                source: word(0)?,
                kind: ActivationType(byte(2)?),
                oem: oem(7)?,
            },
            0x0006 => Self::ActivationResponse {
                tester: word(0)?,
                entity: word(2)?,
                code: ActivationCode(byte(4)?),
                oem: oem(9)?,
            },
            0x0007 => exactly(Self::AliveRequest)?,
            0x0008 => Self::AliveResponse(word(0)?),
            0x4001 => exactly(Self::StatusRequest)?,
            0x4002 => {
                let max_data_size = match payload.len() {
                    3 => None,
                    7 => payload[3..].first_chunk().map(|b| u32::from_be_bytes(*b)),
                    _ => return Err(invalid),
                };
                Self::Status(EntityStatus {
                    node_type: NodeType(byte(0)?),
                    max_sockets: byte(1)?,
                    open_sockets: byte(2)?,
                    max_data_size,
                })
            }
            0x4003 => exactly(Self::PowerModeRequest)?,
            0x4004 => Self::PowerMode(PowerMode(byte(0)?)),
            0x8001 if payload.len() > 4 => Self::Diagnostic {
                source: word(0)?,
                target: word(2)?,
                data: payload[4..].to_vec(),
            },
            0x8001 => return Err(invalid),
            // What follows the code is the start of the message that it is about.
            0x8002 => {
                byte(4)?;
                Self::DiagnosticAck {
                    source: word(0)?,
                    target: word(2)?,
                }
            }
            0x8003 => Self::DiagnosticNack {
                source: word(0)?,
                target: word(2)?,
                code: DiagnosticNackCode(byte(4)?),
            },
            _ => Self::Other {
                kind,
                payload: payload.to_vec(),
            },
        })
    }
}

struct Header {
    version: Version,
    kind: u16,
    len: usize,
}

impl Header {
    /// `None` if there are not enough bytes yet.
    fn decode(bytes: &[u8]) -> Result<Option<Self>, NackCode> {
        let Some(&[version, inverse, k0, k1, l0, l1, l2, l3]) = bytes.first_chunk::<HEADER>()
        else {
            return Ok(None);
        };
        if version != !inverse || !matches!(version, 0x01..=0x04 | 0xFF) {
            return Err(NackCode::INCORRECT_PATTERN);
        }
        let len = u32::from_be_bytes([l0, l1, l2, l3]);
        Ok(Some(Self {
            version: Version(version),
            kind: u16::from_be_bytes([k0, k1]),
            len: usize::try_from(len).map_err(|_| NackCode::TOO_LARGE)?,
        }))
    }
}

/// Finds the messages in a stream of bytes, however it is split.
///
/// A length is only what the other side claims. Memory is taken for the bytes that have
/// arrived, not for those that are announced.
#[derive(Debug, Clone)]
pub struct Assembler {
    buffer: Vec<u8>,
    max_len: usize,
}

impl Assembler {
    /// Refuses messages with more than `max_len` bytes after the header.
    pub const fn new(max_len: usize) -> Self {
        Self {
            buffer: Vec::new(),
            max_len,
        }
    }

    /// Adds bytes that arrived.
    pub fn push(&mut self, bytes: &[u8]) {
        self.buffer.extend_from_slice(bytes);
    }

    /// The next message, if it is complete.
    ///
    /// # Errors
    ///
    /// The code to refuse it with. After [`NackCode::INCORRECT_PATTERN`] and
    /// [`NackCode::TOO_LARGE`] it isn't known where the next message starts, so that the
    /// connection has to be closed. This returns the same error again then.
    pub fn next_message(&mut self) -> Result<Option<(Version, Message)>, NackCode> {
        let Some(header) = Header::decode(&self.buffer)? else {
            return Ok(None);
        };
        if header.len > self.max_len {
            return Err(NackCode::TOO_LARGE);
        }
        let end = HEADER + header.len;
        let Some(payload) = self.buffer.get(HEADER..end) else {
            return Ok(None);
        };
        let message = Message::decode_payload(header.kind, payload);
        self.buffer.drain(..end);
        Ok(Some((header.version, message?)))
    }
}
