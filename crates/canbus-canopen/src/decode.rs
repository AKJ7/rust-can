//! [`CanOpenDecoder`]: `CANopen` between others.

use alloc::collections::BTreeMap;
use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;

use canbus_core::decoder::{Confidence, Decoder, Description, Field, Info, Limits, Preview};
use canbus_core::{Frame, Id, Message};

use crate::id::{COB_INVALID, EMERGENCY, HEARTBEAT, LSS_REQUEST, LSS_RESPONSE, NMT, SDO_REQUEST};
use crate::id::{SDO_RESPONSE, SYNC, TIME, from_cob};
use crate::sdo::listen::{Listener, SdoFrame, Way};
use crate::{
    DataType, Emergency, Mapping, NmtCommand, NmtState, NodeId, ObjectDictionary, TimeOfDay, pdo,
};

const NAME: &str = "CANopen";
/// Where the predefined PDOs start, in steps of 80: TPDO1, RPDO1, TPDO2 and so on.
const PDOS: u16 = 0x180;

/// Decodes `CANopen` between others, by the identifiers that CiA 301 has for each node, and puts
/// the data of SDO transfers together.
///
/// With [`CanOpenDecoder::with_dictionary`], it knows the names of a node's objects, and the
/// values in its PDOs.
///
/// Ported from `CANExplorer`, with these differences: the data of long SDO transfers, blocks and
/// LSS are decoded too, and memory is limited.
///
/// ```
/// use canbus_core::{DataFrame, Decoder as _, Message, Timestamp, id};
/// use canbus_canopen::CanOpenDecoder;
///
/// let mut decoder = CanOpenDecoder::new();
/// let frame = DataFrame::new(id::standard(0x705)?, &[0x05])?;
/// let info = decoder.feed(&Message::new(frame.into(), Timestamp::ZERO)).unwrap();
/// assert_eq!(info.to_string(), "CANopen heartbeat of node 5: operational");
/// # Ok::<(), canbus_core::FrameError>(())
/// ```
#[derive(Debug)]
pub struct CanOpenDecoder {
    sdo: Listener,
    dictionaries: BTreeMap<NodeId, ObjectDictionary>,
    pdos: BTreeMap<Id, Vec<Pdo>>,
}

/// A PDO that a dictionary has.
#[derive(Debug)]
struct Pdo {
    node: NodeId,
    name: String,
    mapping: Vec<Mapping>,
}

impl Default for CanOpenDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl CanOpenDecoder {
    /// Knows no objects yet.
    pub fn new() -> Self {
        Self::with_limits(Limits::default())
    }

    /// The same, but it remembers more or less.
    pub fn with_limits(limits: Limits) -> Self {
        Self {
            sdo: Listener::new(limits),
            dictionaries: BTreeMap::new(),
            pdos: BTreeMap::new(),
        }
    }

    /// Adds the objects of a node, for example of its EDS file. PDOs are taken as they are
    /// set up there; if a master changes them, their values are wrong.
    #[must_use]
    pub fn with_dictionary(mut self, node: NodeId, objects: ObjectDictionary) -> Self {
        for (id, pdo) in pdos(node, &objects) {
            self.pdos.entry(id).or_default().push(pdo);
        }
        self.dictionaries.insert(node, objects);
        self
    }

    /// How many SDO transfers are unfinished.
    pub fn unfinished(&self) -> usize {
        self.sdo.len()
    }

    /// The name of an object, if there is a dictionary.
    fn object(&self, node: NodeId, (index, subindex): (u16, u8)) -> ObjectName {
        let object = self.dictionaries.get(&node).and_then(|d| d.object(index));
        let name = object.map(|object| match object.entries.get(&subindex) {
            Some(entry) if object.entries.len() > 1 => format!("{}.{}", object.name, entry.name),
            _ => object.name.clone(),
        });
        ObjectName {
            index,
            subindex,
            name,
        }
    }

    fn values(&self, id: Id, data: &[u8]) -> Option<Content> {
        // Both sides can have the same PDO. The one that sends it says how it is.
        let pdos = self.pdos.get(&id)?;
        let pdo = pdos
            .iter()
            .find(|pdo| pdo.name.starts_with('T'))
            .or_else(|| pdos.first())?;
        let dictionary = self.dictionaries.get(&pdo.node)?;
        let values = pdo::unpack(&pdo.mapping, data)?.into_iter();
        let values = values.map(|(mapping, data)| {
            let object = (mapping.index, mapping.subindex);
            let entry = dictionary.get(object.0, object.1);
            let kind = entry.map_or(DataType::Domain, |entry| entry.data_type);
            (self.object(pdo.node, object), text(kind, &data))
        });
        Some(Content::Values {
            pdo: pdo.name.clone(),
            node: pdo.node,
            values: values.collect(),
        })
    }

    fn sdo(
        &mut self,
        msg: &Message,
        node: NodeId,
        is_request: bool,
    ) -> Option<(Content, Option<Vec<u8>>)> {
        // They always have 8 bytes, but some devices send less.
        let data = msg.frame.data();
        let mut frame = [0; 8];
        frame.get_mut(..data.len())?.copy_from_slice(data);
        if data.is_empty() {
            return None;
        }
        let channel = msg.channel.as_ref();
        let (what, message) = self.sdo.feed(channel, node, is_request, frame);
        let object = match &what {
            SdoFrame::Start(_, object, _)
            | SdoFrame::Accepted(_, object)
            | SdoFrame::Part(_, object, _)
            | SdoFrame::Data(_, object, ..)
            | SdoFrame::Incomplete(object)
            | SdoFrame::Abort(object, _) => Some(self.object(node, *object)),
            _ => None,
        };
        let content = Content::Sdo {
            node,
            is_request,
            what,
            object,
        };
        Some((content, message))
    }

    fn remote(id: Id) -> Option<Content> {
        if let Some(node) = NodeId::from_service(id, HEARTBEAT) {
            return Some(Content::Guarding(node));
        }
        let (name, node) = predefined_pdo(id)?;
        Some(Content::PdoRequest(name, node))
    }
}

/// `TPDO1` to `RPDO4` with their node.
fn predefined_pdo(id: Id) -> Option<(&'static str, NodeId)> {
    const NAMES: [&str; 8] = [
        "TPDO1", "RPDO1", "TPDO2", "RPDO2", "TPDO3", "RPDO3", "TPDO4", "RPDO4",
    ];
    let mut bases = (PDOS..).step_by(0x80).zip(NAMES);
    bases.find_map(|(base, name)| Some((name, NodeId::from_service(id, base)?)))
}

fn pdos(node: NodeId, objects: &ObjectDictionary) -> Vec<(Id, Pdo)> {
    let mut pdos = Vec::new();
    for (index, _) in objects.objects() {
        let (kind, first) = match index {
            0x1400..=0x15FF => ('R', 0x1400),
            0x1800..=0x19FF => ('T', 0x1800),
            _ => continue,
        };
        let (Some(cob), Some(entry)) = (objects.value::<u32>(index, 1), objects.get(index, 1))
        else {
            continue;
        };
        if cob & COB_INVALID != 0 {
            continue;
        }
        let offset = if entry.adds_node_id {
            u32::from(node.as_raw())
        } else {
            0
        };
        // 254 and 255 stand for multiplexed PDOs, which have no mapping.
        let count = objects.value::<u8>(index + 0x200, 0).unwrap_or(0);
        let count = if count < 254 { count } else { 0 };
        let mapping = (1..=count).filter_map(|sub| objects.value::<u32>(index + 0x200, sub));
        let mapping: Vec<_> = mapping.map(Mapping::from_raw).collect();
        if mapping.is_empty() {
            continue;
        }
        let pdo = Pdo {
            node,
            name: format!("{kind}PDO{}", index - first + 1),
            mapping,
        };
        pdos.push((from_cob(cob + offset), pdo));
    }
    pdos
}

/// A value for people.
fn text(kind: DataType, data: &[u8]) -> String {
    let mut bytes = [0; 8];
    if data.is_empty() || data.len() > bytes.len() {
        return format!("{}", Preview::new(data));
    }
    bytes[..data.len()].copy_from_slice(data);
    let raw = u64::from_le_bytes(bytes);
    match kind {
        DataType::Boolean => format!("{}", raw & 1 != 0),
        DataType::Real32 => format!("{}", f32::from_bits((raw & 0xFFFF_FFFF) as u32)),
        DataType::Real64 => format!("{}", f64::from_bits(raw)),
        DataType::Integer8
        | DataType::Integer16
        | DataType::Integer24
        | DataType::Integer32
        | DataType::Integer40
        | DataType::Integer48
        | DataType::Integer56
        | DataType::Integer64 => {
            let unused = 64 - 8 * data.len();
            format!(
                "{}",
                i64::from_le_bytes((raw << unused).to_le_bytes()) >> unused
            )
        }
        DataType::Unsigned8
        | DataType::Unsigned16
        | DataType::Unsigned24
        | DataType::Unsigned32
        | DataType::Unsigned40
        | DataType::Unsigned48
        | DataType::Unsigned56
        | DataType::Unsigned64 => format!("{raw}"),
        _ => format!("{}", Preview::new(data)),
    }
}

impl Decoder for CanOpenDecoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        let id = msg.frame.id()?;
        let data = match &msg.frame {
            Frame::Data(frame) => frame.data(),
            Frame::Remote(_) => {
                return Self::remote(id).map(|c| Info::new(NAME, Confidence::Low, c));
            }
            _ => return None,
        };
        if let Some(content) = self.values(id, data) {
            return Some(Info::new(NAME, Confidence::High, content));
        }
        let Id::Standard(standard) = id else {
            return None;
        };
        let node = |base| NodeId::from_service(id, base);
        let mut message = None;
        let mut confidence = Confidence::Medium;
        let content = match standard.as_raw() {
            NMT => {
                let &[command, node] = data else {
                    return None;
                };
                let command = NmtCommand::from_raw(command)?;
                let node = match node {
                    0 => None,
                    node => Some(NodeId::new(node).ok()?),
                };
                Content::Nmt(command, node)
            }
            SYNC => match data {
                [] => Content::Sync(None),
                [counter] => Content::Sync(Some(*counter)),
                _ => return None,
            },
            TIME => Content::Time(TimeOfDay::from_bytes(data)?),
            LSS_REQUEST | LSS_RESPONSE => Content::Lss {
                is_request: standard.as_raw() == LSS_REQUEST,
                command: *data.first()?,
                data: Preview::new(&data[1..]),
            },
            _ => {
                if let Some(node) = node(EMERGENCY) {
                    Content::Emergency(node, Emergency::from_bytes(data)?)
                } else if let Some(node) = node(HEARTBEAT) {
                    let &[state] = data else {
                        return None;
                    };
                    Content::State(node, NmtState::from_raw(state)?)
                } else if let Some(node) = node(SDO_REQUEST) {
                    let content;
                    (content, message) = self.sdo(msg, node, true)?;
                    content
                } else if let Some(node) = node(SDO_RESPONSE) {
                    let content;
                    (content, message) = self.sdo(msg, node, false)?;
                    content
                } else {
                    confidence = Confidence::Low;
                    let (name, node) = predefined_pdo(id)?;
                    Content::Pdo(name, node, Preview::new(data))
                }
            }
        };
        let mut info = Info::new(NAME, confidence, content);
        info.payload = message;
        Some(info)
    }

    fn reset(&mut self) {
        self.sdo.clear();
    }
}

#[derive(Debug)]
struct ObjectName {
    index: u16,
    subindex: u8,
    name: Option<String>,
}

impl fmt::Display for ObjectName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:04X}:{:02X}", self.index, self.subindex)?;
        match &self.name {
            Some(name) => write!(f, " {name}"),
            None => Ok(()),
        }
    }
}

#[derive(Debug)]
enum Content {
    /// `None` is every node.
    Nmt(NmtCommand, Option<NodeId>),
    Sync(Option<u8>),
    Emergency(NodeId, Emergency),
    Time(TimeOfDay),
    State(NodeId, NmtState),
    Guarding(NodeId),
    Pdo(&'static str, NodeId, Preview),
    PdoRequest(&'static str, NodeId),
    Values {
        pdo: String,
        node: NodeId,
        values: Vec<(ObjectName, String)>,
    },
    Sdo {
        node: NodeId,
        is_request: bool,
        what: SdoFrame,
        object: Option<ObjectName>,
    },
    Lss {
        is_request: bool,
        command: u8,
        data: Preview,
    },
}

fn command_name(command: NmtCommand) -> &'static str {
    match command {
        NmtCommand::Start => "start",
        NmtCommand::Stop => "stop",
        NmtCommand::EnterPreOperational => "enter pre-operational",
        NmtCommand::ResetNode => "reset",
        NmtCommand::ResetCommunication => "reset communication of",
    }
}

fn state_name(state: NmtState) -> &'static str {
    match state {
        NmtState::Initialising => "boot-up",
        NmtState::Stopped => "stopped",
        NmtState::Operational => "operational",
        NmtState::PreOperational => "pre-operational",
    }
}

fn lss_name(command: u8) -> &'static str {
    match command {
        0x04 => "switch all",
        0x11 => "node-ID",
        0x13 => "bitrate",
        0x15 => "activate bitrate",
        0x17 => "store",
        0x40..=0x44 => "switch one",
        0x46..=0x4B => "identify",
        0x4C | 0x50 => "identify unconfigured",
        0x4F => "identified",
        0x51 => "fast scan",
        0x5A => "vendor",
        0x5B => "product",
        0x5C => "revision",
        0x5D => "serial number",
        0x5E => "inquire node-ID",
        _ => "unknown command",
    }
}

fn way(way: Way) -> &'static str {
    match way {
        Way::Write => "write",
        Way::Read => "read",
    }
}

impl fmt::Display for Content {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Nmt(command, None) => write!(f, "NMT {} all nodes", command_name(*command)),
            Self::Nmt(command, Some(node)) => {
                write!(f, "NMT {} node {node}", command_name(*command))
            }
            Self::Sync(None) => f.write_str("SYNC"),
            Self::Sync(Some(counter)) => write!(f, "SYNC {counter}"),
            Self::Emergency(node, emergency) => {
                let Emergency {
                    code,
                    register,
                    data,
                } = emergency;
                write!(f, "emergency of node {node}: error {code:04X}")?;
                write!(f, ", register {register:02X}, data {}", Preview::new(data))
            }
            Self::Time(time) => write!(f, "TIME day {}, {} ms", time.days, time.millis),
            Self::State(node, state) => {
                write!(f, "heartbeat of node {node}: {}", state_name(*state))
            }
            Self::Guarding(node) => write!(f, "guarding request to node {node}"),
            Self::Pdo(name, node, data) => write!(f, "{name} of node {node}: {data}"),
            Self::PdoRequest(name, node) => write!(f, "request for {name} of node {node}"),
            Self::Values { pdo, node, values } => {
                write!(f, "{pdo} of node {node}: ")?;
                for (index, (object, value)) in values.iter().enumerate() {
                    let comma = if index == 0 { "" } else { ", " };
                    match &object.name {
                        Some(name) => write!(f, "{comma}{name}={value}")?,
                        None => write!(f, "{comma}{object}={value}")?,
                    }
                }
                Ok(())
            }
            Self::Sdo {
                node,
                is_request,
                what,
                object,
            } => {
                let to_or_from = if *is_request { "to" } else { "from" };
                write!(f, "SDO {to_or_from} node {node}: ")?;
                let name = |f: &mut fmt::Formatter<'_>| match object {
                    Some(object) => write!(f, " {object}"),
                    None => Ok(()),
                };
                match what {
                    SdoFrame::Start(direction, _, size) => {
                        f.write_str(way(*direction))?;
                        name(f)?;
                        match size {
                            Some(size) => write!(f, " ({size} B)"),
                            None => Ok(()),
                        }
                    }
                    SdoFrame::Accepted(direction, _) => {
                        write!(f, "{} accepted", way(*direction))?;
                        name(f)
                    }
                    SdoFrame::Part(direction, _, received) => {
                        f.write_str(way(*direction))?;
                        name(f)?;
                        write!(f, ", {received} B so far")
                    }
                    SdoFrame::Data(direction, _, len, data) => {
                        f.write_str(way(*direction))?;
                        name(f)?;
                        write!(f, " = {data} ({len} B)")
                    }
                    SdoFrame::Incomplete(_) => {
                        f.write_str("incomplete transfer of")?;
                        name(f)
                    }
                    SdoFrame::Abort(_, code) => {
                        f.write_str("abort of")?;
                        name(f)?;
                        write!(f, ": {code}")
                    }
                    SdoFrame::UnknownPart => f.write_str("part (no transfer in progress)"),
                    SdoFrame::Continue => f.write_str("continue"),
                    SdoFrame::End => f.write_str("end"),
                    SdoFrame::Unknown(command) => write!(f, "unknown command {command:02X}"),
                }
            }
            Self::Lss {
                is_request,
                command,
                data,
            } => {
                let side = if *is_request { "request" } else { "answer" };
                write!(
                    f,
                    "LSS {side}: {} ({command:02X}) {data}",
                    lss_name(*command)
                )
            }
        }
    }
}

impl Description for Content {
    fn fields(&self) -> Vec<Field> {
        let mut fields = Vec::new();
        let (kind, node) = match self {
            Self::Nmt(_, node) => ("NMT", *node),
            Self::Sync(_) => ("SYNC", None),
            Self::Emergency(node, _) => ("EMCY", Some(*node)),
            Self::Time(_) => ("TIME", None),
            Self::State(node, _) => ("heartbeat", Some(*node)),
            Self::Guarding(node) => ("guarding", Some(*node)),
            Self::Pdo(_, node, _) | Self::PdoRequest(_, node) | Self::Values { node, .. } => {
                ("PDO", Some(*node))
            }
            Self::Sdo { node, .. } => ("SDO", Some(*node)),
            Self::Lss { .. } => ("LSS", None),
        };
        fields.push(Field::new("type", kind));
        fields.extend(node.map(|node| Field::new("node", node.as_raw())));
        match self {
            Self::Nmt(command, _) => fields.push(Field::new("command", command.as_raw())),
            Self::Sync(counter) => {
                fields.extend(counter.map(|counter| Field::new("counter", counter)));
            }
            Self::Emergency(_, emergency) => {
                fields.push(Field::new("code", emergency.code));
                fields.push(Field::new("register", emergency.register));
                fields.push(Field::new("data", &emergency.data[..]));
            }
            Self::Time(time) => {
                fields.push(Field::new("days", time.days));
                fields.push(Field::new("milliseconds", time.millis));
            }
            Self::State(_, state) => fields.push(Field::new("state", state.as_raw())),
            Self::Pdo(name, ..) | Self::PdoRequest(name, _) => {
                fields.push(Field::new("pdo", *name));
            }
            Self::Values { pdo, values, .. } => {
                fields.push(Field::new("pdo", pdo.as_str()));
                for (object, value) in values {
                    fields.push(Field::new("index", object.index));
                    fields.push(Field::new("subindex", object.subindex));
                    fields.push(Field::new("value", value.as_str()));
                }
            }
            Self::Sdo { object, what, .. } => {
                if let Some(object) = object {
                    fields.push(Field::new("index", object.index));
                    fields.push(Field::new("subindex", object.subindex));
                }
                if let SdoFrame::Abort(_, code) = what {
                    fields.push(Field::new("abort_code", code.0));
                }
            }
            Self::Lss { command, .. } => fields.push(Field::new("command", *command)),
            Self::Guarding(_) => {}
        }
        fields
    }
}
