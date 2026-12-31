//! How to reach a control unit: the parts for XCP and CCP.

use std::time::Duration;

use canbus_core::{Id, id};

use crate::tree::Block;

/// An event of a control unit, at which it can measure.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Event {
    /// Its name.
    pub name: String,
    /// Its number.
    pub number: u16,
    /// How often it happens, or zero if not regularly.
    pub cycle: Duration,
}

/// XCP on CAN.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct XcpOnCan {
    /// Where the master sends.
    pub master: Id,
    /// Where the control unit sends.
    pub slave: Id,
    /// Other identifiers that the lists of a measurement have.
    pub lists: Vec<(u16, Id)>,
    /// The bitrate.
    pub bitrate: Option<u32>,
    /// Whether it uses CAN FD.
    pub fd: bool,
    /// The bitrate of the data, with CAN FD.
    pub data_bitrate: Option<u32>,
}

/// XCP on UDP or TCP.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct XcpOnIp {
    /// The address or name of the control unit. It may be empty.
    pub host: String,
    /// The port.
    pub port: u16,
}

/// How to reach a control unit by XCP.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct XcpSettings {
    /// The longest time that an answer takes.
    pub timeout: Option<Duration>,
    /// Whether numbers in the protocol have their high byte first.
    pub big_endian: Option<bool>,
    /// The events at which it can measure.
    pub events: Vec<Event>,
    /// XCP on CAN, maybe with several choices.
    pub can: Vec<XcpOnCan>,
    /// XCP on UDP.
    pub udp: Vec<XcpOnIp>,
    /// XCP on TCP.
    pub tcp: Vec<XcpOnIp>,
}

/// How to reach a control unit by CCP.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct CcpSettings {
    /// Where the master sends.
    pub master: Option<Id>,
    /// Where the control unit sends.
    pub slave: Option<Id>,
    /// The station address.
    pub station: u16,
    /// Whether numbers in the protocol have their high byte first.
    pub big_endian: Option<bool>,
    /// The bitrate.
    pub bitrate: Option<u32>,
    /// The events at which it can measure.
    pub events: Vec<Event>,
    /// The lists for measuring, and which event each is for.
    pub lists: Vec<(u8, Option<u16>)>,
}

/// The highest bit is set for extended identifiers.
fn can_id(raw: u32) -> Option<Id> {
    if raw & 0x8000_0000 != 0 || raw > 0x7FF {
        id::extended(raw & 0x7FFF_FFFF).ok()
    } else {
        id::standard(u16::try_from(raw).ok()?).ok()
    }
}

impl XcpSettings {
    pub(crate) fn parse(block: &Block<'_>) -> Self {
        let mut settings = Self::default();
        if let Some(layer) = block.find("PROTOCOL_LAYER") {
            // The version, and then seven times in milliseconds.
            let millis = layer.int::<u32>(1).filter(|millis| *millis > 0);
            settings.timeout = millis.map(|millis| Duration::from_millis(millis.into()));
            if layer.has("BYTE_ORDER_MSB_FIRST", 10) {
                settings.big_endian = Some(true);
            } else if layer.has("BYTE_ORDER_MSB_LAST", 10) {
                settings.big_endian = Some(false);
            }
        }
        if let Some(daq) = block.find("DAQ") {
            settings.events = daq.all("EVENT").filter_map(xcp_event).collect();
        }
        settings.can = block.all("XCP_ON_CAN").filter_map(xcp_on_can).collect();
        settings.udp = block.all("XCP_ON_UDP_IP").filter_map(xcp_on_ip).collect();
        settings.tcp = block.all("XCP_ON_TCP_IP").filter_map(xcp_on_ip).collect();
        settings
    }
}

fn xcp_event(block: &Block<'_>) -> Option<Event> {
    // Name, short name, number, direction, most lists, cycle, unit of it, and priority.
    let cycle: u8 = block.int(5)?;
    let unit: u32 = block.int(6)?;
    Some(Event {
        name: block.text(0)?.to_owned(),
        number: block.int(2)?,
        cycle: match unit {
            0..=9 => Duration::from_nanos(u64::from(cycle) * 10_u64.pow(unit)),
            _ => Duration::ZERO,
        },
    })
}

fn xcp_on_can(block: &Block<'_>) -> Option<XcpOnCan> {
    let ids = |keyword| can_id(block.int_after(keyword, 1)?);
    let lists = block.all("DAQ_LIST_CAN_ID").filter_map(|list| {
        let id = list.int_after("FIXED", 1).and_then(can_id)?;
        Some((list.int(0)?, id))
    });
    let fd = block.find("CAN_FD");
    Some(XcpOnCan {
        master: ids("CAN_ID_MASTER")?,
        slave: ids("CAN_ID_SLAVE")?,
        lists: lists.collect(),
        bitrate: block.int_after("BAUDRATE", 1),
        fd: fd.is_some(),
        data_bitrate: fd.and_then(|fd| fd.int_after("CAN_FD_DATA_TRANSFER_BAUDRATE", 0)),
    })
}

fn xcp_on_ip(block: &Block<'_>) -> Option<XcpOnIp> {
    let keywords = ["ADDRESS", "HOST_NAME", "ADDRESS_V6"];
    let host = keywords.iter().find_map(|k| block.text_after(k, 2));
    Some(XcpOnIp {
        host: host.unwrap_or_default().to_owned(),
        port: block.int(1)?,
    })
}

impl CcpSettings {
    pub(crate) fn parse(block: &Block<'_>) -> Self {
        let mut settings = Self::default();
        if let Some(blob) = block.find("TP_BLOB") {
            // Two versions, the identifiers, the station and the byte order.
            settings.master = blob.int(2).and_then(can_id);
            settings.slave = blob.int(3).and_then(can_id);
            settings.station = blob.int(4).unwrap_or(0);
            settings.big_endian = match blob.int::<u8>(5) {
                Some(1) => Some(true),
                Some(2) => Some(false),
                _ => None,
            };
            settings.bitrate = blob.int_after("BAUDRATE", 6);
        }
        for raster in block.all("RASTER") {
            settings.events.extend(ccp_event(raster));
        }
        for source in block.all("SOURCE") {
            for list in source.all("QP_BLOB") {
                if let Some(number) = list.int(0) {
                    settings.lists.push((number, list.int_after("RASTER", 1)));
                }
            }
        }
        settings
    }
}

fn ccp_event(block: &Block<'_>) -> Option<Event> {
    // Name, short name, number, unit of the cycle, and the cycle.
    let unit: u32 = block.int(3)?;
    let cycle: u32 = block.int(4)?;
    Some(Event {
        name: block.text(0)?.to_owned(),
        number: block.int(2)?,
        cycle: match unit {
            // Microseconds and up.
            0..=6 => Duration::from_micros(u64::from(cycle) * 10_u64.pow(unit)),
            _ => Duration::ZERO,
        },
    })
}

#[cfg(test)]
mod tests {
    use canbus_core::id;

    use super::can_id;

    #[test]
    fn identifiers() {
        assert_eq!(can_id(0x7FF), id::standard(0x7FF).ok());
        assert_eq!(can_id(0x8000_0123), can_id(0x9FFF_FFFF & 0x8000_0123));
        assert_ne!(can_id(0x8000_0123), can_id(0x123));
        assert_eq!(can_id(0xFFFF_FFFF), None);
    }
}
