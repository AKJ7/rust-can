//! Network management: what state a node is in, and who changes it.

/// What a node does at the moment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum NmtState {
    /// Starting. As a heartbeat, this is the boot-up message.
    Initialising,
    /// Only network management.
    Stopped,
    /// Everything.
    Operational,
    /// Everything but PDOs.
    PreOperational,
}

impl NmtState {
    /// As in a heartbeat, without the toggle bit.
    pub const fn as_raw(self) -> u8 {
        match self {
            Self::Initialising => 0,
            Self::Stopped => 4,
            Self::Operational => 5,
            Self::PreOperational => 127,
        }
    }

    /// From a heartbeat, ignoring the toggle bit.
    pub const fn from_raw(raw: u8) -> Option<Self> {
        Some(match raw & 0x7F {
            0 => Self::Initialising,
            4 => Self::Stopped,
            5 => Self::Operational,
            127 => Self::PreOperational,
            _ => return None,
        })
    }
}

/// What a master can tell nodes to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(missing_docs)] // the names say it
pub enum NmtCommand {
    Start,
    Stop,
    EnterPreOperational,
    ResetNode,
    ResetCommunication,
}

impl NmtCommand {
    /// As in the message.
    pub const fn as_raw(self) -> u8 {
        match self {
            Self::Start => 1,
            Self::Stop => 2,
            Self::EnterPreOperational => 128,
            Self::ResetNode => 129,
            Self::ResetCommunication => 130,
        }
    }

    /// From the message.
    pub const fn from_raw(raw: u8) -> Option<Self> {
        Some(match raw {
            1 => Self::Start,
            2 => Self::Stop,
            128 => Self::EnterPreOperational,
            129 => Self::ResetNode,
            130 => Self::ResetCommunication,
            _ => return None,
        })
    }
}
