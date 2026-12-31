//! Several parameter groups in a CAN FD frame (J1939-22).

use alloc::vec::Vec;

use crate::{J1939Error, J1939Message, Pgn};

/// The most data in a frame, with the 4 bytes that each group has in front.
const MAX_LEN: usize = 64;
const HEADER: usize = 4;

/// Assurance data of a [`Group`]: what lets the receiver check that it is authentic, and hasn't
/// changed.
///
/// What is in it, manufacturers agree on. This crate only carries it.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Default)]
pub struct Assurance {
    /// For cybersecurity: nothing, 4 or 8 bytes.
    pub security: Vec<u8>,
    /// For functional safety: nothing, 4 or 8 bytes. If there is something for cybersecurity too,
    /// both must have 4.
    pub safety: Vec<u8>,
}

/// A parameter group that shares a CAN FD frame with others.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Group {
    /// What it is about.
    pub pgn: Pgn,
    /// The data.
    pub data: Vec<u8>,
    /// What to check it with, if there is something.
    pub assurance: Option<Assurance>,
}

impl From<J1939Message> for Group {
    /// Drops all but the parameter group and the data.
    fn from(message: J1939Message) -> Self {
        Self::new(message.pgn, message.data)
    }
}

impl Group {
    /// Without assurance data.
    pub fn new(pgn: Pgn, data: impl Into<Vec<u8>>) -> Self {
        Self {
            pgn,
            data: data.into(),
            assurance: None,
        }
    }

    /// With assurance data.
    #[must_use]
    pub fn with_assurance(mut self, assurance: Assurance) -> Self {
        self.assurance = Some(assurance);
        self
    }

    /// How many bytes it takes in a frame, of 64.
    pub fn frame_len(&self) -> usize {
        let assurance = self.assurance.as_ref();
        HEADER + self.data.len() + assurance.map_or(0, |a| a.security.len() + a.safety.len())
    }
}

/// The type of service and the format of what follows the data.
fn service(assurance: Option<&Assurance>) -> Result<(u8, u8), J1939Error> {
    let Some(assurance) = assurance else {
        return Ok((2, 0));
    };
    let format = match (assurance.security.len(), assurance.safety.len()) {
        (4, 0) => 1,
        (0, 4) => 2,
        (4, 4) => 3,
        (8, 0) => 5,
        (0, 8) => 6,
        _ => return Err(J1939Error::InvalidAssurance),
    };
    Ok((1, format))
}

/// Puts groups into the data of a frame.
pub(crate) fn join(groups: &[Group]) -> Result<Vec<u8>, J1939Error> {
    let mut frame = Vec::new();
    for group in groups {
        let (service, format) = service(group.assurance.as_ref())?;
        let len = group.frame_len() - HEADER;
        let len = u8::try_from(len).map_err(|_| J1939Error::TooLong)?;
        let [low, middle, high] = group.pgn.to_bytes();
        frame.extend([service << 5 | format << 2 | high, middle, low, len]);
        frame.extend(&group.data);
        if let Some(assurance) = &group.assurance {
            frame.extend(&assurance.security);
            frame.extend(&assurance.safety);
        }
    }
    if frame.is_empty() || frame.len() > MAX_LEN {
        return Err(J1939Error::TooLong);
    }
    // Zeros say that nothing follows. After them, bits that change are better for the bus.
    let used = frame.len();
    let len = canbus_core::frame::fd_padded_len(used).unwrap_or(used);
    let padding = (used..len).map(|i| if i < used + 3 { 0 } else { 0xAA });
    frame.extend(padding);
    Ok(frame)
}

/// The groups in a frame. Those with reserved formats are left out.
pub(crate) fn split(mut data: &[u8]) -> Vec<Group> {
    let mut groups = Vec::new();
    while let Some((&[first, middle, low, len], rest)) = data.split_first_chunk() {
        let (service, format) = (first >> 5, first >> 2 & 7);
        let Some(content) = rest.get(..len.into()) else {
            break;
        };
        if service == 0 {
            break;
        }
        data = &rest[len.into()..];
        let sizes = match (service, format) {
            (2, 0) => (0, 0),
            (1, 1) => (4, 0),
            (1, 2) => (0, 4),
            (1, 3) => (4, 4),
            (1, 5) => (8, 0),
            (1, 6) => (0, 8),
            _ => continue,
        };
        let Some(end) = content.len().checked_sub(sizes.0 + sizes.1) else {
            continue;
        };
        let raw = u32::from_be_bytes([0, first & 3, middle, low]);
        // Some senders have the destination in it, which the frame says already.
        let Ok(pgn) = Pgn::new(raw).or_else(|_| Pgn::new(raw & 0x3_FF00)) else {
            continue;
        };
        let (content, trailer) = content.split_at(end);
        let (security, safety) = trailer.split_at(sizes.0);
        groups.push(Group {
            pgn,
            data: content.to_vec(),
            assurance: (service == 1).then(|| Assurance {
                security: security.to_vec(),
                safety: safety.to_vec(),
            }),
        });
    }
    groups
}
