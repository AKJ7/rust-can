//! Service data objects: reading and writing a node's objects.

mod block;
pub(crate) mod client;
#[cfg(feature = "decode")]
pub(crate) mod listen;
pub(crate) mod server;

use core::time::Duration;

use canbus_core::Id;

use crate::id::{SDO_REQUEST, SDO_RESPONSE};
use crate::{AbortCode, NodeId};

/// The data in one segment.
const SEGMENT_LEN: usize = 7;
/// The most segments in a block.
const MAX_BLOCK: u8 = 127;
/// How many blocks in a row may get lost completely.
const MAX_RETRIES: u8 = 3;

/// A frame's data. SDO frames always have 8 bytes.
pub(crate) type Bytes = [u8; 8];

/// The identifiers of an SDO server. Every node has one with the predefined identifiers,
/// which a [`NodeId`] can be converted to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SdoChannel {
    /// Of the frames to the server.
    pub request: Id,
    /// Of the frames from the server.
    pub response: Id,
}

impl From<NodeId> for SdoChannel {
    fn from(node: NodeId) -> Self {
        Self {
            request: node.service(SDO_REQUEST),
            response: node.service(SDO_RESPONSE),
        }
    }
}

/// How to transfer an object.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum SdoMode {
    /// In one frame for up to 4 bytes, otherwise in segments, each of which is confirmed.
    /// Every node can do this.
    #[default]
    Normal,
    /// In blocks of segments, with a checksum. Much faster for long data, but not every node
    /// can. Those refuse it with [`AbortCode::UNKNOWN_COMMAND`].
    Block,
}

/// A frame about an object: the command, the object, and four bytes.
fn command(command: u8, (index, subindex): (u16, u8), data: [u8; 4]) -> Bytes {
    let [low, high] = index.to_le_bytes();
    let [a, b, c, d] = data;
    [command, low, high, subindex, a, b, c, d]
}

fn abort(object: (u16, u8), code: AbortCode) -> Bytes {
    command(0x80, object, code.0.to_le_bytes())
}

/// Which object a frame is about.
fn object(data: Bytes) -> (u16, u8) {
    (u16::from_le_bytes([data[1], data[2]]), data[3])
}

fn number(data: Bytes) -> u32 {
    u32::from_le_bytes([data[4], data[5], data[6], data[7]])
}

/// A segment that isn't part of a block, with its toggle and last bits.
#[allow(clippy::cast_possible_truncation)] // at most 7
fn segment(command: u8, toggle: bool, rest: &[u8]) -> (Bytes, usize) {
    let len = rest.len().min(SEGMENT_LEN);
    let mut frame = [0; 8];
    frame[0] = command
        | u8::from(toggle) << 4
        | ((SEGMENT_LEN - len) as u8) << 1
        | u8::from(rest.len() <= SEGMENT_LEN);
    frame[1..=len].copy_from_slice(&rest[..len]);
    (frame, len)
}

/// The data in such a segment.
fn segment_data(frame: &Bytes) -> &[u8] {
    let unused = usize::from(frame[0] >> 1 & 7);
    &frame[1..8 - unused]
}

/// The data in an expedited transfer, and whether its length was given.
fn expedited_data(frame: &Bytes) -> (&[u8], bool) {
    if frame[0] & 1 == 0 {
        return (&frame[4..], false);
    }
    let unused = usize::from(frame[0] >> 2 & 3);
    (&frame[4..8 - unused], true)
}

/// A length as it is sent, or 0, which stands for an unknown one.
fn length(len: usize) -> [u8; 4] {
    u32::try_from(len).unwrap_or(0).to_le_bytes()
}

/// When something has to happen, counted from now.
fn after(now: Duration, timeout: Duration) -> Duration {
    now.saturating_add(timeout)
}
