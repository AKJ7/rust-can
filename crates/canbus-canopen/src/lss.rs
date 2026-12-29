//! Layer setting services (CiA 305): giving nodes their node-ID and bitrate over the bus.

use alloc::collections::VecDeque;
use core::time::Duration;

use crate::sdo::Bytes;
use crate::{CanOpenError, Identity, NodeId};

const SWITCH_GLOBAL: u8 = 0x04;
const SET_NODE_ID: u8 = 0x11;
const SET_BITRATE: u8 = 0x13;
const ACTIVATE_BITRATE: u8 = 0x15;
const STORE: u8 = 0x17;
/// To 43: the parts of the identity.
const SWITCH_SELECTIVE: u8 = 0x40;
const SWITCHED: u8 = 0x44;
/// To 4B: vendor, product, and the ranges of revision and serial number.
const IDENTIFY: u8 = 0x46;
const IDENTIFY_UNCONFIGURED: u8 = 0x4C;
const IDENTIFIED: u8 = 0x4F;
const UNCONFIGURED: u8 = 0x50;
const FAST_SCAN: u8 = 0x51;
/// To 5D: the parts of the identity.
const INQUIRE_IDENTITY: u8 = 0x5A;
const INQUIRE_NODE_ID: u8 = 0x5E;
/// The node-ID of a node without one.
const NO_NODE_ID: u8 = 0xFF;

/// A bitrate in the table of CiA 301, by its index.
pub const fn lss_bitrate(index: u8) -> Option<u32> {
    Some(match index {
        0 => 1_000_000,
        1 => 800_000,
        2 => 500_000,
        3 => 250_000,
        4 => 125_000,
        6 => 50_000,
        7 => 20_000,
        8 => 10_000,
        _ => return None,
    })
}

/// The index of a bitrate in the table of CiA 301.
pub(crate) fn bitrate_index(bitrate: u32) -> Option<u8> {
    (0..=8).find(|&index| lss_bitrate(index) == Some(bitrate))
}

/// Which slaves [`LssRequest::Identify`] looks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(missing_docs)] // as in Identity
pub struct LssAddress {
    pub vendor: u32,
    pub product: u32,
    /// The lowest and highest revision.
    pub revisions: (u32, u32),
    /// The lowest and highest serial number.
    pub serials: (u32, u32),
}

/// What an LSS master can ask for. Only one LSS master may be on the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum LssRequest {
    /// Puts all slaves in the configuration state, or back in the waiting state. There is
    /// no answer.
    SwitchAll {
        /// Whether to the configuration state.
        configure: bool,
    },
    /// Puts one slave in the configuration state.
    Switch(Identity),
    /// Finds a slave without a node-ID, bit by bit, and puts it in the configuration state.
    /// This takes a few seconds. [`LssReply::Nothing`] if there is none.
    FastScan,
    /// Gives the slave in the configuration state a node-ID, or takes it away. One that had
    /// none uses it once all slaves are put in the waiting state, and others after
    /// [`NmtCommand::ResetCommunication`](crate::NmtCommand::ResetCommunication).
    SetNodeId(Option<NodeId>),
    /// Gives it a bitrate; see [`lss_bitrate`] for the possible ones.
    SetBitrate(u32),
    /// Makes all slaves in the configuration state switch to their new bitrate: after this
    /// time they stop sending, and after the same time again they start with the new
    /// bitrate. There is no answer.
    ActivateBitrate(Duration),
    /// Makes the slave store both.
    Store,
    /// Asks the slave in the configuration state who it is.
    InquireIdentity,
    /// Asks for its node-ID.
    InquireNodeId,
    /// Asks whether there are slaves with such identities, in any state.
    Identify(LssAddress),
    /// Asks whether there are slaves without a node-ID. Not every slave knows this request.
    IdentifyUnconfigured,
}

/// What came of an [`LssRequest`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum LssReply {
    /// It was done, or there are such slaves.
    Done,
    /// There are none.
    Nothing,
    /// The slave's identity, also for [`LssRequest::FastScan`].
    Identity(Identity),
    /// The slave's node-ID, or that it has none.
    NodeId(Option<NodeId>),
}

fn parts(identity: Identity) -> [u32; 4] {
    [
        identity.vendor,
        identity.product,
        identity.revision,
        identity.serial,
    ]
}

fn from_parts([vendor, product, revision, serial]: [u32; 4]) -> Identity {
    Identity {
        vendor,
        product,
        revision,
        serial,
    }
}

fn number(frame: Bytes) -> u32 {
    u32::from_le_bytes([frame[1], frame[2], frame[3], frame[4]])
}

fn with_number(command: u8, number: u32) -> Bytes {
    let [a, b, c, d] = number.to_le_bytes();
    [command, a, b, c, d, 0, 0, 0]
}

// The master

pub(crate) type LssOutcome = Result<LssReply, CanOpenError>;

/// A request that is being handled.
#[derive(Debug)]
pub(crate) struct LssTransaction {
    request: LssRequest,
    out: VecDeque<Bytes>,
    /// For what has several steps: which one this is, and what was found out so far.
    step: u8,
    found: [u32; 4],
    /// Whether somebody answered a scan.
    answered: bool,
    timeout: Duration,
    scan_timeout: Duration,
    deadline: Option<Duration>,
    pub(crate) outcome: Option<LssOutcome>,
}

/// The steps for one part of the identity: 32 bits and a confirmation.
const STEPS_PER_PART: u8 = 33;

impl LssTransaction {
    pub(crate) fn new(request: LssRequest, timeout: Duration, scan_timeout: Duration) -> Self {
        let mut out = VecDeque::new();
        let short = |command, value| [command, value, 0, 0, 0, 0, 0, 0];
        let mut outcome = None;
        match request {
            LssRequest::SwitchAll { configure } => {
                out.push_back(short(SWITCH_GLOBAL, configure.into()));
            }
            LssRequest::Switch(identity) => {
                let commands = SWITCH_SELECTIVE..;
                let frames = commands.zip(parts(identity));
                out.extend(frames.map(|(command, part)| with_number(command, part)));
            }
            LssRequest::FastScan => out.push_back(fast_scan(0, 0x80, 0, 0)),
            LssRequest::SetNodeId(node) => {
                let node = node.map_or(NO_NODE_ID, NodeId::as_raw);
                out.push_back(short(SET_NODE_ID, node));
            }
            LssRequest::SetBitrate(bitrate) => {
                if let Some(index) = bitrate_index(bitrate) {
                    out.push_back([SET_BITRATE, 0, index, 0, 0, 0, 0, 0]);
                } else {
                    let why = "LSS doesn't have this bitrate";
                    outcome = Some(Err(CanOpenError::InvalidConfig(why)));
                }
            }
            LssRequest::ActivateBitrate(delay) => {
                let delay = u16::try_from(delay.as_millis()).unwrap_or(u16::MAX);
                let [low, high] = delay.to_le_bytes();
                out.push_back([ACTIVATE_BITRATE, low, high, 0, 0, 0, 0, 0]);
            }
            LssRequest::Store => out.push_back(short(STORE, 0)),
            LssRequest::InquireIdentity => out.push_back(short(INQUIRE_IDENTITY, 0)),
            LssRequest::InquireNodeId => out.push_back(short(INQUIRE_NODE_ID, 0)),
            LssRequest::Identify(address) => {
                let numbers = [
                    address.vendor,
                    address.product,
                    address.revisions.0,
                    address.revisions.1,
                    address.serials.0,
                    address.serials.1,
                ];
                let frames = (IDENTIFY..).zip(numbers);
                out.extend(frames.map(|(command, number)| with_number(command, number)));
            }
            LssRequest::IdentifyUnconfigured => out.push_back(short(IDENTIFY_UNCONFIGURED, 0)),
        }
        Self {
            request,
            out,
            step: 0,
            found: [0; 4],
            answered: false,
            timeout,
            scan_timeout,
            deadline: None,
            outcome,
        }
    }

    pub(crate) fn poll_transmit(&mut self, now: Duration) -> Option<Bytes> {
        let frame = self.out.pop_front()?;
        if self.out.is_empty() {
            let timeout = match self.request {
                // Nobody answers these.
                LssRequest::SwitchAll { .. } | LssRequest::ActivateBitrate(_) => {
                    self.outcome = Some(Ok(LssReply::Done));
                    return Some(frame);
                }
                LssRequest::FastScan if self.step > 0 => self.scan_timeout,
                _ => self.timeout,
            };
            self.deadline = Some(now.saturating_add(timeout));
        }
        Some(frame)
    }

    pub(crate) fn next_wakeup(&self) -> Option<Duration> {
        if self.out.is_empty() {
            self.deadline
        } else {
            Some(Duration::ZERO)
        }
    }

    pub(crate) fn on_frame(&mut self, frame: Bytes) {
        if self.outcome.is_some() || !self.out.is_empty() {
            return;
        }
        let command = frame[0];
        let reply = match self.request {
            LssRequest::Switch(_) if command == SWITCHED => LssReply::Done,
            LssRequest::SetNodeId(_) if command == SET_NODE_ID => return self.confirmed(frame),
            LssRequest::SetBitrate(_) if command == SET_BITRATE => return self.confirmed(frame),
            LssRequest::Store if command == STORE => return self.confirmed(frame),
            LssRequest::InquireNodeId if command == INQUIRE_NODE_ID => {
                LssReply::NodeId(NodeId::new(frame[1]).ok())
            }
            LssRequest::InquireIdentity if command == INQUIRE_IDENTITY + self.step => {
                self.found[usize::from(self.step)] = number(frame);
                if self.step < 3 {
                    self.step += 1;
                    self.out
                        .push_back([INQUIRE_IDENTITY + self.step, 0, 0, 0, 0, 0, 0, 0]);
                    return;
                }
                LssReply::Identity(from_parts(self.found))
            }
            LssRequest::Identify(_) if command == IDENTIFIED => LssReply::Done,
            LssRequest::IdentifyUnconfigured if command == UNCONFIGURED => LssReply::Done,
            LssRequest::FastScan if command == IDENTIFIED => {
                // Several may answer, so the next step waits for the end of this one's time.
                self.answered = true;
                return;
            }
            _ => return,
        };
        self.outcome = Some(Ok(reply));
    }

    fn confirmed(&mut self, frame: Bytes) {
        self.outcome = Some(match frame[1] {
            0 => Ok(LssReply::Done),
            code => Err(CanOpenError::LssRefused(code, frame[2])),
        });
    }

    pub(crate) fn on_timeout(&mut self, now: Duration) {
        let late = self.out.is_empty() && self.deadline.is_some_and(|d| d <= now);
        if self.outcome.is_some() || !late {
            return;
        }
        match self.request {
            LssRequest::FastScan => self.scan(),
            LssRequest::Identify(_) | LssRequest::IdentifyUnconfigured => {
                self.outcome = Some(Ok(LssReply::Nothing));
            }
            _ => self.outcome = Some(Err(CanOpenError::Timeout)),
        }
    }

    /// Goes on after the time for a step has passed.
    fn scan(&mut self) {
        let answered = core::mem::take(&mut self.answered);
        if self.step == 0 {
            if !answered {
                self.outcome = Some(Ok(LssReply::Nothing));
                return;
            }
        } else {
            let (part, step) = (
                (self.step - 1) / STEPS_PER_PART,
                (self.step - 1) % STEPS_PER_PART,
            );
            if step == STEPS_PER_PART - 1 {
                if !answered {
                    self.outcome = Some(Err(CanOpenError::Timeout));
                    return;
                }
                if part == 3 {
                    self.outcome = Some(Ok(LssReply::Identity(from_parts(self.found))));
                    return;
                }
            } else if !answered {
                // Nobody has a 0 there.
                self.found[usize::from(part)] |= 1 << (31 - step);
            }
        }
        self.step += 1;
        let (part, step) = (
            (self.step - 1) / STEPS_PER_PART,
            (self.step - 1) % STEPS_PER_PART,
        );
        let number = self.found[usize::from(part)];
        let frame = if step == STEPS_PER_PART - 1 {
            // Those with this number go on to the next part, or are found.
            fast_scan(number, 0, part, (part + 1) % 4)
        } else {
            fast_scan(number, 31 - step, part, part)
        };
        self.out.push_back(frame);
    }
}

fn fast_scan(number: u32, bit: u8, part: u8, next: u8) -> Bytes {
    let mut frame = with_number(FAST_SCAN, number);
    frame[5..].copy_from_slice(&[bit, part, next]);
    frame
}

// The slave

/// What a slave's node has to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SlaveAction {
    /// Start, as it has a node-ID now.
    Start,
    SetBitrate(u32),
    ActivateBitrate(Duration),
    Store,
}

#[derive(Debug, Default)]
pub(crate) struct LssSlave {
    configuring: bool,
    /// How many parts of the identity matched so far, in switching and in identifying.
    switching: u8,
    identifying: u8,
    /// The part that the fast scan is at.
    scanning: u8,
}

impl LssSlave {
    /// Handles a frame from the master. The node-ID is the one that the node will have
    /// after a reset.
    pub(crate) fn on_frame(
        &mut self,
        frame: Bytes,
        identity: Identity,
        active: Option<NodeId>,
        pending: &mut Option<NodeId>,
        bitrates: &[u32],
    ) -> (Option<Bytes>, Option<SlaveAction>) {
        let numbers = parts(identity);
        let command = frame[0];
        let short = |command, a, b| [command, a, b, 0, 0, 0, 0, 0];
        let reply = |frame| (Some(frame), None);
        match command {
            SWITCH_GLOBAL => {
                let was_configuring = self.configuring;
                self.configuring = frame[1] == 1;
                let start = was_configuring && !self.configuring;
                if start && active.is_none() && pending.is_some() {
                    return (None, Some(SlaveAction::Start));
                }
            }
            0x40..=0x43 => {
                let part = command - SWITCH_SELECTIVE;
                let matches = number(frame) == numbers[usize::from(part)];
                if advance(&mut self.switching, part, matches) == 4 {
                    self.switching = 0;
                    self.configuring = true;
                    return reply(short(SWITCHED, 0, 0));
                }
            }
            0x46..=0x4B => {
                let part = command - IDENTIFY;
                let value = number(frame);
                let matches = match part {
                    0 | 1 => value == numbers[usize::from(part)],
                    2 => value <= numbers[2],
                    3 => value >= numbers[2],
                    4 => value <= numbers[3],
                    _ => value >= numbers[3],
                };
                if advance(&mut self.identifying, part, matches) == 6 {
                    self.identifying = 0;
                    return reply(short(IDENTIFIED, 0, 0));
                }
            }
            IDENTIFY_UNCONFIGURED if active.is_none() && pending.is_none() => {
                return reply(short(UNCONFIGURED, 0, 0));
            }
            FAST_SCAN if active.is_none() && pending.is_none() && !self.configuring => {
                if self.scan(frame, numbers) {
                    return reply(short(IDENTIFIED, 0, 0));
                }
            }
            _ if !self.configuring => {}
            SET_NODE_ID => {
                let node = NodeId::new(frame[1]).ok();
                let valid = node.is_some() || frame[1] == NO_NODE_ID;
                if valid {
                    *pending = node;
                }
                return reply(short(SET_NODE_ID, u8::from(!valid), 0));
            }
            SET_BITRATE => {
                let bitrate =
                    lss_bitrate(frame[2]).filter(|b| frame[1] == 0 && bitrates.contains(b));
                let answer = short(SET_BITRATE, u8::from(bitrate.is_none()), 0);
                return (Some(answer), bitrate.map(SlaveAction::SetBitrate));
            }
            ACTIVATE_BITRATE => {
                let delay = u16::from_le_bytes([frame[1], frame[2]]);
                let delay = Duration::from_millis(delay.into());
                return (None, Some(SlaveAction::ActivateBitrate(delay)));
            }
            STORE => return (Some(short(STORE, 0, 0)), Some(SlaveAction::Store)),
            0x5A..=0x5D => {
                let part = usize::from(command - INQUIRE_IDENTITY);
                return reply(with_number(command, numbers[part]));
            }
            INQUIRE_NODE_ID => {
                let node = active.map_or(NO_NODE_ID, NodeId::as_raw);
                return reply(short(INQUIRE_NODE_ID, node, 0));
            }
            _ => {}
        }
        (None, None)
    }

    /// Whether to answer a step of the fast scan.
    fn scan(&mut self, frame: Bytes, numbers: [u32; 4]) -> bool {
        let (bit, part, next) = (frame[5], frame[6], frame[7]);
        if bit == 0x80 {
            self.scanning = 0;
            return true;
        }
        if bit > 31 || part > 3 || next > 3 || part != self.scanning {
            return false;
        }
        let difference = number(frame) ^ numbers[usize::from(part)];
        if difference >> bit != 0 {
            return false;
        }
        if bit == 0 && next != part {
            self.scanning = next;
            // After the last part, it starts over: this slave is the one.
            self.configuring = next < part;
        }
        true
    }
}

/// Counts matching parts, which have to come in order.
fn advance(matched: &mut u8, part: u8, is_same: bool) -> u8 {
    *matched = match (is_same, part) {
        (true, 0) => 1,
        (true, part) if part == *matched => part + 1,
        _ => 0,
    };
    *matched
}
