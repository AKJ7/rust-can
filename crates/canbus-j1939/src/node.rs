//! [`Node`]: the protocol, without a bus or a clock.

use alloc::collections::{BTreeMap, VecDeque};
use alloc::vec::Vec;
use core::time::Duration;

use canbus_core::{DataFrame, FdFrame, Frame, Result};

use crate::config::MAX_ADDRESS;
use crate::fd::{Assurance, Group};
use crate::transport::{ANSWER, CONFIRMATION, Control, HOLD, Kind, MAX_RETRIES, NEXT_PACKET};
use crate::{
    AbortReason, Config, GLOBAL_ADDRESS, J1939Error, J1939Id, J1939Message, NULL_ADDRESS, Name,
    Pgn, fast, fd,
};

/// How long other nodes have to object to a claim, and between attempts to send one.
const CLAIM_TIME: Duration = Duration::from_millis(250);
/// The priority of the transport protocol's frames.
const TRANSPORT_PRIORITY: u8 = 7;

/// Which message an [`Event`] is about, from [`Node::send`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SendId(u64);

/// What happened on a [`Node`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Event {
    /// The node has this address now, and can send.
    AddressClaimed(u8),
    /// Another node took the address. If this one can use others, it is trying to get one.
    AddressLost,
    /// The node can't get an address. [`Node::claim`] tries again.
    CannotClaim,
    /// A message was sent. One of more than 8 bytes to a single node has arrived there; of
    /// others, the last frame was handed out by [`Node::poll_transmit`].
    Sent(SendId),
    /// Sending a message was given up.
    SendFailed(SendId, J1939Error),
    /// A message for this node or every node was received.
    Received(J1939Message),
    /// Like [`Event::Received`], with data to check it with (J1939-22). Nothing has checked it.
    ReceivedWithAssurance(J1939Message, Assurance),
    /// Receiving a message of more than 8 bytes was given up.
    ReceiveFailed {
        /// The sender's address.
        source: u8,
        /// What the message was about.
        pgn: Pgn,
        /// Why.
        error: J1939Error,
    },
}

/// A node's side of the protocol: address claiming (J1939-81) and the transport protocols, with
/// any number of messages at the same time.
///
/// Up to 1785 bytes go with the transport protocol of J1939-21, and more with the extended one of
/// ISO 11783-3, which is only for messages to one node. With [`Config::fd`], it is that of
/// J1939-22. Messages about [`Config::fast_packets`] go as in NMEA 2000. All of these are
/// received at any time.
///
/// It does nothing by itself. Its user passes in received frames and the time, which
/// counts from any fixed moment, and in a loop:
///
/// 1. sends the frames that [`Node::poll_transmit`] returns, until there are none;
/// 2. handles what [`Node::poll_event`] returns, until there is nothing;
/// 3. waits for a frame, for [`Node::on_frame`], but only until [`Node::next_wakeup`], and
///    then calls [`Node::on_timeout`].
///
/// If frames can queue up before they reach the node, pass in all of them before calling
/// [`Node::on_timeout`], or it may miss that an answer came in time.
///
/// Requests for anything but its address are messages like others. The standard says to
/// answer those sent to one node, if only with a negative [`Pgn::ACKNOWLEDGMENT`]; that is
/// up to the user, and so is following a [`Pgn::COMMANDED_ADDRESS`].
#[derive(Debug)]
pub struct Node {
    name: Name,
    config: Config,
    claim: Claim,
    /// The address that this node has or is claiming.
    address: u8,
    /// When to send the claim, or that there is no address.
    announce: Option<Duration>,
    /// The other nodes' addresses.
    others: BTreeMap<u8, Name>,
    /// Frames that can go at once.
    outbox: VecDeque<Single>,
    /// In the order they were asked for. Those to the same destination go one by one.
    sending: Vec<Outgoing>,
    receiving: Vec<Incoming>,
    /// Fast packets being received, by the sender, the receiver and what they are about, and
    /// until when the next one has to come.
    fast: BTreeMap<(u8, Option<u8>, Pgn), (fast::Unfinished, Duration)>,
    /// The number of the next fast packet message.
    sequences: BTreeMap<Pgn, u8>,
    events: VecDeque<Event>,
    next_id: u64,
    /// What the last frame handed out was.
    last: Last,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Claim {
    /// No address was asked for.
    Off,
    /// Until this time others can object, once the claim is sent.
    Waiting(Option<Duration>),
    Claimed,
    Failed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Last {
    Claim,
    Message(SendId),
    Other,
}

#[derive(Debug)]
struct Single {
    frame: Frame,
    /// The message it belongs to, if it does.
    id: Option<SendId>,
    /// Whether it is the last frame of the message.
    is_last: bool,
}

/// A message being sent with a transport protocol.
#[derive(Debug)]
struct Outgoing {
    id: SendId,
    message: J1939Message,
    kind: Kind,
    packets: u32,
    state: SendState,
    /// The first packet of the block asked for last, and how often in a row it was asked
    /// for again.
    requested: u32,
    retries: u8,
    /// Whether every packet was sent at least once.
    complete: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SendState {
    /// Another message to the same destination goes first.
    Queued,
    Announce,
    AwaitAnswer(Duration),
    /// Say where the next packets start, with the extended protocol.
    Offset {
        next: u32,
        last: u32,
    },
    Data {
        next: u32,
        last: u32,
        offset: u32,
        due: Duration,
    },
    /// Say that all packets were sent, with J1939-22.
    Finish(Duration),
}

/// A message being received with a transport protocol.
#[derive(Debug)]
struct Incoming {
    message: J1939Message,
    kind: Kind,
    session: u8,
    len: usize,
    packets: u32,
    /// The last packet of the block.
    block_end: u32,
    /// How far the numbers in the frames are behind those of the packets. `None` until the sender
    /// has said it, with the extended protocol.
    offset: Option<u32>,
    /// The most packets that the sender allows in one.
    limit: u8,
    retries: u8,
    deadline: Duration,
}

impl Incoming {
    /// The number of the next packet.
    fn next(&self) -> u32 {
        let done = self.message.data.len().div_ceil(self.kind.packet_len());
        u32::try_from(done + 1).unwrap_or(u32::MAX)
    }

    fn is_complete(&self) -> bool {
        self.message.data.len() == self.len
    }
}

/// Which message being received a frame is about.
#[derive(Debug, Clone, Copy)]
struct Link {
    kind: Kind,
    session: u8,
    source: u8,
    destination: Option<u8>,
    priority: u8,
}

impl Node {
    /// A node, which starts to claim its address if the configuration has one.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`](canbus_core::ErrorKind::InvalidInput) if the
    /// configuration is invalid.
    pub fn new(name: Name, config: Config) -> Result<Self> {
        config.check()?;
        let mut node = Self {
            name,
            claim: Claim::Off,
            address: NULL_ADDRESS,
            announce: None,
            others: BTreeMap::new(),
            outbox: VecDeque::new(),
            sending: Vec::new(),
            receiving: Vec::new(),
            fast: BTreeMap::new(),
            sequences: BTreeMap::new(),
            events: VecDeque::new(),
            next_id: 0,
            last: Last::Other,
            config,
        };
        if let Some(address) = node.config.address {
            node.start_claim(address, Duration::ZERO);
        }
        Ok(node)
    }

    /// The NAME.
    pub fn name(&self) -> Name {
        self.name
    }

    /// The configuration.
    pub fn config(&self) -> &Config {
        &self.config
    }

    /// The node's address, once it is claimed.
    pub fn address(&self) -> Option<u8> {
        (self.claim == Claim::Claimed).then_some(self.address)
    }

    /// The other nodes that were seen claiming an address. To hear of all, send a request
    /// for [`Pgn::ADDRESS_CLAIMED`] to every node.
    pub fn others(&self) -> impl Iterator<Item = (u8, Name)> + '_ {
        self.others.iter().map(|(&address, &name)| (address, name))
    }

    /// Claims an address, instead of the current one if there is one. Messages being sent
    /// are given up. [`Event::AddressClaimed`] or [`Event::CannotClaim`] follows.
    ///
    /// # Errors
    ///
    /// [`J1939Error::InvalidDestination`] if the address is above 253.
    pub fn claim(&mut self, address: u8, now: Duration) -> Result<(), J1939Error> {
        if address > MAX_ADDRESS {
            return Err(J1939Error::InvalidDestination(address));
        }
        self.drop_sessions();
        self.start_claim(address, now);
        Ok(())
    }

    /// Starts sending a message. [`Event::Sent`] or [`Event::SendFailed`] follows.
    ///
    /// # Errors
    ///
    /// [`J1939Error::NoAddress`], or one that says what is wrong with the message.
    pub fn send(&mut self, message: &J1939Message) -> Result<SendId, J1939Error> {
        let source = self.address().ok_or(J1939Error::NoAddress)?;
        let mut message = message.clone();
        message.source = source;
        if message.destination == Some(GLOBAL_ADDRESS) {
            message.destination = None;
        }
        if let Some(address) = message.destination {
            if address == NULL_ADDRESS {
                return Err(J1939Error::InvalidDestination(address));
            }
        }
        let id = SendId(self.next_id);
        let len = message.data.len();
        let to = message.destination;
        // Those that all nodes must understand, whether they know J1939-22 or not
        let is_basic = message.requested() == Some(Pgn::ADDRESS_CLAIMED);
        let frame_len = Group::new(message.pgn, []).frame_len() + len;
        if self.config.fast_packets.contains(&message.pgn) {
            self.send_fast(id, &message)?;
        } else if self.config.fd && !is_basic && frame_len <= 64 {
            self.send_container(id, to, message.priority, &[message.into()])?;
        } else if len <= 8 {
            let to = J1939Id::new(message.priority, message.pgn, source, to)?;
            self.outbox.extend(single(to, &message.data, id));
        } else {
            let kind = match to {
                _ if self.config.fd => Kind::Fd,
                Some(_) if len > Kind::Classic.max_len() => Kind::Extended,
                _ => Kind::Classic,
            };
            let packets = kind.packet_count(len).ok_or(J1939Error::TooLong)?;
            if message.priority > 7 {
                return Err(J1939Error::InvalidPriority(message.priority));
            }
            self.sending.push(Outgoing {
                id,
                message,
                kind,
                packets,
                state: SendState::Queued,
                requested: 0,
                retries: 0,
                complete: false,
            });
            self.start_queued();
        }
        self.next_id += 1;
        Ok(id)
    }

    /// Starts sending several parameter groups in one CAN FD frame (J1939-22), to one node, or to
    /// all with `None`. [`Event::Sent`] or [`Event::SendFailed`] follows.
    ///
    /// # Errors
    ///
    /// - [`J1939Error::TooLong`] if they need more than 64 bytes. Each needs 4 more than its data.
    /// - [`J1939Error::InvalidAssurance`], [`J1939Error::InvalidPriority`],
    ///   [`J1939Error::InvalidDestination`] and [`J1939Error::NoAddress`].
    pub fn send_groups(
        &mut self,
        destination: Option<u8>,
        priority: u8,
        groups: &[Group],
    ) -> Result<SendId, J1939Error> {
        if destination == Some(NULL_ADDRESS) {
            return Err(J1939Error::InvalidDestination(NULL_ADDRESS));
        }
        let id = SendId(self.next_id);
        self.send_container(id, destination, priority, groups)?;
        self.next_id += 1;
        Ok(id)
    }

    fn send_container(
        &mut self,
        id: SendId,
        destination: Option<u8>,
        priority: u8,
        groups: &[Group],
    ) -> Result<(), J1939Error> {
        let source = self.address().ok_or(J1939Error::NoAddress)?;
        let to = J1939Id::new(priority, Pgn::CONTAINER, source, destination)?;
        let data = fd::join(groups)?;
        self.outbox
            .extend(self.fd_frame(to, &data).map(|frame| Single {
                frame,
                id: Some(id),
                is_last: true,
            }));
        Ok(())
    }

    fn send_fast(&mut self, id: SendId, message: &J1939Message) -> Result<(), J1939Error> {
        if message.data.len() > fast::MAX_LEN {
            return Err(J1939Error::TooLong);
        }
        let (pgn, priority) = (message.pgn, message.priority);
        let to = J1939Id::new(priority, pgn, self.address, message.destination)?;
        let sequence = self.sequences.entry(pgn).or_default();
        let frames = fast::split(&message.data, *sequence);
        *sequence = (*sequence + 1) % 8;
        for data in frames {
            self.outbox
                .extend(single(to, &data, id).map(|frame| Single {
                    is_last: false,
                    ..frame
                }));
        }
        if let Some(last) = self.outbox.back_mut() {
            last.is_last = true;
        }
        Ok(())
    }

    fn fd_frame(&self, id: J1939Id, data: &[u8]) -> Option<Frame> {
        let frame = FdFrame::new(id.to_id(), data).ok()?;
        Some(frame.with_brs(self.config.brs).into())
    }

    /// A frame of a transport protocol.
    fn transport_frame(
        &self,
        kind: Kind,
        pgn: Pgn,
        destination: Option<u8>,
        data: &[u8],
    ) -> Option<Frame> {
        let id = J1939Id::new(TRANSPORT_PRIORITY, pgn, self.address, destination).ok()?;
        match kind {
            Kind::Fd => self.fd_frame(id, data),
            Kind::Classic | Kind::Extended => frame(id, data),
        }
    }

    /// The next thing that happened.
    pub fn poll_event(&mut self) -> Option<Event> {
        self.events.pop_front()
    }

    /// The next frame to send now, if there is one.
    pub fn poll_transmit(&mut self, now: Duration) -> Option<Frame> {
        if self.announce.is_some_and(|due| due <= now) {
            self.announce = None;
            self.last = Last::Claim;
            if let Claim::Waiting(until) = &mut self.claim {
                // Announcing it again doesn't start the time over.
                until.get_or_insert(now.saturating_add(CLAIM_TIME));
            }
            let source = match self.claim {
                Claim::Waiting(_) | Claim::Claimed => self.address,
                Claim::Off | Claim::Failed => NULL_ADDRESS,
            };
            let id = J1939Id::new(6, Pgn::ADDRESS_CLAIMED, source, None).ok()?;
            return frame(id, &self.name.as_raw().to_le_bytes());
        }
        if let Some(Single { frame, id, is_last }) = self.outbox.pop_front() {
            self.last = id.map_or(Last::Other, Last::Message);
            self.events.extend(id.filter(|_| is_last).map(Event::Sent));
            return Some(frame);
        }
        let ready = |s: &Outgoing| match s.state {
            SendState::Announce | SendState::Offset { .. } => true,
            SendState::Data { due, .. } | SendState::Finish(due) => due <= now,
            SendState::Queued | SendState::AwaitAnswer(_) => false,
        };
        let index = self.sending.iter().position(ready)?;
        self.transmit_part(index, now)
    }

    /// The next frame of a message that goes with a transport protocol.
    fn transmit_part(&mut self, index: usize, now: Duration) -> Option<Frame> {
        let interval = self.config.broadcast_interval;
        let session = &mut self.sending[index];
        let (id, kind, packets) = (session.id, session.kind, session.packets);
        let (destination, pgn) = (session.message.destination, session.message.pgn);
        // `send` checked the length.
        let len = u32::try_from(session.message.data.len()).unwrap_or(u32::MAX);
        let after = |interval| now.saturating_add(interval);
        // The next one to every node has to wait.
        let next_due = if destination.is_none() {
            after(interval)
        } else {
            now
        };
        self.last = Last::Message(id);
        let mut is_sent = false;
        let control = match session.state {
            SendState::Data {
                next, last, offset, ..
            } => {
                session.complete |= next == packets;
                let data = kind.packet(0, &session.message.data, next, offset);
                session.state = if next < last {
                    SendState::Data {
                        next: next + 1,
                        last,
                        offset,
                        due: next_due,
                    }
                } else if kind == Kind::Fd && last == packets {
                    SendState::Finish(next_due)
                } else {
                    is_sent = destination.is_none();
                    SendState::AwaitAnswer(after(ANSWER))
                };
                if is_sent {
                    self.finish_send(index, Event::Sent(id));
                }
                return self.transport_frame(kind, kind.data_pgn(), destination, &data);
            }
            SendState::Offset { next, last } => {
                session.state = SendState::Data {
                    next,
                    last,
                    offset: next - 1,
                    due: now,
                };
                Control::Offset {
                    packets: u8::try_from(last + 1 - next).unwrap_or(u8::MAX),
                    offset: next - 1,
                }
            }
            SendState::Finish(_) => {
                is_sent = destination.is_none();
                session.state = SendState::AwaitAnswer(after(CONFIRMATION));
                Control::Finished { len, packets }
            }
            _ if destination.is_none() => {
                session.state = SendState::Data {
                    next: 1,
                    last: packets,
                    offset: 0,
                    due: next_due,
                };
                Control::Broadcast { len, packets }
            }
            _ => {
                session.state = SendState::AwaitAnswer(after(ANSWER));
                Control::RequestToSend {
                    len,
                    packets,
                    limit: 0xFF,
                }
            }
        };
        if is_sent {
            self.finish_send(index, Event::Sent(id));
        }
        let data = control.encode(kind, 0, pgn);
        self.transport_frame(kind, kind.control_pgn(), destination, &data)
    }

    /// Says that the last frame from [`Node::poll_transmit`] could not be sent.
    ///
    /// If it belonged to a message, that is given up and returned here, without an event.
    /// Claims are sent again after a while.
    pub fn on_send_error(&mut self, now: Duration) -> Option<SendId> {
        match core::mem::replace(&mut self.last, Last::Other) {
            Last::Claim => {
                self.announce = Some(now.saturating_add(CLAIM_TIME));
                if let Claim::Waiting(until) = &mut self.claim {
                    *until = None;
                }
                None
            }
            Last::Message(id) => {
                self.events.retain(|e| *e != Event::Sent(id));
                self.sending.retain(|s| s.id != id);
                self.outbox.retain(|s| s.id != Some(id));
                self.start_queued();
                Some(id)
            }
            Last::Other => None,
        }
    }

    /// Takes a received frame. Those that aren't J1939, or for other nodes, are ignored.
    pub fn on_frame(&mut self, frame: &Frame, now: Duration) {
        let (raw, data, is_fd) = match frame {
            Frame::Data(frame) => (frame.id(), frame.data(), false),
            Frame::Fd(frame) => (frame.id(), frame.data(), true),
            _ => return,
        };
        let Some(id) = J1939Id::from_id(raw) else {
            return;
        };
        if id.pgn() == Pgn::ADDRESS_CLAIMED {
            if let Ok(name) = data.try_into() {
                self.on_claim(id.source(), Name::from_raw(u64::from_le_bytes(name)), now);
            }
            return;
        }
        let claimed_or_wanted = matches!(self.claim, Claim::Claimed | Claim::Waiting(_));
        let for_us = match id.destination() {
            None => true,
            Some(address) => claimed_or_wanted && address == self.address,
        };
        if !for_us {
            return;
        }
        // What is for an address that isn't ours yet is for the node that had it before.
        let ours = id.destination().is_none() || self.claim == Claim::Claimed;
        if let Some((kind, is_data)) = Kind::of(id.pgn(), is_fd) {
            if ours {
                self.on_transport(kind, is_data, id, data, now);
            }
            return;
        }
        let message = |pgn, data| J1939Message {
            pgn,
            priority: id.priority(),
            source: id.source(),
            destination: id.destination(),
            data,
        };
        if is_fd && id.pgn() == Pgn::CONTAINER {
            for group in fd::split(data) {
                self.on_message(message(group.pgn, group.data), group.assurance, ours, now);
            }
        } else if self.config.fast_packets.contains(&id.pgn()) {
            if ours {
                self.on_fast(message(id.pgn(), Vec::new()), data, now);
            }
        } else {
            self.on_message(message(id.pgn(), data.to_vec()), None, ours, now);
        }
    }

    /// Takes a message that came in one frame.
    fn on_message(
        &mut self,
        message: J1939Message,
        assurance: Option<Assurance>,
        ours: bool,
        now: Duration,
    ) {
        if message.requested() == Some(Pgn::ADDRESS_CLAIMED) {
            match self.claim {
                Claim::Waiting(_) | Claim::Claimed => self.announce = Some(now),
                Claim::Failed => self.announce = Some(self.after_random_delay(now)),
                Claim::Off => {}
            }
        } else if ours {
            self.events.push_back(match assurance {
                Some(assurance) => Event::ReceivedWithAssurance(message, assurance),
                None => Event::Received(message),
            });
        }
    }

    fn on_fast(&mut self, mut message: J1939Message, data: &[u8], now: Duration) {
        let key = (message.source, message.destination, message.pgn);
        let mut current = self.fast.remove(&key).map(|(message, _)| message);
        let (step, lost) = fast::Unfinished::feed(&mut current, data);
        if lost {
            self.events.push_back(Event::ReceiveFailed {
                source: message.source,
                pgn: message.pgn,
                error: J1939Error::Lost,
            });
        }
        if let fast::Step::Complete(data) = step {
            message.data = data;
            self.events.push_back(Event::Received(message));
        }
        if let Some(current) = current {
            let deadline = now.saturating_add(NEXT_PACKET);
            self.fast.insert(key, (current, deadline));
        }
    }

    fn on_transport(&mut self, kind: Kind, is_data: bool, id: J1939Id, data: &[u8], now: Duration) {
        let mut link = Link {
            kind,
            session: 0,
            source: id.source(),
            destination: id.destination(),
            priority: id.priority(),
        };
        if is_data {
            if let Some((session, number, data)) = kind.split_packet(data) {
                link.session = session;
                self.on_data(link, number, data, now);
            }
        } else if let Some((control, session, pgn)) = Control::decode(kind, data) {
            link.session = session;
            self.on_control(link, control, pgn, now);
        }
    }

    /// When to call [`Node::poll_transmit`] and [`Node::on_timeout`] again, unless a frame
    /// comes first. `None` if only a frame or a call can change anything.
    pub fn next_wakeup(&self) -> Option<Duration> {
        if !self.outbox.is_empty() {
            return Some(Duration::ZERO);
        }
        let claim = match self.claim {
            Claim::Waiting(until) => until,
            _ => None,
        };
        let sending = self.sending.iter().filter_map(|s| match s.state {
            SendState::Queued => None,
            SendState::Announce | SendState::Offset { .. } => Some(Duration::ZERO),
            SendState::AwaitAnswer(time)
            | SendState::Finish(time)
            | SendState::Data { due: time, .. } => Some(time),
        });
        let receiving = self.receiving.iter().map(|r| r.deadline);
        let claims = [self.announce, claim].into_iter().flatten();
        let fast = self.fast.values().map(|(_, deadline)| *deadline);
        claims.chain(sending).chain(receiving).chain(fast).min()
    }

    /// Completes the claim if nobody objected, and gives up what other nodes took too long
    /// for.
    pub fn on_timeout(&mut self, now: Duration) {
        if matches!(self.claim, Claim::Waiting(Some(until)) if until <= now) {
            self.claim = Claim::Claimed;
            self.events.push_back(Event::AddressClaimed(self.address));
        }
        let late = |s: &Outgoing| matches!(s.state, SendState::AwaitAnswer(t) if t <= now);
        while let Some(index) = self.sending.iter().position(late) {
            self.abort_send(index, AbortReason::TIMEOUT, J1939Error::Timeout);
        }
        while let Some(index) = self.receiving.iter().position(|r| r.deadline <= now) {
            self.abort_reception(index, AbortReason::TIMEOUT, J1939Error::Timeout);
        }
        let events = &mut self.events;
        self.fast.retain(|(source, _, pgn), (_, deadline)| {
            let keep = *deadline > now;
            if !keep {
                events.push_back(Event::ReceiveFailed {
                    source: *source,
                    pgn: *pgn,
                    error: J1939Error::Timeout,
                });
            }
            keep
        });
    }

    // Address claiming

    fn start_claim(&mut self, address: u8, now: Duration) {
        self.address = address;
        self.claim = Claim::Waiting(None);
        self.announce = Some(now);
    }

    fn on_claim(&mut self, address: u8, name: Name, now: Duration) {
        if name == self.name {
            return;
        }
        self.others.retain(|_, other| *other != name);
        // Those without an address say so with the null address.
        if address > MAX_ADDRESS {
            return;
        }
        let ours = matches!(self.claim, Claim::Waiting(_) | Claim::Claimed);
        if !ours || address != self.address {
            self.others.insert(address, name);
        } else if self.name < name {
            self.announce = Some(now);
        } else {
            self.others.insert(address, name);
            self.lose_address(now);
        }
    }

    fn lose_address(&mut self, now: Duration) {
        if self.claim == Claim::Claimed {
            self.events.push_back(Event::AddressLost);
        }
        self.drop_sessions();
        let mut addresses = self.config.other_addresses.clone();
        let free = addresses.find(|a| !self.others.contains_key(a));
        match free {
            Some(address) if self.name.is_arbitrary_address_capable() => {
                self.start_claim(address, now);
            }
            _ => {
                self.claim = Claim::Failed;
                self.announce = Some(self.after_random_delay(now));
                self.events.push_back(Event::CannotClaim);
            }
        }
    }

    /// 0–153 ms later, so that nodes without an address, which all send with the same
    /// identifier, don't do so at once. As their NAMEs differ, so do their delays.
    fn after_random_delay(&self, now: Duration) -> Duration {
        let mixed = self.name.as_raw().wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 56;
        now.saturating_add(Duration::from_micros(600 * mixed))
    }

    /// Gives up all messages that depend on the address.
    fn drop_sessions(&mut self) {
        let lost = |id| Event::SendFailed(id, J1939Error::AddressLost);
        let singles = self.outbox.drain(..).filter(|single| single.is_last);
        let singles = singles.filter_map(|single| single.id);
        self.events.extend(singles.map(lost));
        self.events
            .extend(self.sending.drain(..).map(|s| lost(s.id)));
        let events = &mut self.events;
        self.fast
            .retain(|(_, destination, _), _| destination.is_none());
        self.receiving.retain(|r| {
            let keep = r.message.destination.is_none();
            if !keep {
                events.push_back(Event::ReceiveFailed {
                    source: r.message.source,
                    pgn: r.message.pgn,
                    error: J1939Error::AddressLost,
                });
            }
            keep
        });
    }

    // Transport protocols

    fn control(&mut self, link: Link, control: Control, pgn: Pgn) {
        let data = control.encode(link.kind, link.session, pgn);
        let frame =
            self.transport_frame(link.kind, link.kind.control_pgn(), Some(link.source), &data);
        self.outbox.extend(frame.map(|frame| Single {
            frame,
            id: None,
            is_last: false,
        }));
    }

    fn abort(&mut self, link: Link, reason: AbortReason, pgn: Pgn) {
        // J1939-22 has only the first ones.
        let reason = if link.kind == Kind::Fd && reason.0 > 4 {
            AbortReason::RESOURCES
        } else {
            reason
        };
        self.control(link, Control::Abort(reason), pgn);
    }

    fn on_control(&mut self, link: Link, control: Control, pgn: Pgn, now: Duration) {
        let source = link.source;
        let broadcast = link.destination.is_none();
        if !broadcast && source > MAX_ADDRESS {
            return; // there is nobody to answer
        }
        match control {
            Control::Broadcast { len, packets } if broadcast => {
                if let Some(len) = self.check_announced(link.kind, len, packets) {
                    self.interrupt_reception(link);
                    self.start_reception(link, pgn, (len, packets), 0xFF, now);
                }
            }
            Control::RequestToSend {
                len,
                packets,
                limit,
            } if !broadcast => {
                let Some(checked) = self.check_announced(link.kind, len, packets) else {
                    let max = match link.kind {
                        Kind::Classic => Kind::Classic.max_len(),
                        kind => self.config.max_len.min(kind.max_len()),
                    };
                    let is_too_long = usize::try_from(len).map_or(true, |len| len > max);
                    let reason = match link.kind {
                        _ if !is_too_long => AbortReason::OTHER,
                        Kind::Classic => AbortReason::TOO_LONG,
                        _ => AbortReason::RESOURCES,
                    };
                    self.abort(link, reason, pgn);
                    return;
                };
                let current = self.incoming(link);
                if current.is_some_and(|i| self.receiving[i].message.pgn != pgn) {
                    self.abort(link, AbortReason::BUSY, pgn);
                    return;
                }
                self.interrupt_reception(link);
                // 0 makes no sense, so take it for no limit.
                let limit = if limit == 0 { 0xFF } else { limit };
                self.start_reception(link, pgn, (checked, packets), limit, now);
                self.ask_for_block(self.receiving.len() - 1, now);
            }
            Control::ClearToSend { packets, next } if !broadcast => {
                if let Some(index) = self.outgoing(link, pgn) {
                    self.on_clear_to_send(index, packets, next, now);
                }
            }
            Control::EndOfMessage { .. } if !broadcast => {
                if let Some(index) = self.outgoing(link, pgn) {
                    if self.sending[index].complete {
                        let id = self.sending[index].id;
                        self.finish_send(index, Event::Sent(id));
                    }
                }
            }
            Control::Offset { packets, offset } => {
                if let Some(index) = self.receiving_about(link, pgn) {
                    self.on_offset(index, packets, offset, now);
                }
            }
            Control::Finished { len, packets } => {
                if let Some(index) = self.receiving_about(link, pgn) {
                    self.on_finished(index, len, packets, now);
                }
            }
            Control::Abort(reason) if !broadcast => {
                // Either side can give up, and the frame doesn't say which one did.
                let error = J1939Error::Aborted(reason);
                if let Some(index) = self.outgoing(link, pgn) {
                    let id = self.sending[index].id;
                    self.finish_send(index, Event::SendFailed(id, error));
                }
                if let Some(index) = self.receiving_about(link, pgn) {
                    self.fail_reception(index, error);
                }
            }
            _ => {}
        }
    }

    /// The length of a message that another node announces, if that makes sense.
    fn check_announced(&self, kind: Kind, len: u32, packets: u32) -> Option<usize> {
        let len = usize::try_from(len).ok()?;
        let fits = len <= self.config.max_len.max(Kind::Classic.max_len());
        (fits && kind.packet_count(len) == Some(packets)).then_some(len)
    }

    /// The message being sent to a node, if it is the one an answer is about.
    fn outgoing(&self, link: Link, pgn: Pgn) -> Option<usize> {
        self.sending.iter().position(|s| {
            s.message.destination == Some(link.source)
                && s.message.pgn == pgn
                && (s.kind, 0) == (link.kind, link.session)
                && !matches!(s.state, SendState::Queued | SendState::Announce)
        })
    }

    fn on_clear_to_send(&mut self, index: usize, packets: u8, next: u32, now: Duration) {
        let session = &mut self.sending[index];
        if matches!(
            session.state,
            SendState::Data { .. } | SendState::Offset { .. }
        ) {
            self.abort_send(
                index,
                AbortReason::REQUEST_WHILE_SENDING,
                J1939Error::UnexpectedRequest,
            );
            return;
        }
        if packets == 0 {
            session.state = SendState::AwaitAnswer(now.saturating_add(HOLD));
            return;
        }
        if next == 0 || next > session.packets {
            return;
        }
        if next > session.requested {
            session.retries = 0;
        } else if session.retries < MAX_RETRIES {
            session.retries += 1;
        } else {
            self.abort_send(
                index,
                AbortReason::TOO_MANY_REQUESTS,
                J1939Error::UnexpectedRequest,
            );
            return;
        }
        session.requested = next;
        let last = next.saturating_add(u32::from(packets) - 1);
        let last = last.min(session.packets);
        session.state = if session.kind == Kind::Extended {
            SendState::Offset { next, last }
        } else {
            SendState::Data {
                next,
                last,
                offset: 0,
                due: now,
            }
        };
    }

    fn finish_send(&mut self, index: usize, event: Event) {
        self.sending.remove(index);
        self.events.push_back(event);
        self.start_queued();
    }

    fn abort_send(&mut self, index: usize, reason: AbortReason, error: J1939Error) {
        let session = &self.sending[index];
        let (id, pgn) = (session.id, session.message.pgn);
        if let Some(destination) = session.message.destination {
            let link = Link {
                kind: session.kind,
                session: 0,
                source: destination,
                destination: None,
                priority: TRANSPORT_PRIORITY,
            };
            self.abort(link, reason, pgn);
        }
        self.finish_send(index, Event::SendFailed(id, error));
    }

    /// Starts each message that has no other to the same destination before it.
    fn start_queued(&mut self) {
        for index in 0..self.sending.len() {
            let (before, rest) = self.sending.split_at_mut(index);
            let session = &mut rest[0];
            let destination = session.message.destination;
            if session.state == SendState::Queued
                && before.iter().all(|s| s.message.destination != destination)
            {
                session.state = SendState::Announce;
            }
        }
    }

    /// The message being received from a node, to this one or to every node.
    fn incoming(&self, link: Link) -> Option<usize> {
        self.receiving.iter().position(|r| {
            (r.kind, r.session) == (link.kind, link.session)
                && (r.message.source, r.message.destination) == (link.source, link.destination)
        })
    }

    /// The same, if it is about this.
    fn receiving_about(&self, link: Link, pgn: Pgn) -> Option<usize> {
        let index = self.incoming(link);
        index.filter(|&index| self.receiving[index].message.pgn == pgn)
    }

    fn start_reception(
        &mut self,
        link: Link,
        pgn: Pgn,
        (len, packets): (usize, u32),
        limit: u8,
        now: Duration,
    ) {
        self.receiving.push(Incoming {
            message: J1939Message {
                pgn,
                priority: link.priority,
                source: link.source,
                destination: link.destination,
                // The length is only a claim, so longer ones grow with what comes.
                data: Vec::with_capacity(len.min(Kind::Classic.max_len())),
            },
            kind: link.kind,
            session: link.session,
            len,
            packets,
            block_end: packets,
            offset: Some(0),
            limit,
            retries: 0,
            deadline: now.saturating_add(NEXT_PACKET),
        });
    }

    fn link_of(&self, index: usize) -> Link {
        let session = &self.receiving[index];
        Link {
            kind: session.kind,
            session: session.session,
            source: session.message.source,
            destination: session.message.destination,
            priority: session.message.priority,
        }
    }

    /// Asks for the next packets of a message to this node.
    fn ask_for_block(&mut self, index: usize, now: Duration) {
        let link = self.link_of(index);
        let session = &mut self.receiving[index];
        let next = session.next();
        let left = session.packets + 1 - next;
        let most = session.limit.min(self.config.packets_per_block);
        let packets = u8::try_from(left).map_or(most, |left| left.min(most));
        session.block_end = next + u32::from(packets) - 1;
        session.offset = (session.kind != Kind::Extended).then_some(0);
        session.deadline = now.saturating_add(ANSWER);
        let pgn = session.message.pgn;
        self.control(link, Control::ClearToSend { packets, next }, pgn);
    }

    /// Asks again for what is missing, unless that was too often.
    fn ask_again(&mut self, index: usize, now: Duration) {
        let session = &mut self.receiving[index];
        if session.retries < MAX_RETRIES {
            session.retries += 1;
            self.ask_for_block(index, now);
        } else {
            self.abort_reception(index, AbortReason::TOO_MANY_REQUESTS, J1939Error::Lost);
        }
    }

    /// The sender says which packets come next.
    fn on_offset(&mut self, index: usize, packets: u8, offset: u32, now: Duration) {
        let session = &mut self.receiving[index];
        let last = offset.saturating_add(packets.into());
        let reason = if offset.saturating_add(1) != session.next() {
            AbortReason::WRONG_OFFSET
        } else if packets == 0 || last > session.block_end {
            AbortReason::TOO_MANY_PACKETS
        } else {
            session.block_end = last;
            session.offset = Some(offset);
            session.deadline = now.saturating_add(NEXT_PACKET);
            return;
        };
        self.abort_reception(index, reason, J1939Error::Lost);
    }

    /// The sender says that it has sent everything.
    fn on_finished(&mut self, index: usize, len: u32, packets: u32, now: Duration) {
        let session = &self.receiving[index];
        let same = usize::try_from(len) == Ok(session.len) && packets == session.packets;
        if !same {
            self.abort_reception(index, AbortReason::RESOURCES, J1939Error::Lost);
        } else if session.is_complete() {
            self.finish_reception(index);
        } else if session.message.destination.is_none() {
            self.fail_reception(index, J1939Error::Lost);
        } else {
            self.ask_again(index, now);
        }
    }

    fn on_data(&mut self, link: Link, number: u32, data: &[u8], now: Duration) {
        let Some(index) = self.incoming(link) else {
            return;
        };
        let session = &mut self.receiving[index];
        let next = session.next();
        let broadcast = session.message.destination.is_none();
        let missing = session.len - session.message.data.len();
        let wanted = missing.min(session.kind.packet_len());
        // Without the offset, what comes is useless, but it still tells where the block ends.
        let offset = session.offset.unwrap_or(next - 1);
        let number = number.saturating_add(offset);
        if number < next || number > session.block_end || data.len() < wanted {
            return;
        }
        session.deadline = now.saturating_add(NEXT_PACKET);
        // With J1939-22, the sender says when it has sent all.
        let says_end = session.kind == Kind::Fd && session.block_end == session.packets;
        if number > next || session.offset.is_none() {
            if broadcast {
                self.fail_reception(index, J1939Error::Lost);
            } else if number == session.block_end && !says_end {
                // Asking earlier would interrupt the sender, which isn't allowed.
                self.ask_again(index, now);
            }
            return;
        }
        session.message.data.extend(&data[..wanted]);
        session.retries = 0;
        if session.is_complete() {
            if session.kind != Kind::Fd {
                self.finish_reception(index);
            }
        } else if number == session.block_end {
            self.ask_for_block(index, now);
        }
    }

    fn finish_reception(&mut self, index: usize) {
        let link = self.link_of(index);
        let Incoming {
            message, packets, ..
        } = self.receiving.remove(index);
        if message.destination.is_some() {
            let len = u32::try_from(message.data.len()).unwrap_or(u32::MAX);
            self.control(link, Control::EndOfMessage { len, packets }, message.pgn);
        }
        self.events.push_back(Event::Received(message));
    }

    fn interrupt_reception(&mut self, link: Link) {
        if let Some(index) = self.incoming(link) {
            self.fail_reception(index, J1939Error::Interrupted);
        }
    }

    fn fail_reception(&mut self, index: usize, error: J1939Error) {
        let message = self.receiving.remove(index).message;
        self.events.push_back(Event::ReceiveFailed {
            source: message.source,
            pgn: message.pgn,
            error,
        });
    }

    fn abort_reception(&mut self, index: usize, reason: AbortReason, error: J1939Error) {
        let link = self.link_of(index);
        let pgn = self.receiving[index].message.pgn;
        if link.destination.is_some() {
            self.abort(link, reason, pgn);
        }
        self.fail_reception(index, error);
    }
}

/// A message in one frame.
fn single(to: J1939Id, data: &[u8], id: SendId) -> Option<Single> {
    Some(Single {
        frame: frame(to, data)?,
        id: Some(id),
        is_last: true,
    })
}

/// `None` never happens: the data has at most 8 bytes.
fn frame(id: J1939Id, data: &[u8]) -> Option<Frame> {
    DataFrame::new(id.to_id(), data).ok().map(Into::into)
}
