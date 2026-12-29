//! [`Node`]: the protocol, without a bus or a clock.

use alloc::collections::{BTreeMap, VecDeque};
use alloc::vec::Vec;
use core::time::Duration;

use canbus_core::{DataFrame, Frame, Result};

use crate::config::MAX_ADDRESS;
use crate::transport::{
    self, ANSWER, Control, HOLD, MAX_LEN, MAX_RETRIES, NEXT_PACKET, PACKET_LEN,
};
use crate::{
    AbortReason, Config, GLOBAL_ADDRESS, J1939Error, J1939Id, J1939Message, NULL_ADDRESS, Name, Pgn,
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

/// A node's side of the protocol: address claiming (J1939-81) and the transport protocol
/// (J1939-21), with any number of messages at the same time.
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
    /// Single frames to send, and which message each is, if it is one.
    outbox: VecDeque<(Frame, Option<SendId>)>,
    /// In the order they were asked for. Those to the same destination go one by one.
    sending: Vec<Outgoing>,
    receiving: Vec<Incoming>,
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

/// A message of more than 8 bytes being sent.
#[derive(Debug)]
struct Outgoing {
    id: SendId,
    message: J1939Message,
    packets: u8,
    state: SendState,
    /// The first packet of the block asked for last, and how often in a row it was asked
    /// for again.
    requested: u8,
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
    Data {
        next: u8,
        last: u8,
        due: Duration,
    },
}

/// A message of more than 8 bytes being received.
#[derive(Debug)]
struct Incoming {
    message: J1939Message,
    len: usize,
    /// The last packet of the block.
    block_end: usize,
    /// The most packets that the sender allows in one.
    limit: u8,
    retries: u8,
    deadline: Duration,
}

impl Incoming {
    /// The number of the next packet.
    fn next(&self) -> usize {
        self.message.data.len() / PACKET_LEN + 1
    }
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
        if message.data.len() <= 8 {
            let destination = message.destination;
            let to = J1939Id::new(message.priority, message.pgn, source, destination)?;
            self.outbox
                .extend(frame(to, &message.data).map(|f| (f, Some(id))));
        } else if message.data.len() <= MAX_LEN {
            if message.priority > 7 {
                return Err(J1939Error::InvalidPriority(message.priority));
            }
            self.sending.push(Outgoing {
                id,
                packets: transport::packet_count(message.data.len()),
                message,
                state: SendState::Queued,
                requested: 0,
                retries: 0,
                complete: false,
            });
            self.start_queued();
        } else {
            return Err(J1939Error::TooLong);
        }
        self.next_id += 1;
        Ok(id)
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
        if let Some((frame, id)) = self.outbox.pop_front() {
            self.last = id.map_or(Last::Other, Last::Message);
            self.events.extend(id.map(Event::Sent));
            return Some(frame);
        }
        let ready = |s: &Outgoing| match s.state {
            SendState::Announce => true,
            SendState::Data { due, .. } => due <= now,
            SendState::Queued | SendState::AwaitAnswer(_) => false,
        };
        let index = self.sending.iter().position(ready)?;
        self.transmit_part(index, now)
    }

    /// The next frame of a message of more than 8 bytes.
    fn transmit_part(&mut self, index: usize, now: Duration) -> Option<Frame> {
        let interval = self.config.broadcast_interval;
        let session = &mut self.sending[index];
        let (id, packets) = (session.id, session.packets);
        let destination = session.message.destination;
        let after = |interval| now.saturating_add(interval);
        self.last = Last::Message(id);
        let (pgn, data) = if let SendState::Data { next, last, .. } = session.state {
            session.complete |= next == packets;
            let data = transport::packet(&session.message.data, next);
            if next < last {
                let due = if destination.is_none() {
                    after(interval)
                } else {
                    now
                };
                session.state = SendState::Data {
                    next: next + 1,
                    last,
                    due,
                };
            } else if destination.is_none() {
                self.finish_send(index, Event::Sent(id));
            } else {
                session.state = SendState::AwaitAnswer(after(ANSWER));
            }
            (Pgn::TRANSPORT_DATA, data)
        } else {
            // `send` checked that it is at most 1785.
            let len = u16::try_from(session.message.data.len()).unwrap_or(u16::MAX);
            let control = if destination.is_none() {
                session.state = SendState::Data {
                    next: 1,
                    last: packets,
                    due: after(interval),
                };
                Control::Broadcast { len, packets }
            } else {
                session.state = SendState::AwaitAnswer(after(ANSWER));
                Control::RequestToSend {
                    len,
                    packets,
                    limit: 0xFF,
                }
            };
            let pgn = session.message.pgn;
            (Pgn::TRANSPORT_CONTROL, control.encode(pgn))
        };
        let id = J1939Id::new(TRANSPORT_PRIORITY, pgn, self.address, destination).ok()?;
        frame(id, &data)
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
                self.start_queued();
                Some(id)
            }
            Last::Other => None,
        }
    }

    /// Takes a received frame. Those that aren't J1939, or for other nodes, are ignored.
    pub fn on_frame(&mut self, frame: &Frame, now: Duration) {
        let Frame::Data(frame) = frame else {
            return;
        };
        let Some(id) = J1939Id::from_id(frame.id()) else {
            return;
        };
        let data = frame.data();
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
        let message = J1939Message {
            pgn: id.pgn(),
            priority: id.priority(),
            source: id.source(),
            destination: id.destination(),
            data: data.to_vec(),
        };
        if message.requested() == Some(Pgn::ADDRESS_CLAIMED) {
            match self.claim {
                Claim::Waiting(_) | Claim::Claimed => self.announce = Some(now),
                Claim::Failed => self.announce = Some(self.after_random_delay(now)),
                Claim::Off => {}
            }
        } else if id.destination().is_some() && self.claim != Claim::Claimed {
            // It isn't ours yet, so this is for the node that had it before.
        } else if id.pgn() == Pgn::TRANSPORT_CONTROL {
            if let Some((control, pgn)) = Control::decode(data) {
                self.on_control(id, control, pgn, now);
            }
        } else if id.pgn() == Pgn::TRANSPORT_DATA {
            self.on_data(id, data, now);
        } else {
            self.events.push_back(Event::Received(message));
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
            SendState::Announce => Some(Duration::ZERO),
            SendState::AwaitAnswer(time) | SendState::Data { due: time, .. } => Some(time),
        });
        let receiving = self.receiving.iter().map(|r| r.deadline);
        let claims = [self.announce, claim].into_iter().flatten();
        claims.chain(sending).chain(receiving).min()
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
        let single = self.outbox.drain(..).filter_map(|(_, id)| id);
        self.events.extend(single.map(lost));
        self.events
            .extend(self.sending.drain(..).map(|s| lost(s.id)));
        let events = &mut self.events;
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

    // Transport protocol

    fn control(&mut self, destination: u8, control: Control, pgn: Pgn) {
        let id = J1939Id::new(
            TRANSPORT_PRIORITY,
            Pgn::TRANSPORT_CONTROL,
            self.address,
            Some(destination),
        );
        let frame = id.ok().and_then(|id| frame(id, &control.encode(pgn)));
        self.outbox.extend(frame.map(|f| (f, None)));
    }

    fn on_control(&mut self, id: J1939Id, control: Control, pgn: Pgn, now: Duration) {
        let source = id.source();
        let broadcast = id.destination().is_none();
        if !broadcast && source > MAX_ADDRESS {
            return; // there is nobody to answer
        }
        match control {
            Control::Broadcast { len, packets } if broadcast => {
                if is_consistent(len, packets) {
                    self.interrupt_reception(source, None);
                    self.start_reception(id, pgn, len.into(), packets, now);
                }
            }
            Control::RequestToSend {
                len,
                packets,
                limit,
            } if !broadcast => {
                if !is_consistent(len, packets) {
                    let too_long = usize::from(len) > MAX_LEN;
                    let reason = if too_long {
                        AbortReason::TOO_LONG
                    } else {
                        AbortReason::OTHER
                    };
                    self.control(source, Control::Abort(reason), pgn);
                    return;
                }
                let current = self.incoming(source, id.destination());
                if current.is_some_and(|i| self.receiving[i].message.pgn != pgn) {
                    self.control(source, Control::Abort(AbortReason::BUSY), pgn);
                    return;
                }
                self.interrupt_reception(source, id.destination());
                // 0 makes no sense, so take it for no limit.
                let limit = if limit == 0 { 0xFF } else { limit };
                self.start_reception(id, pgn, len.into(), limit, now);
                self.ask_for_block(self.receiving.len() - 1, now);
            }
            Control::ClearToSend { packets, next } if !broadcast => {
                if let Some(index) = self.outgoing(source, pgn) {
                    self.on_clear_to_send(index, packets, next, now);
                }
            }
            Control::EndOfMessage { .. } if !broadcast => {
                if let Some(index) = self.outgoing(source, pgn) {
                    if self.sending[index].complete {
                        let id = self.sending[index].id;
                        self.finish_send(index, Event::Sent(id));
                    }
                }
            }
            Control::Abort(reason) if !broadcast => {
                // Either side can give up, and the frame doesn't say which one did.
                let error = J1939Error::Aborted(reason);
                if let Some(index) = self.outgoing(source, pgn) {
                    let id = self.sending[index].id;
                    self.finish_send(index, Event::SendFailed(id, error));
                }
                let incoming = self.incoming(source, id.destination());
                if let Some(index) = incoming.filter(|&i| self.receiving[i].message.pgn == pgn) {
                    self.fail_reception(index, error);
                }
            }
            _ => {}
        }
    }

    /// The message being sent to a node, if it is the one an answer is about.
    fn outgoing(&self, to: u8, pgn: Pgn) -> Option<usize> {
        self.sending.iter().position(|s| {
            s.message.destination == Some(to)
                && s.message.pgn == pgn
                && !matches!(s.state, SendState::Queued | SendState::Announce)
        })
    }

    fn on_clear_to_send(&mut self, index: usize, packets: u8, next: u8, now: Duration) {
        let session = &mut self.sending[index];
        if matches!(session.state, SendState::Data { .. }) {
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
        session.state = SendState::Data {
            next,
            last: next.saturating_add(packets - 1).min(session.packets),
            due: now,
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
            self.control(destination, Control::Abort(reason), pgn);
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
    fn incoming(&self, source: u8, destination: Option<u8>) -> Option<usize> {
        let key = (source, destination);
        self.receiving
            .iter()
            .position(|r| (r.message.source, r.message.destination) == key)
    }

    fn start_reception(&mut self, id: J1939Id, pgn: Pgn, len: usize, limit: u8, now: Duration) {
        self.receiving.push(Incoming {
            message: J1939Message {
                pgn,
                priority: id.priority(),
                source: id.source(),
                destination: id.destination(),
                data: Vec::with_capacity(len),
            },
            len,
            block_end: transport::packet_count(len).into(),
            limit,
            retries: 0,
            deadline: now.saturating_add(NEXT_PACKET),
        });
    }

    /// Asks for the next packets of a message to this node.
    #[allow(clippy::cast_possible_truncation)] // packet numbers are at most 255
    fn ask_for_block(&mut self, index: usize, now: Duration) {
        let session = &mut self.receiving[index];
        let next = session.next();
        let left = usize::from(transport::packet_count(session.len)) + 1 - next;
        let most = session.limit.min(self.config.packets_per_block);
        let packets = left.min(most.into());
        session.block_end = next + packets - 1;
        session.deadline = now.saturating_add(ANSWER);
        let (source, pgn) = (session.message.source, session.message.pgn);
        let control = Control::ClearToSend {
            packets: packets as u8,
            next: next as u8,
        };
        self.control(source, control, pgn);
    }

    fn on_data(&mut self, id: J1939Id, data: &[u8], now: Duration) {
        let Some(index) = self.incoming(id.source(), id.destination()) else {
            return;
        };
        let session = &mut self.receiving[index];
        let broadcast = session.message.destination.is_none();
        let Some((&number, data)) = data.split_first() else {
            return;
        };
        let (number, next) = (usize::from(number), session.next());
        let wanted = (session.len - session.message.data.len()).min(PACKET_LEN);
        if number < next || number > session.block_end || data.len() < wanted {
            return;
        }
        session.deadline = now.saturating_add(NEXT_PACKET);
        if number > next {
            if broadcast {
                self.fail_reception(index, J1939Error::Lost);
            } else if number == session.block_end {
                // Asking earlier would interrupt the sender, which isn't allowed.
                if session.retries < MAX_RETRIES {
                    session.retries += 1;
                    self.ask_for_block(index, now);
                } else {
                    let reason = AbortReason::TOO_MANY_REQUESTS;
                    self.abort_reception(index, reason, J1939Error::Lost);
                }
            }
            return;
        }
        session.message.data.extend(&data[..wanted]);
        session.retries = 0;
        if session.message.data.len() == session.len {
            let message = self.receiving.remove(index).message;
            if !broadcast {
                let len = message.data.len();
                let control = Control::EndOfMessage {
                    len: u16::try_from(len).unwrap_or(u16::MAX),
                    packets: transport::packet_count(len),
                };
                self.control(message.source, control, message.pgn);
            }
            self.events.push_back(Event::Received(message));
        } else if number == session.block_end {
            self.ask_for_block(index, now);
        }
    }

    fn interrupt_reception(&mut self, source: u8, destination: Option<u8>) {
        if let Some(index) = self.incoming(source, destination) {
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
        let message = &self.receiving[index].message;
        let (source, pgn) = (message.source, message.pgn);
        if message.destination.is_some() {
            self.control(source, Control::Abort(reason), pgn);
        }
        self.fail_reception(index, error);
    }
}

fn is_consistent(len: u16, packets: u8) -> bool {
    let len = usize::from(len);
    (9..=MAX_LEN).contains(&len) && transport::packet_count(len) == packets
}

/// `None` never happens: the data has at most 8 bytes.
fn frame(id: J1939Id, data: &[u8]) -> Option<Frame> {
    DataFrame::new(id.to_id(), data).ok().map(Into::into)
}
