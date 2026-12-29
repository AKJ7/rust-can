//! [`Node`]: a device, without a bus or a clock.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::time::Duration;

use canbus_core::{Frame, Id};

use crate::id::{
    self, COB_BIT_30, COB_INVALID, EMERGENCY, HEARTBEAT, LSS_REQUEST, LSS_RESPONSE, frame,
    from_cob, standard,
};
use crate::lss::{LssSlave, SlaveAction};
use crate::objects::{Change, Objects};
use crate::pdo::{self, Mapping};
use crate::sdo::server::{Server, Target as _};
use crate::{
    CanOpenError, Data, Emergency, Identity, NmtCommand, NmtState, NodeId, ObjectDictionary,
    ObjectHandler, SavedParameters, SdoChannel, TimeOfDay, error_code,
};

/// The settings of a [`Node`] that aren't objects.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct NodeConfig {
    /// Whether to become operational without being told to by a master.
    pub start_operational: bool,
    /// How long to wait for the client in an SDO transfer: 1 s by default.
    pub sdo_timeout: Duration,
    /// The longest value that can be written over the bus to an object without a fixed
    /// length: 1 MiB by default.
    pub max_object_len: usize,
    /// The bitrates that an LSS master may choose from. None by default, as the program has
    /// to change it then; see [`NodeEvent::LssBitrate`].
    pub lss_bitrates: Vec<u32>,
}

impl Default for NodeConfig {
    fn default() -> Self {
        Self {
            start_operational: false,
            sdo_timeout: Duration::from_secs(1),
            max_object_len: 1 << 20,
            lss_bitrates: Vec::new(),
        }
    }
}

impl NodeConfig {
    /// With [`NodeConfig::start_operational`].
    #[must_use]
    pub fn with_start_operational(mut self, start_operational: bool) -> Self {
        self.start_operational = start_operational;
        self
    }

    /// With [`NodeConfig::sdo_timeout`].
    #[must_use]
    pub fn with_sdo_timeout(mut self, sdo_timeout: Duration) -> Self {
        self.sdo_timeout = sdo_timeout;
        self
    }

    /// With [`NodeConfig::max_object_len`].
    #[must_use]
    pub fn with_max_object_len(mut self, max_object_len: usize) -> Self {
        self.max_object_len = max_object_len;
        self
    }

    /// With [`NodeConfig::lss_bitrates`].
    #[must_use]
    pub fn with_lss_bitrates(mut self, lss_bitrates: Vec<u32>) -> Self {
        self.lss_bitrates = lss_bitrates;
        self
    }
}

/// What happened on a [`Node`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum NodeEvent {
    /// The node is in another state now.
    StateChanged(NmtState),
    /// The node started over, after [`Node::new`] or because a master said so. The objects
    /// for communication have their initial or saved values.
    Reset {
        /// Whether the device's own objects have, too.
        application: bool,
    },
    /// An object was written over the bus, but not by a PDO.
    Written {
        /// Its index.
        index: u16,
        /// Its sub-index.
        subindex: u8,
    },
    /// A PDO came in and its objects have their new values.
    PdoReceived(u16),
    /// A PDO didn't come in time, as its event timer says.
    PdoTimeout(u16),
    /// SYNC was received or sent, with this counter value if there is one.
    Sync(Option<u8>),
    /// The time was received, if object 1012 says to.
    Time(TimeOfDay),
    /// Another node's heartbeat, as in object 1016, didn't come in time.
    HeartbeatLost(NodeId),
    /// It is back.
    HeartbeatBack(NodeId),
    /// The master doesn't guard this node any more.
    GuardingLost,
    /// A master wants [`Node::saved`] to be kept, or some of it forgotten, for the next
    /// [`Node::restore`].
    Save,
    /// An LSS master wants the node-ID and the bitrate to be kept. The node-ID is `None`
    /// if the node is to have none.
    LssStore(Option<NodeId>),
    /// An LSS master chose a bitrate, to be used after [`NodeEvent::LssActivate`] or the next
    /// start.
    LssBitrate(u32),
    /// Switch to the new bitrate: stop sending after this time, and start again with the
    /// new bitrate after the same time again.
    LssActivate(Duration),
}

/// A device: everything of CiA 301 and the slave's side of LSS, by the values of its
/// objects. For example, it sends heartbeats if object 1017 says so.
///
/// It does nothing by itself. Its user passes in received frames and the time, which counts
/// from any fixed moment, and in a loop:
///
/// 1. sends the frames that [`Node::poll_transmit`] returns, until there are none;
/// 2. handles what [`Node::poll_event`] returns, until there is nothing;
/// 3. waits for a frame, for [`Node::on_frame`], but only until [`Node::next_wakeup`], and
///    then calls [`Node::on_timeout`].
///
/// [`Network`](crate::Network) does all that.
#[derive(Debug)]
pub struct Node {
    id: Option<NodeId>,
    /// The one after the next reset.
    pending_id: Option<NodeId>,
    config: NodeConfig,
    objects: Objects,
    state: NmtState,
    /// Whether to start over at the next opportunity, with all objects or without.
    reset: Option<bool>,
    outbox: VecDeque<Frame>,
    events: VecDeque<NodeEvent>,
    servers: Vec<Server>,
    transmit_pdos: Vec<TransmitPdo>,
    receive_pdos: Vec<ReceivePdo>,
    sync: Sync,
    /// When the next heartbeat is due.
    heartbeat: Option<Duration>,
    consumers: Vec<Consumer>,
    guard: Guard,
    /// Errors that are still there, with their bits of the error register.
    errors: Vec<(u16, u8)>,
    emergencies: VecDeque<Emergency>,
    /// When the next emergency may be sent.
    emergency_due: Duration,
    lss: LssSlave,
}

#[derive(Debug)]
struct TransmitPdo {
    number: u16,
    id: Id,
    transmission_type: u8,
    inhibit: Duration,
    event_time: Duration,
    sync_start: u8,
    mapping: Vec<Mapping>,
    multiplexed: bool,
    remote_allowed: bool,
    /// Something changed that has to be sent.
    pending: bool,
    not_before: Duration,
    event_due: Option<Duration>,
    /// SYNCs since the last time. `None` until the one to start with.
    syncs: Option<u8>,
    /// The data at the last SYNC, for remote frames.
    sampled: Option<Vec<u8>>,
}

impl TransmitPdo {
    fn is_event_driven(&self) -> bool {
        self.transmission_type >= 254
    }
}

#[derive(Debug)]
struct ReceivePdo {
    number: u16,
    id: Id,
    transmission_type: u8,
    timeout: Duration,
    mapping: Vec<Mapping>,
    /// 254 and 255 are for multiplexed ones.
    mapped: u8,
    /// Received, but only taking effect with the next SYNC.
    waiting: Option<Vec<u8>>,
    deadline: Option<Duration>,
}

#[derive(Debug, Default)]
struct Sync {
    id: Option<Id>,
    /// How often this node sends it.
    period: Option<Duration>,
    due: Duration,
    /// The highest counter value. Without one, there is no counter.
    overflow: u8,
    counter: u8,
}

#[derive(Debug)]
struct Consumer {
    node: NodeId,
    timeout: Duration,
    /// Watched from its first heartbeat on.
    deadline: Option<Duration>,
    lost: bool,
}

#[derive(Debug, Default)]
struct Guard {
    toggle: bool,
    /// Guarded from the master's first remote frame on.
    deadline: Option<Duration>,
}

fn millis(value: u32) -> Duration {
    Duration::from_millis(value.into())
}

/// In units of 100 µs.
fn inhibit(value: u32) -> Duration {
    Duration::from_micros(u64::from(value) * 100)
}

impl Node {
    /// A device, which starts with the values in the object dictionary. Without a node-ID,
    /// it does nothing until an LSS master gives it one.
    ///
    /// # Errors
    ///
    /// [`CanOpenError::InvalidConfig`] if the object dictionary has no device type (1000),
    /// error register (1001) or identity (1018), which every device must have.
    pub fn new(
        id: Option<NodeId>,
        dictionary: ObjectDictionary,
        config: NodeConfig,
    ) -> Result<Self, CanOpenError> {
        if [0x1000, 0x1001, 0x1018]
            .iter()
            .any(|&index| dictionary.object(index).is_none())
        {
            let why = "a device needs the objects 1000, 1001 and 1018";
            return Err(CanOpenError::InvalidConfig(why));
        }
        let mut objects = Objects::new(dictionary);
        objects.reset(id, true);
        Ok(Self {
            id,
            pending_id: id,
            config,
            objects,
            state: NmtState::Initialising,
            reset: Some(true),
            outbox: VecDeque::new(),
            events: VecDeque::new(),
            servers: Vec::new(),
            transmit_pdos: Vec::new(),
            receive_pdos: Vec::new(),
            sync: Sync::default(),
            heartbeat: None,
            consumers: Vec::new(),
            guard: Guard::default(),
            errors: Vec::new(),
            emergencies: VecDeque::new(),
            emergency_due: Duration::ZERO,
            lss: LssSlave::default(),
        })
    }

    /// With something to do when objects are accessed over the bus.
    #[must_use]
    pub fn with_handler(mut self, handler: impl ObjectHandler + 'static) -> Self {
        self.objects.handler = Some(Box::new(handler));
        self
    }

    /// With the values that were stored when the device ran before; see [`Node::saved`].
    #[must_use]
    pub fn restore(mut self, saved: SavedParameters) -> Self {
        self.objects.saved = saved;
        self.objects.reset(self.id, true);
        self
    }

    /// The values to keep when the device is switched off, after [`NodeEvent::Save`].
    pub fn saved(&self) -> &SavedParameters {
        &self.objects.saved
    }

    /// The node-ID, if it has one.
    pub fn id(&self) -> Option<NodeId> {
        self.id
    }

    /// The NMT state.
    pub fn state(&self) -> NmtState {
        self.state
    }

    /// The objects with their present values.
    pub fn objects(&self) -> &ObjectDictionary {
        &self.objects.live
    }

    /// The value of an object, or `None` if there is none or it has another type.
    pub fn get<T: Data>(&self, index: u16, subindex: u8) -> Option<T> {
        self.objects.live.value(index, subindex)
    }

    /// Changes the value of an object. PDOs of the types 254 and 255 that have it are sent
    /// if the value is a new one, and those of type 0 with the next SYNC.
    ///
    /// # Errors
    ///
    /// [`CanOpenError::NoSuchObject`], or [`CanOpenError::WrongType`] if the length is not
    /// the object's.
    pub fn set(&mut self, index: u16, subindex: u8, value: &impl Data) -> Result<(), CanOpenError> {
        self.objects.set(index, subindex, value)
    }

    /// Sends a PDO even if nothing changed: at once, or for type 0 with the next SYNC.
    ///
    /// # Errors
    ///
    /// [`CanOpenError::NoSuchPdo`] if it is not in use.
    pub fn trigger_pdo(&mut self, number: u16) -> Result<(), CanOpenError> {
        let mut pdos = self.transmit_pdos.iter_mut();
        let pdo = pdos.find(|p| p.number == number && !p.multiplexed);
        pdo.ok_or(CanOpenError::NoSuchPdo(number))?.pending = true;
        Ok(())
    }

    /// Sends one object in a multiplexed PDO: one whose mapping has 255 or 254 entries.
    ///
    /// With 255, it goes to the object with this index and sub-index of the node `to`, or of
    /// every node with `None`. With 254, `to` is ignored, and the receivers' object
    /// dispatching lists (1FD0 and up) say which object of theirs it goes to.
    ///
    /// # Errors
    ///
    /// - [`CanOpenError::NoSuchPdo`] if this is not such a PDO.
    /// - [`CanOpenError::NoSuchObject`] and [`CanOpenError::WrongType`] if there is no such
    ///   object, or it has more than 4 bytes.
    /// - [`CanOpenError::WrongState`] if the node isn't operational.
    pub fn send_multiplexed_pdo(
        &mut self,
        number: u16,
        to: Option<NodeId>,
        index: u16,
        subindex: u8,
    ) -> Result<(), CanOpenError> {
        let mut pdos = self.transmit_pdos.iter();
        let pdo = pdos.find(|p| p.number == number && p.multiplexed);
        let pdo = pdo.ok_or(CanOpenError::NoSuchPdo(number))?;
        let (NmtState::Operational, Some(own)) = (self.state, self.id) else {
            return Err(CanOpenError::WrongState);
        };
        let entry = self.objects.live.get(index, subindex);
        let entry = entry.ok_or(CanOpenError::NoSuchObject { index, subindex })?;
        let mut data = [0; 8];
        let source = self.objects.number(0x1A00 + number - 1, 0) == Some(254);
        data[0] = if source {
            own.as_raw()
        } else {
            0x80 | to.map_or(0, NodeId::as_raw)
        };
        data[1..3].copy_from_slice(&index.to_le_bytes());
        data[3] = subindex;
        let value = data[4..].get_mut(..entry.value.len());
        let value = value.ok_or(CanOpenError::WrongType { index, subindex })?;
        value.copy_from_slice(&entry.value);
        self.outbox.extend(frame(pdo.id, &data));
        Ok(())
    }

    /// Reports an error: sets bits of the error register, adds the code to the history
    /// (1003), and sends an emergency message. Does nothing if the error is there already.
    pub fn raise_error(&mut self, code: u16, register: u8, data: [u8; 5]) {
        if self.errors.iter().any(|(c, _)| *c == code) {
            return;
        }
        // The lowest bit stands for any error.
        self.errors.push((code, register | 1));
        let register = self.update_error_register();
        self.record_error(code, data);
        self.emergencies.push_back(Emergency {
            code,
            register,
            data,
        });
    }

    /// Reports that an error is gone. Does nothing if it wasn't there.
    pub fn clear_error(&mut self, code: u16) {
        let before = self.errors.len();
        self.errors.retain(|(c, _)| *c != code);
        if self.errors.len() == before {
            return;
        }
        let register = self.update_error_register();
        // Which one is gone, for those who want to know.
        let [low, high] = code.to_le_bytes();
        let data = if register == 0 {
            [0; 5]
        } else {
            [low, high, 0, 0, 0]
        };
        self.emergencies.push_back(Emergency {
            code: error_code::NO_ERROR,
            register,
            data,
        });
    }

    /// The codes of the errors that are still there.
    pub fn errors(&self) -> impl Iterator<Item = u16> + '_ {
        self.errors.iter().map(|(code, _)| *code)
    }

    fn update_error_register(&mut self) -> u8 {
        let register = self.errors.iter().fold(0, |all, (_, bits)| all | bits);
        let _ = self.objects.set(0x1001, 0, &register);
        register
    }

    /// Puts an error in front of the history.
    #[allow(clippy::cast_possible_truncation)] // there are at most 254 entries
    fn record_error(&mut self, code: u16, data: [u8; 5]) {
        let Some(object) = self.objects.live.object(0x1003) else {
            return;
        };
        let room = object.entries.len().saturating_sub(1) as u8;
        let count = self.get::<u8>(0x1003, 0).unwrap_or(0);
        let count = count.saturating_add(1).min(room);
        for sub in (2..=count).rev() {
            let older = self.get::<u32>(0x1003, sub - 1).unwrap_or(0);
            let _ = self.objects.set(0x1003, sub, &older);
        }
        let entry = u32::from(code) | u32::from(data[0]) << 16 | u32::from(data[1]) << 24;
        let _ = self.objects.set(0x1003, 1, &entry);
        let _ = self.objects.set(0x1003, 0, &count);
    }

    /// Sends the time, if object 1012 says that this node does.
    ///
    /// # Errors
    ///
    /// [`CanOpenError::WrongState`] if it doesn't, or not in this state.
    pub fn send_time(&mut self, time: TimeOfDay) -> Result<(), CanOpenError> {
        let cob = self.objects.number(0x1012, 0).unwrap_or(0);
        if cob & COB_BIT_30 == 0 || !self.is_communicating() {
            return Err(CanOpenError::WrongState);
        }
        self.outbox.extend(frame(from_cob(cob), &time.to_bytes()));
        Ok(())
    }

    /// Changes the state as if a master had said so, for devices without one.
    pub fn command(&mut self, command: NmtCommand) {
        let state = match command {
            NmtCommand::Start => NmtState::Operational,
            NmtCommand::Stop => NmtState::Stopped,
            NmtCommand::EnterPreOperational => NmtState::PreOperational,
            NmtCommand::ResetNode | NmtCommand::ResetCommunication => {
                let all = command == NmtCommand::ResetNode || self.reset == Some(true);
                self.reset = Some(all);
                return;
            }
        };
        if self.id.is_some() && self.state != NmtState::Initialising {
            self.enter(state);
        }
    }

    /// The next thing that happened.
    pub fn poll_event(&mut self) -> Option<NodeEvent> {
        self.events.pop_front()
    }

    /// The next frame to send now, if there is one.
    pub fn poll_transmit(&mut self, now: Duration) -> Option<Frame> {
        if let Some(all) = self.reset.take() {
            self.start(all, now);
        }
        self.handle_changes(now);
        if let Some(frame) = self.outbox.pop_front() {
            return Some(frame);
        }
        if self.is_communicating() {
            if self.sync.period.is_some() && self.sync.due <= now {
                return self.produce_sync(now);
            }
            if let Some(frame) = self.transmit_emergency(now) {
                return Some(frame);
            }
        }
        if self.state == NmtState::Operational {
            if let Some(frame) = self.transmit_pdo(now) {
                return Some(frame);
            }
        }
        if self.heartbeat.is_some_and(|due| due <= now) {
            let period = millis(self.objects.number(0x1017, 0).unwrap_or(0));
            self.heartbeat = Some(now.saturating_add(period));
            let id = self.id?.service(HEARTBEAT);
            return frame(id, &[self.state.as_raw()]);
        }
        self.servers.iter_mut().find_map(|server| {
            let data = server.poll_transmit(now)?;
            frame(server.channel.response, &data)
        })
    }

    /// Takes a received frame. Those that aren't for this node are ignored.
    pub fn on_frame(&mut self, received: &Frame, now: Duration) {
        if self.reset.is_some() {
            return; // still starting
        }
        self.handle_changes(now);
        match received {
            Frame::Data(f) => self.on_data(f.id(), f.data(), now),
            Frame::Remote(f) => self.on_remote(f.id(), now),
            _ => {}
        }
        self.handle_changes(now);
    }

    fn on_data(&mut self, id: Id, data: &[u8], now: Duration) {
        if id == standard(LSS_REQUEST) {
            if let Ok(data) = data.try_into() {
                self.on_lss(data);
            }
            return;
        }
        let Some(own) = self.id else {
            return;
        };
        if id == standard(id::NMT) {
            if let &[command, node] = data {
                if let (Some(command), true) = (
                    NmtCommand::from_raw(command),
                    node == 0 || node == own.as_raw(),
                ) {
                    self.command(command);
                }
            }
            return;
        }
        if let Some(node) = NodeId::from_service(id, HEARTBEAT) {
            self.on_heartbeat(node, now);
            return;
        }
        if !self.is_communicating() {
            return;
        }
        if self.sync.id == Some(id) {
            self.on_sync(data.first().copied(), now);
            return;
        }
        let time = self.objects.number(0x1012, 0).unwrap_or(0);
        if time & COB_INVALID != 0 && id == from_cob(time) {
            let time = TimeOfDay::from_bytes(data);
            self.events.extend(time.map(NodeEvent::Time));
            return;
        }
        if self.state == NmtState::Operational {
            // Several may take their objects from the same frame.
            let mut found = false;
            for index in 0..self.receive_pdos.len() {
                if self.receive_pdos[index].id == id {
                    self.on_pdo(index, data, now);
                    found = true;
                }
            }
            if found {
                return;
            }
        }
        if let Ok(data) = data.try_into() {
            let mut servers = self.servers.iter_mut();
            if let Some(server) = servers.find(|s| s.channel.request == id) {
                server.on_frame(data, &mut self.objects, now);
            }
        }
    }

    fn on_remote(&mut self, id: Id, now: Duration) {
        let Some(own) = self.id else {
            return;
        };
        if id == own.service(HEARTBEAT) {
            // Nodes have either heartbeats or guarding.
            if self.heartbeat.is_none() {
                let toggle = u8::from(self.guard.toggle) << 7;
                self.outbox
                    .extend(frame(id, &[toggle | self.state.as_raw()]));
                self.guard.toggle = !self.guard.toggle;
                let guard_time = self.objects.number(0x100C, 0).unwrap_or(0);
                let factor = self.objects.number(0x100D, 0).unwrap_or(0);
                let life_time = millis(guard_time) * factor;
                self.guard.deadline = (!life_time.is_zero()).then(|| now + life_time);
            }
            return;
        }
        if self.state != NmtState::Operational {
            return;
        }
        let mut pdos = self.transmit_pdos.iter();
        let index = pdos.position(|p| p.id == id && p.remote_allowed && !p.multiplexed);
        if let Some(index) = index {
            let pdo = &self.transmit_pdos[index];
            let data = match pdo.transmission_type {
                // Only what was there at the last SYNC.
                0..=252 => pdo.sampled.clone(),
                _ => Some(self.pack(index)),
            };
            if let Some(data) = data {
                self.outbox.extend(frame(id, &data));
            }
        }
    }

    /// When to call [`Node::poll_transmit`] and [`Node::on_timeout`] again, unless a frame
    /// comes first. `None` if only a frame or a call can change anything.
    pub fn next_wakeup(&self) -> Option<Duration> {
        if self.reset.is_some() || !self.objects.changes.is_empty() || !self.outbox.is_empty() {
            return Some(Duration::ZERO);
        }
        let communicating = self.is_communicating();
        let sync = self.sync.period.map(|_| self.sync.due);
        let emergency = (!self.emergencies.is_empty()).then_some(self.emergency_due);
        let services = [sync, emergency].into_iter().flatten();
        let services = services.filter(move |_| communicating);
        let operational = self.state == NmtState::Operational;
        let transmit = self.transmit_pdos.iter().filter_map(|pdo| {
            if !pdo.is_event_driven() || pdo.multiplexed {
                return None;
            }
            let event = pdo.event_due.map(|due| due.max(pdo.not_before));
            let pending = pdo.pending.then_some(pdo.not_before);
            [event, pending].into_iter().flatten().min()
        });
        let receive = self.receive_pdos.iter().filter_map(|pdo| pdo.deadline);
        let pdos = transmit.chain(receive).filter(move |_| operational);
        let watched = self.consumers.iter().filter_map(|c| c.deadline);
        let servers = self.servers.iter().filter_map(Server::next_wakeup);
        services
            .chain(pdos)
            .chain(watched)
            .chain(servers)
            .chain(self.heartbeat)
            .chain(self.guard.deadline)
            .min()
    }

    /// Notices what didn't come in time.
    pub fn on_timeout(&mut self, now: Duration) {
        for server in &mut self.servers {
            server.on_timeout(now);
        }
        let late = |deadline: &mut Option<Duration>| {
            deadline.is_some_and(|d| d <= now) && deadline.take().is_some()
        };
        let mut lost = false;
        for consumer in &mut self.consumers {
            if late(&mut consumer.deadline) {
                consumer.lost = true;
                lost = true;
                let event = NodeEvent::HeartbeatLost(consumer.node);
                self.events.push_back(event);
            }
        }
        if late(&mut self.guard.deadline) {
            lost = true;
            self.events.push_back(NodeEvent::GuardingLost);
        }
        if self.state == NmtState::Operational {
            let mut missed = false;
            for pdo in &mut self.receive_pdos {
                if late(&mut pdo.deadline) {
                    missed = true;
                    self.events.push_back(NodeEvent::PdoTimeout(pdo.number));
                }
            }
            if missed {
                self.raise_error(error_code::RPDO_TIMEOUT, 0x10, [0; 5]);
            }
        }
        if lost {
            self.raise_error(error_code::HEARTBEAT, 0x10, [0; 5]);
            self.on_communication_error();
        }
    }

    /// What object 1029 says to do.
    fn on_communication_error(&mut self) {
        match self.objects.number(0x1029, 1).unwrap_or(0) {
            0 if self.state == NmtState::Operational => self.enter(NmtState::PreOperational),
            2 if self.is_communicating() => self.enter(NmtState::Stopped),
            _ => {}
        }
    }

    // States

    /// Whether SDOs, SYNC, TIME and emergencies are allowed.
    fn is_communicating(&self) -> bool {
        matches!(self.state, NmtState::PreOperational | NmtState::Operational)
    }

    fn start(&mut self, all: bool, now: Duration) {
        self.id = self.pending_id;
        self.objects.reset(self.id, all);
        self.objects.changes.clear();
        self.outbox.clear();
        self.emergencies.clear();
        self.emergency_due = now;
        self.guard = Guard::default();
        self.state = NmtState::Initialising;
        self.events.push_back(NodeEvent::Reset { application: all });
        if all {
            self.errors.clear();
        }
        self.update_error_register();
        let Some(id) = self.id else {
            self.servers.clear();
            self.transmit_pdos.clear();
            self.receive_pdos.clear();
            self.consumers.clear();
            self.sync = Sync::default();
            self.heartbeat = None;
            return;
        };
        self.setup_servers(id);
        self.setup_sync(now);
        self.setup_heartbeat(now);
        self.setup_consumers();
        self.transmit_pdos = self.pdo_numbers(0x1800, |n| self.read_transmit_pdo(n, now));
        self.receive_pdos = self.pdo_numbers(0x1400, |n| self.read_receive_pdo(n));
        self.outbox.extend(frame(id.service(HEARTBEAT), &[0]));
        self.enter(NmtState::PreOperational);
        if self.config.start_operational {
            self.enter(NmtState::Operational);
        }
    }

    fn enter(&mut self, state: NmtState) {
        if self.state == state {
            return;
        }
        self.state = state;
        self.events.push_back(NodeEvent::StateChanged(state));
        if state == NmtState::Operational {
            for pdo in &mut self.transmit_pdos {
                // The others can't know the values yet.
                pdo.pending = pdo.is_event_driven() || pdo.transmission_type == 0;
                pdo.syncs = None;
                pdo.sampled = None;
            }
        }
        if state == NmtState::Stopped {
            self.servers.iter_mut().for_each(Server::reset);
        }
        for pdo in &mut self.receive_pdos {
            pdo.waiting = None;
            pdo.deadline = None;
        }
    }

    // Objects that configure the communication

    fn handle_changes(&mut self, now: Duration) {
        for change in core::mem::take(&mut self.objects.changes) {
            let Change::Written {
                object: (index, subindex),
                remote,
                changed,
            } = change
            else {
                self.events.push_back(NodeEvent::Save);
                continue;
            };
            if remote {
                self.events
                    .push_back(NodeEvent::Written { index, subindex });
            }
            if changed {
                self.trigger(index, subindex);
            }
            let Some(id) = self.id else {
                continue;
            };
            match index {
                0x1005 | 0x1006 | 0x1019 => self.setup_sync(now),
                0x1016 => self.setup_consumers(),
                0x1017 => self.setup_heartbeat(now),
                0x1200..=0x127F if changed => self.setup_servers(id),
                0x1400..=0x17FF => {
                    let number = (index & 0x1FF) + 1;
                    self.receive_pdos.retain(|p| p.number != number);
                    let pdo = self.read_receive_pdo(number);
                    self.receive_pdos.extend(pdo);
                }
                0x1800..=0x1BFF => {
                    let number = (index & 0x1FF) + 1;
                    self.transmit_pdos.retain(|p| p.number != number);
                    let pdo = self.read_transmit_pdo(number, now);
                    self.transmit_pdos.extend(pdo);
                    // Lower ones go first.
                    self.transmit_pdos.sort_by_key(|p| p.number);
                }
                _ => {}
            }
        }
    }

    /// Marks the PDOs that have an object.
    fn trigger(&mut self, index: u16, subindex: u8) {
        for pdo in &mut self.transmit_pdos {
            let mut mapping = pdo.mapping.iter();
            if mapping.any(|m| (m.index, m.subindex) == (index, subindex)) {
                pdo.pending = true;
            }
        }
    }

    fn setup_servers(&mut self, id: NodeId) {
        let new =
            |channel| Server::new(channel, self.config.sdo_timeout, self.config.max_object_len);
        let mut servers = Vec::new();
        for (index, _) in self.objects.live.objects() {
            if !(0x1200..=0x127F).contains(&index) {
                continue;
            }
            let identifier = |sub| {
                let cob = self.objects.number(index, sub)?;
                (cob & COB_INVALID == 0).then(|| from_cob(cob))
            };
            if let (Some(request), Some(response)) = (identifier(1), identifier(2)) {
                servers.push(new(SdoChannel { request, response }));
            }
        }
        // The first is always there, whether it is an object or not.
        let first = SdoChannel::from(id);
        if servers.iter().all(|s| s.channel != first) {
            servers.push(new(first));
        }
        // A transfer that is under way goes on.
        for server in &mut servers {
            let mut old = self.servers.iter();
            if let Some(index) = old.position(|s| s.channel == server.channel) {
                *server = self.servers.swap_remove(index);
            }
        }
        self.servers = servers;
    }

    fn setup_sync(&mut self, now: Duration) {
        let Some(cob) = self.objects.number(0x1005, 0) else {
            self.sync = Sync::default();
            return;
        };
        let period = self.objects.number(0x1006, 0).unwrap_or(0);
        let period = Duration::from_micros(period.into());
        let produces = cob & COB_BIT_30 != 0 && !period.is_zero();
        self.sync = Sync {
            id: Some(from_cob(cob)),
            period: produces.then_some(period),
            due: now.saturating_add(period),
            overflow: self.get(0x1019, 0).unwrap_or(0),
            counter: 0,
        };
    }

    fn setup_heartbeat(&mut self, now: Duration) {
        let period = self.objects.number(0x1017, 0).unwrap_or(0);
        self.heartbeat = (period > 0).then(|| now.saturating_add(millis(period)));
        if period > 0 {
            self.guard.deadline = None;
        }
    }

    fn setup_consumers(&mut self) {
        let object = self.objects.live.object(0x1016);
        let entries = object.into_iter().flat_map(|o| o.entries.range(1..));
        let mut consumers: Vec<Consumer> = entries
            .filter_map(|(_, entry)| {
                let [low, high, node, _] = u32::from_data(&entry.value)?.to_le_bytes();
                let timeout = u16::from_le_bytes([low, high]);
                (timeout > 0).then_some(Consumer {
                    node: NodeId::new(node).ok()?,
                    timeout: millis(timeout.into()),
                    deadline: None,
                    lost: false,
                })
            })
            .collect();
        for consumer in &mut consumers {
            let mut old = self.consumers.iter();
            let same = |c: &&Consumer| (c.node, c.timeout) == (consumer.node, consumer.timeout);
            if let Some(old) = old.find(same) {
                consumer.deadline = old.deadline;
                consumer.lost = old.lost;
            }
        }
        self.consumers = consumers;
        self.check_heartbeats();
    }

    fn pdo_numbers<T>(&self, base: u16, read: impl Fn(u16) -> Option<T>) -> Vec<T> {
        let objects = self.objects.live.objects().map(|(index, _)| index);
        let objects = objects.filter(|index| (base..base + 0x200).contains(index));
        objects.filter_map(|index| read(index - base + 1)).collect()
    }

    /// The mapping of a PDO, and how many entries it says to have.
    fn read_mapping(&self, index: u16) -> Option<(Vec<Mapping>, u8)> {
        let count = self.get::<u8>(index, 0)?;
        if count >= 254 {
            return Some((Vec::new(), count));
        }
        let entry = |sub| self.objects.number(index, sub).map(Mapping::from_raw);
        let mapping = (1..=count).map(entry).collect::<Option<Vec<_>>>()?;
        Some((mapping, count))
    }

    fn read_transmit_pdo(&self, number: u16, now: Duration) -> Option<TransmitPdo> {
        let index = 0x1800 + number - 1;
        let setting = |sub| self.objects.number(index, sub);
        let cob = setting(1)?;
        let (mapping, count) = self.read_mapping(index + 0x200)?;
        if cob & COB_INVALID != 0 || count == 0 {
            return None;
        }
        let transmission_type = self.get(index, 2).unwrap_or(255);
        let event_time = millis(setting(5).unwrap_or(0));
        Some(TransmitPdo {
            number,
            id: from_cob(cob),
            transmission_type,
            inhibit: inhibit(setting(3).unwrap_or(0)),
            event_time,
            sync_start: self.get(index, 6).unwrap_or(0),
            mapping,
            multiplexed: count >= 254,
            remote_allowed: cob & COB_BIT_30 == 0,
            pending: transmission_type >= 254 || transmission_type == 0,
            not_before: now,
            event_due: (!event_time.is_zero()).then(|| now.saturating_add(event_time)),
            syncs: None,
            sampled: None,
        })
    }

    fn read_receive_pdo(&self, number: u16) -> Option<ReceivePdo> {
        let index = 0x1400 + number - 1;
        let setting = |sub| self.objects.number(index, sub);
        let cob = setting(1)?;
        let (mapping, mapped) = self.read_mapping(index + 0x200)?;
        if cob & COB_INVALID != 0 || mapped == 0 {
            return None;
        }
        Some(ReceivePdo {
            number,
            id: from_cob(cob),
            transmission_type: self.get(index, 2).unwrap_or(255),
            timeout: millis(setting(5).unwrap_or(0)),
            mapping,
            mapped,
            waiting: None,
            deadline: None,
        })
    }

    // PDOs

    fn pack(&self, index: usize) -> Vec<u8> {
        let value = |m: Mapping| {
            let entry = self.objects.live.get(m.index, m.subindex);
            Ok::<_, CanOpenError>(entry.map(|e| e.value.clone()).unwrap_or_default())
        };
        // The length was checked when the mapping was written. One from a file that is too
        // long gives an empty PDO.
        pdo::pack(&self.transmit_pdos[index].mapping, value).unwrap_or_default()
    }

    /// Those that are sent after changes and periodically.
    fn transmit_pdo(&mut self, now: Duration) -> Option<Frame> {
        let index = self.transmit_pdos.iter().position(|pdo| {
            let due = pdo.pending || pdo.event_due.is_some_and(|due| due <= now);
            pdo.is_event_driven() && !pdo.multiplexed && due && pdo.not_before <= now
        })?;
        let data = self.pack(index);
        let pdo = &mut self.transmit_pdos[index];
        pdo.pending = false;
        pdo.not_before = now.saturating_add(pdo.inhibit);
        pdo.event_due = (!pdo.event_time.is_zero()).then(|| now.saturating_add(pdo.event_time));
        frame(pdo.id, &data)
    }

    fn on_pdo(&mut self, index: usize, data: &[u8], now: Duration) {
        let pdo = &mut self.receive_pdos[index];
        if !pdo.timeout.is_zero() {
            pdo.deadline = Some(now.saturating_add(pdo.timeout));
            self.clear_error(error_code::RPDO_TIMEOUT);
        }
        let pdo = &mut self.receive_pdos[index];
        if pdo.mapped >= 254 {
            let source = pdo.mapped == 254;
            let number = pdo.number;
            if let Ok(data) = data.try_into() {
                self.on_multiplexed_pdo(number, source, data);
            }
            return;
        }
        let expected = pdo::packed_len(&pdo.mapping);
        let number = pdo.number.to_le_bytes();
        if data.len() < expected {
            let data = [number[0], number[1], 0, 0, 0];
            self.raise_error(error_code::PDO_LENGTH, 0x10, data);
            return;
        }
        self.clear_error(error_code::PDO_LENGTH);
        let pdo = &mut self.receive_pdos[index];
        if pdo.transmission_type <= 240 {
            pdo.waiting = Some(data.to_vec());
        } else {
            self.apply_pdo(index, data);
        }
    }

    fn apply_pdo(&mut self, index: usize, data: &[u8]) {
        let pdo = &self.receive_pdos[index];
        let number = pdo.number;
        for (mapped, value) in pdo::unpack(&pdo.mapping, data).unwrap_or_default() {
            if !mapped.is_dummy() {
                self.accept(mapped.index, mapped.subindex, &value);
            }
        }
        self.events.push_back(NodeEvent::PdoReceived(number));
    }

    /// Stores a value from a PDO, unless it is out of its limits or refused.
    fn accept(&mut self, index: u16, subindex: u8, value: &[u8]) {
        let entry = self.objects.live.get(index, subindex);
        if entry.is_none_or(|e| e.check(value).is_err()) {
            return;
        }
        let before = self.objects.changes.len();
        let _ = self.objects.accept(index, subindex, value);
        // There is one event for the PDO instead of one for each object.
        for change in &mut self.objects.changes[before..] {
            if let Change::Written { remote, .. } = change {
                *remote = false;
            }
        }
    }

    fn on_multiplexed_pdo(&mut self, number: u16, source: bool, data: [u8; 8]) {
        let node = data[0] & 0x7F;
        let index = u16::from_le_bytes([data[1], data[2]]);
        let subindex = data[3];
        let target = match (data[0] & 0x80 != 0, source) {
            (true, false) => {
                let ours = node == 0 || self.id.is_some_and(|id| id.as_raw() == node);
                ours.then_some((index, subindex))
            }
            (false, true) => self.dispatch(node, index, subindex),
            _ => None,
        };
        let Some((index, subindex)) = target else {
            return;
        };
        let entry = self.objects.live.get(index, subindex);
        let mappable = |e: &&crate::Entry| e.pdo_mappable && e.access.can_write();
        let Some(entry) = entry.filter(mappable) else {
            return;
        };
        let len = entry.data_type.size().unwrap_or(4);
        if let Some(value) = data[4..].get(..len) {
            self.accept(index, subindex, value);
            self.events.push_back(NodeEvent::PdoReceived(number));
        }
    }

    /// Looks up in the object dispatching lists which object of this node another node's
    /// object goes to.
    fn dispatch(&self, node: u8, index: u16, subindex: u8) -> Option<(u16, u8)> {
        let lists = self.objects.live.objects();
        let lists = lists.filter(|(index, _)| (0x1FD0..=0x1FFF).contains(index));
        let mut entries = lists.flat_map(|(_, list)| list.entries.range(1..));
        entries.find_map(|(_, entry)| {
            let bytes = u64::from_data(&entry.value)?.to_le_bytes();
            let [from, first, a, b, own_sub, c, d, count] = bytes;
            let offset = subindex.checked_sub(first)?;
            let found = from == node && index == u16::from_le_bytes([a, b]) && offset < count;
            let own_sub = own_sub.checked_add(offset)?;
            found.then_some((u16::from_le_bytes([c, d]), own_sub))
        })
    }

    // SYNC

    fn produce_sync(&mut self, now: Duration) -> Option<Frame> {
        let period = self.sync.period?;
        // Without drifting, but also without catching up.
        self.sync.due += period;
        if self.sync.due <= now {
            self.sync.due = now.saturating_add(period);
        }
        let counter = (self.sync.overflow > 1).then(|| {
            self.sync.counter = self.sync.counter % self.sync.overflow + 1;
            self.sync.counter
        });
        let sync = frame(self.sync.id?, counter.as_slice());
        self.on_sync(counter, now);
        sync
    }

    fn on_sync(&mut self, counter: Option<u8>, now: Duration) {
        self.events.push_back(NodeEvent::Sync(counter));
        if self.state != NmtState::Operational {
            return;
        }
        // What was received takes effect after the inputs are read.
        for index in 0..self.transmit_pdos.len() {
            let data = self.pack(index);
            let pdo = &mut self.transmit_pdos[index];
            if pdo.multiplexed {
                continue;
            }
            let send = match pdo.transmission_type {
                0 => core::mem::take(&mut pdo.pending),
                cycle @ 1..=240 => {
                    let start = match counter {
                        Some(counter) => pdo.sync_start == 0 || pdo.sync_start == counter,
                        None => true,
                    };
                    match &mut pdo.syncs {
                        // The first one is sent with the SYNC to start with, if there is a
                        // particular one, and otherwise after a whole cycle.
                        None if !start => false,
                        None if counter.is_some() && pdo.sync_start > 0 => {
                            pdo.syncs = Some(0);
                            true
                        }
                        syncs => {
                            let count = syncs.unwrap_or(0) + 1;
                            *syncs = Some(count % cycle);
                            count >= cycle
                        }
                    }
                }
                _ => false,
            };
            pdo.sampled = Some(data);
            if send {
                pdo.not_before = now;
                let data = pdo.sampled.as_deref().unwrap_or_default();
                self.outbox.extend(frame(pdo.id, data));
            }
        }
        for index in 0..self.receive_pdos.len() {
            if let Some(data) = self.receive_pdos[index].waiting.take() {
                self.apply_pdo(index, &data);
            }
        }
    }

    // Error control

    fn on_heartbeat(&mut self, node: NodeId, now: Duration) {
        let mut consumers = self.consumers.iter_mut();
        if let Some(consumer) = consumers.find(|c| c.node == node) {
            consumer.deadline = Some(now.saturating_add(consumer.timeout));
            if core::mem::take(&mut consumer.lost) {
                self.events.push_back(NodeEvent::HeartbeatBack(node));
                self.check_heartbeats();
            }
        }
    }

    fn check_heartbeats(&mut self) {
        if self.consumers.iter().all(|c| !c.lost) {
            self.clear_error(error_code::HEARTBEAT);
        }
    }

    fn transmit_emergency(&mut self, now: Duration) -> Option<Frame> {
        if self.emergency_due > now {
            return None;
        }
        let default = u32::from(EMERGENCY) + u32::from(self.id?.as_raw());
        let cob = self.objects.number(0x1014, 0).unwrap_or(default);
        while let Some(emergency) = self.emergencies.pop_front() {
            if cob & COB_INVALID == 0 {
                let pause = inhibit(self.objects.number(0x1015, 0).unwrap_or(0));
                self.emergency_due = now.saturating_add(pause);
                return frame(from_cob(cob), &emergency.to_bytes());
            }
        }
        None
    }

    // LSS

    fn identity(&self) -> Identity {
        let part = |sub| self.objects.number(0x1018, sub).unwrap_or(0);
        Identity {
            vendor: part(1),
            product: part(2),
            revision: part(3),
            serial: part(4),
        }
    }

    fn on_lss(&mut self, data: [u8; 8]) {
        let identity = self.identity();
        let (reply, action) = self.lss.on_frame(
            data,
            identity,
            self.id,
            &mut self.pending_id,
            &self.config.lss_bitrates,
        );
        let reply = reply.and_then(|data| frame(standard(LSS_RESPONSE), &data));
        self.outbox.extend(reply);
        self.events.extend(match action {
            None => None,
            Some(SlaveAction::Start) => {
                self.reset = Some(true);
                None
            }
            Some(SlaveAction::SetBitrate(bitrate)) => Some(NodeEvent::LssBitrate(bitrate)),
            Some(SlaveAction::ActivateBitrate(delay)) => Some(NodeEvent::LssActivate(delay)),
            Some(SlaveAction::Store) => Some(NodeEvent::LssStore(self.pending_id)),
        });
    }

    /// Reads an object as a node on the bus would, with [`ObjectHandler::read`] and access
    /// rights.
    ///
    /// # Errors
    ///
    /// What the other node would get.
    pub fn read_as_remote(
        &mut self,
        index: u16,
        subindex: u8,
    ) -> Result<Vec<u8>, crate::AbortCode> {
        self.objects.read(index, subindex)
    }

    /// Writes an object as a node on the bus would: with checks, and
    /// [`ObjectHandler::write`].
    ///
    /// # Errors
    ///
    /// What the other node would get.
    pub fn write_as_remote(
        &mut self,
        index: u16,
        subindex: u8,
        value: &impl Data,
    ) -> Result<(), crate::AbortCode> {
        self.objects.write(index, subindex, &value.to_data())
    }
}
