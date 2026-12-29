//! [`Master`]: the side that controls other nodes, without a bus or a clock.

use alloc::collections::{BTreeMap, VecDeque};
use alloc::vec::Vec;
use core::time::Duration;

use canbus_core::{Frame, Id, RemoteFrame};

use crate::id::{self, EMERGENCY, HEARTBEAT, LSS_REQUEST, LSS_RESPONSE, frame, standard};
use crate::lss::{LssOutcome, LssTransaction};
use crate::sdo::client::Transfer;
use crate::{
    CanOpenError, Data, Emergency, LssRequest, NmtCommand, NmtState, NodeId, SdoChannel, SdoMode,
    TimeOfDay,
};

/// Which request a [`MasterEvent`] is about.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct RequestId(u64);

/// The settings of a [`Master`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct MasterConfig {
    /// How long to wait for each answer in an SDO transfer: 500 ms by default.
    pub sdo_timeout: Duration,
    /// How long to wait for the answer of an LSS slave: 500 ms by default.
    pub lss_timeout: Duration,
    /// How long to wait for answers to each of the 132 steps of [`LssRequest::FastScan`]:
    /// 20 ms by default. A slave that needs longer is found with a wrong identity.
    pub lss_scan_timeout: Duration,
    /// How long to wait for the bus to accept a frame: 1 s by default. [`Master`] has no bus
    /// and doesn't use it.
    pub send_timeout: Duration,
}

impl Default for MasterConfig {
    fn default() -> Self {
        Self {
            sdo_timeout: Duration::from_millis(500),
            lss_timeout: Duration::from_millis(500),
            lss_scan_timeout: Duration::from_millis(20),
            send_timeout: Duration::from_secs(1),
        }
    }
}

impl MasterConfig {
    /// With [`MasterConfig::sdo_timeout`].
    #[must_use]
    pub fn with_sdo_timeout(mut self, sdo_timeout: Duration) -> Self {
        self.sdo_timeout = sdo_timeout;
        self
    }

    /// With [`MasterConfig::lss_timeout`].
    #[must_use]
    pub fn with_lss_timeout(mut self, lss_timeout: Duration) -> Self {
        self.lss_timeout = lss_timeout;
        self
    }

    /// With [`MasterConfig::lss_scan_timeout`].
    #[must_use]
    pub fn with_lss_scan_timeout(mut self, lss_scan_timeout: Duration) -> Self {
        self.lss_scan_timeout = lss_scan_timeout;
        self
    }

    /// With [`MasterConfig::send_timeout`].
    #[must_use]
    pub fn with_send_timeout(mut self, send_timeout: Duration) -> Self {
        self.send_timeout = send_timeout;
        self
    }
}

/// What happened on a [`Master`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum MasterEvent {
    /// A node started, or started over.
    BootUp(NodeId),
    /// A node is in another state, or was heard for the first time or again.
    StateChanged(NodeId, NmtState),
    /// A node that is watched wasn't heard in time.
    Lost(NodeId),
    /// A node reported an error, or that one is gone.
    Emergency(NodeId, Emergency),
    /// A frame that no other service uses, so probably a PDO.
    /// [`PdoConfig::unpack`](crate::PdoConfig::unpack) takes it apart.
    Pdo {
        /// Its identifier.
        id: Id,
        /// Its data.
        data: Vec<u8>,
    },
    /// Another node sent SYNC, with this counter value if there is one.
    Sync(Option<u8>),
    /// Another node sent the time.
    Time(TimeOfDay),
    /// Reading an object is done, with its data. Writing gives no data.
    SdoDone(RequestId, Result<Vec<u8>, CanOpenError>),
    /// An LSS request is done.
    LssDone(RequestId, LssOutcome),
}

/// The side that controls a network: NMT, SDO clients, watching nodes, SYNC, TIME, and the
/// master's side of LSS.
///
/// It does nothing by itself, and is used as a [`Node`](crate::Node) is.
#[derive(Debug)]
pub struct Master {
    config: MasterConfig,
    nodes: BTreeMap<NodeId, Remote>,
    outbox: VecDeque<Frame>,
    events: VecDeque<MasterEvent>,
    /// Of those to the same server, only the first is under way.
    transfers: Vec<(RequestId, SdoChannel, Transfer)>,
    /// Only the first is under way.
    lss: VecDeque<(RequestId, LssTransaction)>,
    sync: Option<SyncProducer>,
    next_id: u64,
    /// The request that the last frame belonged to.
    last: Option<RequestId>,
}

#[derive(Debug, Default)]
struct Remote {
    state: Option<NmtState>,
    /// How often its heartbeats have to come.
    timeout: Option<Duration>,
    deadline: Option<Duration>,
    guarding: Option<Guarding>,
}

#[derive(Debug)]
struct Guarding {
    period: Duration,
    factor: u8,
    due: Duration,
    /// How many times in a row it didn't answer.
    missed: u8,
    /// Of the next answer, once there was one.
    toggle: Option<bool>,
}

#[derive(Debug)]
struct SyncProducer {
    period: Duration,
    due: Duration,
    overflow: u8,
    counter: u8,
}

impl Master {
    /// A master that knows of no nodes yet.
    pub fn new(config: MasterConfig) -> Self {
        Self {
            config,
            nodes: BTreeMap::new(),
            outbox: VecDeque::new(),
            events: VecDeque::new(),
            transfers: Vec::new(),
            lss: VecDeque::new(),
            sync: None,
            next_id: 0,
            last: None,
        }
    }

    /// The configuration.
    pub fn config(&self) -> &MasterConfig {
        &self.config
    }

    /// Tells one node, or all with `None`, to change its state.
    pub fn command(&mut self, command: NmtCommand, node: Option<NodeId>) {
        let data = [command.as_raw(), node.map_or(0, NodeId::as_raw)];
        self.outbox.extend(frame(standard(id::NMT), &data));
    }

    /// The nodes that were heard, and their states.
    pub fn nodes(&self) -> impl Iterator<Item = (NodeId, NmtState)> + '_ {
        let nodes = self.nodes.iter();
        nodes.filter_map(|(&node, remote)| Some((node, remote.state?)))
    }

    /// The state of a node, as last heard. `None` if it wasn't yet, or is lost.
    pub fn state(&self, node: NodeId) -> Option<NmtState> {
        self.nodes.get(&node)?.state
    }

    /// Expects a node's heartbeats, or guarding answers, at least this often from its next
    /// one on. `None` stops that.
    pub fn watch(&mut self, node: NodeId, timeout: Option<Duration>) {
        let remote = self.nodes.entry(node).or_default();
        remote.timeout = timeout;
        remote.deadline = None;
    }

    /// Asks a node for its state periodically, for nodes that have no heartbeat. It is lost
    /// after not answering `factor` times in a row. A period of `None` stops that.
    pub fn guard(&mut self, node: NodeId, period: Option<Duration>, factor: u8, now: Duration) {
        let remote = self.nodes.entry(node).or_default();
        let period = period.filter(|p| !p.is_zero());
        remote.guarding = period.map(|period| Guarding {
            period,
            factor: factor.max(1),
            due: now,
            missed: 0,
            toggle: None,
        });
    }

    /// Reads an object. [`MasterEvent::SdoDone`] follows.
    pub fn read(
        &mut self,
        server: impl Into<SdoChannel>,
        index: u16,
        subindex: u8,
        mode: SdoMode,
    ) -> RequestId {
        let transfer = Transfer::read((index, subindex), mode, self.config.sdo_timeout);
        self.transfer(server.into(), transfer)
    }

    /// Writes an object. [`MasterEvent::SdoDone`] follows.
    pub fn write(
        &mut self,
        server: impl Into<SdoChannel>,
        index: u16,
        subindex: u8,
        value: &impl Data,
        mode: SdoMode,
    ) -> RequestId {
        let timeout = self.config.sdo_timeout;
        let transfer = Transfer::write((index, subindex), value.to_data(), mode, timeout);
        self.transfer(server.into(), transfer)
    }

    fn transfer(&mut self, channel: SdoChannel, transfer: Transfer) -> RequestId {
        let id = self.request_id();
        self.transfers.push((id, channel, transfer));
        id
    }

    /// Starts an LSS request, once those before are done. [`MasterEvent::LssDone`] follows.
    pub fn lss(&mut self, request: LssRequest) -> RequestId {
        let id = self.request_id();
        let (timeout, scan_timeout) = (self.config.lss_timeout, self.config.lss_scan_timeout);
        let transaction = LssTransaction::new(request, timeout, scan_timeout);
        self.lss.push_back((id, transaction));
        self.collect();
        id
    }

    fn request_id(&mut self) -> RequestId {
        self.next_id += 1;
        RequestId(self.next_id)
    }

    /// Sends SYNC once, without a counter.
    pub fn send_sync(&mut self) {
        self.outbox.extend(frame(standard(id::SYNC), &[]));
    }

    /// Sends SYNC periodically. With an overflow value of 2–240, it has a counter that starts
    /// over after that; nodes need the same value in object 1019. A period of `None` stops
    /// it.
    ///
    /// # Errors
    ///
    /// [`CanOpenError::InvalidConfig`] if the period is zero or the value is another one.
    pub fn sync(
        &mut self,
        period: Option<Duration>,
        overflow: Option<u8>,
        now: Duration,
    ) -> Result<(), CanOpenError> {
        if period.is_some_and(|p| p.is_zero()) {
            return Err(CanOpenError::InvalidConfig("the period must not be zero"));
        }
        if overflow.is_some_and(|o| !(2..=240).contains(&o)) {
            let why = "the SYNC counter must overflow at 2 to 240";
            return Err(CanOpenError::InvalidConfig(why));
        }
        self.sync = period.map(|period| SyncProducer {
            period,
            due: now,
            overflow: overflow.unwrap_or(0),
            counter: 0,
        });
        Ok(())
    }

    /// Sends the time.
    pub fn send_time(&mut self, time: TimeOfDay) {
        self.outbox
            .extend(frame(standard(id::TIME), &time.to_bytes()));
    }

    /// Sends a PDO. [`PdoConfig::pack`](crate::PdoConfig::pack) makes the data, of which
    /// there can be 8 bytes.
    pub fn send_pdo(&mut self, id: Id, data: &[u8]) {
        self.outbox.extend(frame(id, data));
    }

    /// Asks for a PDO with a remote frame, which not every node answers.
    pub fn request_pdo(&mut self, id: Id, len: u8) {
        let remote = RemoteFrame::new(id, len.min(8)).ok();
        self.outbox.extend(remote.map(Frame::from));
    }

    /// The next thing that happened.
    pub fn poll_event(&mut self) -> Option<MasterEvent> {
        self.events.pop_front()
    }

    /// The next frame to send now, if there is one.
    pub fn poll_transmit(&mut self, now: Duration) -> Option<Frame> {
        self.last = None;
        if let Some(sync) = self.sync.as_mut().filter(|s| s.due <= now) {
            // Without drifting, but also without catching up.
            sync.due += sync.period;
            if sync.due <= now {
                sync.due = now.saturating_add(sync.period);
            }
            let counter = (sync.overflow > 1).then(|| {
                sync.counter = sync.counter % sync.overflow + 1;
                sync.counter
            });
            return frame(standard(id::SYNC), counter.as_slice());
        }
        if let Some(frame) = self.outbox.pop_front() {
            return Some(frame);
        }
        for index in 0..self.transfers.len() {
            if !self.is_first(index) {
                continue;
            }
            let (id, channel, transfer) = &mut self.transfers[index];
            if let Some(data) = transfer.poll_transmit(now) {
                self.last = Some(*id);
                return frame(channel.request, &data);
            }
        }
        let (id, transaction) = self.lss.front_mut()?;
        let data = transaction.poll_transmit(now)?;
        self.last = Some(*id);
        self.collect();
        frame(standard(LSS_REQUEST), &data)
    }

    /// Says that the last frame from [`Master::poll_transmit`] could not be sent.
    ///
    /// If it belonged to a request, that is given up and returned here, without an event.
    pub fn on_send_error(&mut self) -> Option<RequestId> {
        let failed = self.last.take()?;
        self.transfers.retain(|(id, ..)| *id != failed);
        self.lss.retain(|(id, _)| *id != failed);
        let done = |e: &MasterEvent| matches!(e, MasterEvent::LssDone(id, _) if *id == failed);
        self.events.retain(|e| !done(e));
        Some(failed)
    }

    /// Whether no transfer with the same server is before this one.
    fn is_first(&self, index: usize) -> bool {
        let channel = self.transfers[index].1;
        self.transfers[..index].iter().all(|t| t.1 != channel)
    }

    /// Takes a received frame.
    pub fn on_frame(&mut self, received: &Frame, now: Duration) {
        let Frame::Data(received) = received else {
            return;
        };
        let (id, data) = (received.id(), received.data());
        for index in 0..self.transfers.len() {
            if self.transfers[index].1.response == id && self.is_first(index) {
                if let Ok(data) = data.try_into() {
                    self.transfers[index].2.on_frame(data, now);
                    self.collect();
                }
                return;
            }
        }
        if id == standard(LSS_RESPONSE) {
            if let (Some((_, transaction)), Ok(data)) = (self.lss.front_mut(), data.try_into()) {
                transaction.on_frame(data);
                self.collect();
            }
        } else if let Some(node) = NodeId::from_service(id, HEARTBEAT) {
            if let &[state] = data {
                self.on_state(node, state, now);
            }
        } else if let Some(node) = NodeId::from_service(id, EMERGENCY) {
            let emergency = Emergency::from_bytes(data);
            self.events
                .extend(emergency.map(|e| MasterEvent::Emergency(node, e)));
        } else if id == standard(id::SYNC) {
            self.events
                .push_back(MasterEvent::Sync(data.first().copied()));
        } else if id == standard(id::TIME) {
            self.events
                .extend(TimeOfDay::from_bytes(data).map(MasterEvent::Time));
        } else if NodeId::from_service(id, id::SDO_RESPONSE).is_none()
            && NodeId::from_service(id, id::SDO_REQUEST).is_none()
            && id != standard(id::NMT)
            && id != standard(LSS_REQUEST)
        {
            let data = data.to_vec();
            self.events.push_back(MasterEvent::Pdo { id, data });
        }
    }

    fn on_state(&mut self, node: NodeId, raw: u8, now: Duration) {
        let Some(state) = NmtState::from_raw(raw) else {
            return;
        };
        let remote = self.nodes.entry(node).or_default();
        let boot_up = raw == 0;
        if let Some(guarding) = &mut remote.guarding {
            let toggle = raw & 0x80 != 0;
            if boot_up {
                // Its next answer is the first one again.
                guarding.toggle = Some(false);
            } else if guarding.toggle.is_some_and(|expected| expected != toggle) {
                return; // an old answer
            } else {
                guarding.toggle = Some(!toggle);
                guarding.missed = 0;
            }
        }
        remote.deadline = remote.timeout.map(|t| now.saturating_add(t));
        if boot_up {
            self.events.push_back(MasterEvent::BootUp(node));
            // From here on, it is in this state without saying so.
            remote.state = Some(NmtState::PreOperational);
        } else if remote.state != Some(state) {
            remote.state = Some(state);
            self.events
                .push_back(MasterEvent::StateChanged(node, state));
        }
    }

    /// When to call [`Master::poll_transmit`] and [`Master::on_timeout`] again, unless a
    /// frame comes first. `None` if only a frame or a call can change anything.
    pub fn next_wakeup(&self) -> Option<Duration> {
        if !self.outbox.is_empty() {
            return Some(Duration::ZERO);
        }
        let sync = self.sync.as_ref().map(|s| s.due);
        let lss = self.lss.front().and_then(|(_, t)| t.next_wakeup());
        let nodes = self.nodes.values().flat_map(|remote| {
            let guarding = remote.guarding.as_ref().map(|g| g.due);
            [remote.deadline, guarding].into_iter().flatten()
        });
        let transfers = self.transfers.iter().enumerate();
        let transfers = transfers.filter(|(index, _)| self.is_first(*index));
        let transfers = transfers.filter_map(|(_, (.., t))| t.next_wakeup());
        nodes.chain(transfers).chain(sync).chain(lss).min()
    }

    /// Notices what didn't come in time.
    pub fn on_timeout(&mut self, now: Duration) {
        for (&node, remote) in &mut self.nodes {
            let mut late = remote.deadline.is_some_and(|d| d <= now);
            if late {
                remote.deadline = None;
            }
            // Asked here, and not when transmitting, as only now all answers were seen.
            if let Some(guarding) = remote.guarding.as_mut().filter(|g| g.due <= now) {
                late |= guarding.missed >= guarding.factor;
                guarding.due = now.saturating_add(guarding.period);
                // Counted until the answer comes.
                guarding.missed = guarding.missed.saturating_add(1);
                let request = RemoteFrame::new(node.service(HEARTBEAT), 1).ok();
                self.outbox.extend(request.map(Frame::from));
            }
            if late && remote.state.take().is_some() {
                self.events.push_back(MasterEvent::Lost(node));
            }
        }
        for (.., transfer) in &mut self.transfers {
            transfer.on_timeout(now);
        }
        if let Some((_, transaction)) = self.lss.front_mut() {
            transaction.on_timeout(now);
        }
        self.collect();
    }

    /// Makes events of the requests that are done.
    fn collect(&mut self) {
        let mut index = 0;
        while index < self.transfers.len() {
            let (id, channel, transfer) = &mut self.transfers[index];
            if transfer.outcome.is_none() {
                index += 1;
                continue;
            }
            // The last frame, such as why it was given up.
            while let Some(data) = transfer.poll_transmit(Duration::ZERO) {
                self.outbox.extend(frame(channel.request, &data));
            }
            let outcome = transfer.outcome.take();
            let id = *id;
            self.events
                .extend(outcome.map(|o| MasterEvent::SdoDone(id, o)));
            self.transfers.remove(index);
        }
        while let Some((id, transaction)) = self.lss.front_mut() {
            let Some(outcome) = transaction.outcome.take() else {
                break;
            };
            self.events.push_back(MasterEvent::LssDone(*id, outcome));
            self.lss.pop_front();
        }
    }
}
