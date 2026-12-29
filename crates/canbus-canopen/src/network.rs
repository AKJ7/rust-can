//! [`Network`]: a master and devices on a bus.

use alloc::collections::{BTreeMap, BTreeSet, VecDeque};
use alloc::string::ToString as _;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;
use core::sync::atomic::{AtomicBool, Ordering};
use core::time::Duration;
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use canbus_core::{Bus, Direction, Error, ErrorKind, Frame, Result};

use crate::id::{COB_BIT_30, COB_INVALID, from_cob, to_cob};
use crate::{
    AbortCode, CanOpenError, Data, Entry, LssReply, LssRequest, Mapping, Master, MasterConfig,
    MasterEvent, NmtCommand, NmtState, Node, NodeEvent, NodeId, ObjectDictionary, PdoConfig,
    PdoKind, RequestId, SdoChannel, SdoMode, TimeOfDay,
};

/// How long the thread waits for a frame before it looks whether there is something else to
/// do. Calls that need a timer may have started one meanwhile.
const POLL: Duration = Duration::from_millis(10);
/// How many events are kept.
const QUEUE_SIZE: usize = 16_384;

/// A master, and any number of devices, on a bus.
///
/// - **A thread** receives from the bus, answers other nodes, and sends what is due. It ends
///   when this is dropped.
/// - **The bus** may be an `Arc<dyn Bus>`, to also send on it in other ways. But don't
///   receive from it: a message goes to only one caller. Its filters are replaced.
/// - **Several threads** can use it at once.
/// - **The devices** and the master hear each other, too.
pub struct Network {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

struct Shared {
    bus: Arc<dyn Bus>,
    /// What the time counts from.
    start: Instant,
    stop: AtomicBool,
    state: Mutex<State>,
    changed: Condvar,
}

struct State {
    master: Master,
    events: VecDeque<MasterEvent>,
    devices: BTreeMap<u64, Device>,
    next_device: u64,
    /// The requests that threads wait for. How others went is an event.
    waiting: BTreeSet<RequestId>,
    /// How requests went, for the threads that wait for them.
    results: BTreeMap<RequestId, Outcome>,
    /// An error of the bus that no call has returned yet.
    error: Option<Error>,
    closed: bool,
}

struct Device {
    node: Node,
    events: VecDeque<NodeEvent>,
}

enum Outcome {
    Sdo(Result<Vec<u8>, CanOpenError>),
    Lss(Result<LssReply, CanOpenError>),
    Bus(Error),
}

/// Who sent a frame.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Sender {
    Other,
    Master,
    Device(u64),
}

impl fmt::Debug for Network {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.shared.fmt(f)
    }
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Network")
            .field("bus", self.bus.info())
            .finish_non_exhaustive()
    }
}

impl Network {
    /// Starts a network on a bus, with the default settings.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Operation`] if the bus fails.
    /// - [`ErrorKind::Initialization`] if no thread can be started.
    pub fn open(bus: impl Into<Arc<dyn Bus>>) -> Result<Self> {
        Self::open_with(bus, MasterConfig::default())
    }

    /// Starts a network on a bus.
    ///
    /// # Errors
    ///
    /// Those of [`Network::open`].
    pub fn open_with(bus: impl Into<Arc<dyn Bus>>, config: MasterConfig) -> Result<Self> {
        let bus = bus.into();
        bus.set_filters(&[])?;
        let shared = Arc::new(Shared {
            bus,
            start: Instant::now(),
            stop: AtomicBool::new(false),
            state: Mutex::new(State {
                master: Master::new(config),
                events: VecDeque::new(),
                devices: BTreeMap::new(),
                next_device: 0,
                waiting: BTreeSet::new(),
                results: BTreeMap::new(),
                error: None,
                closed: false,
            }),
            changed: Condvar::new(),
        });
        let thread = thread::Builder::new()
            .name("canbus-canopen".to_string())
            .spawn({
                let shared = Arc::clone(&shared);
                move || shared.run()
            })
            .map_err(|e| {
                Error::new(ErrorKind::Initialization, "can't start a thread").with_source(e)
            })?;
        Ok(Self {
            shared,
            thread: Some(thread),
        })
    }

    /// Another node on the bus. Nothing is sent to find out whether it is there.
    pub fn node(&self, id: NodeId) -> RemoteNode {
        RemoteNode {
            shared: Arc::clone(&self.shared),
            id,
            channel: id.into(),
        }
    }

    /// Runs a device on this bus, until the result is dropped.
    pub fn add_device(&self, node: Node) -> LocalNode {
        let mut state = self.shared.lock();
        let key = state.next_device;
        state.next_device += 1;
        let events = VecDeque::new();
        state.devices.insert(key, Device { node, events });
        drop(state);
        self.shared.transmit();
        LocalNode {
            shared: Arc::clone(&self.shared),
            key,
        }
    }

    /// Tells all nodes to change their state.
    pub fn command_all(&self, command: NmtCommand) {
        self.with(|master, _| master.command(command, None));
    }

    /// Finds the nodes on the bus, by asking every possible one for its device type. This
    /// takes as long as [`MasterConfig::sdo_timeout`].
    ///
    /// # Errors
    ///
    /// Those of [`Bus::send`].
    pub fn scan(&self) -> Result<Vec<NodeId>> {
        let mut state = self.shared.lock();
        let requests: Vec<_> = NodeId::all()
            .map(|node| {
                let read = |master: &mut Master| master.read(node, 0x1000, 0, SdoMode::Normal);
                (node, state.start(read))
            })
            .collect();
        drop(state);
        let mut found = Vec::new();
        let mut result = Ok(());
        // All of them have to be waited for, or their results would stay.
        for (node, request) in requests {
            match self.shared.wait_for(request) {
                Ok(Outcome::Sdo(Ok(_) | Err(CanOpenError::Aborted { .. }))) => found.push(node),
                Ok(_) => {}
                Err(e) => result = Err(e),
            }
        }
        result.map(|()| found)
    }

    /// Makes an LSS request, and waits until it is done.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Timeout`] if no slave answers.
    /// - [`ErrorKind::Operation`] if it refuses. The source is a [`CanOpenError`].
    /// - Those of [`Bus::send`].
    pub fn lss(&self, request: LssRequest) -> Result<LssReply> {
        match self.shared.request(|master| master.lss(request))? {
            Outcome::Lss(reply) => Ok(reply?),
            Outcome::Sdo(_) | Outcome::Bus(_) => Err(closed()),
        }
    }

    /// Sends SYNC periodically, or stops it; see [`Master::sync`].
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if the period is zero, or the overflow value isn't 2–240.
    pub fn sync(&self, period: Option<Duration>, overflow: Option<u8>) -> Result<()> {
        Ok(self.with(|master, now| master.sync(period, overflow, now))?)
    }

    /// Sends the present time.
    pub fn send_time(&self) {
        let time = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
        if let Some(time) = time.ok().and_then(TimeOfDay::from_unix) {
            self.with(|master, _| master.send_time(time));
        }
    }

    /// Does something with the master, such as sending a PDO, and sends the frames that
    /// come of it. The second argument is the present time. For requests started here, there
    /// are events when they are done.
    pub fn with<R>(&self, f: impl FnOnce(&mut Master, Duration) -> R) -> R {
        let result = f(&mut self.shared.lock().master, self.shared.now());
        self.shared.transmit();
        result
    }

    /// The next thing that happened on the network, waiting at most `timeout`, or forever
    /// with `None`. `Ok(None)` means that the timeout ran out.
    ///
    /// The last 16384 are kept until they are asked for.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::recv`], and of [`Bus::send`] for frames that no call waits for.
    /// Unless it is [`ErrorKind::Closed`], everything goes on.
    pub fn recv_event(&self, timeout: Option<Duration>) -> Result<Option<MasterEvent>> {
        self.shared.recv(timeout, |state| state.events.pop_front())
    }
}

impl Drop for Network {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
        // For the nodes that are still held.
        self.shared.lock().closed = true;
        self.shared.changed.notify_all();
    }
}

/// A node elsewhere on the bus, from [`Network::node`].
///
/// Reading and writing wait for the answer. Their errors are:
///
/// - [`ErrorKind::Timeout`] if there is none.
/// - [`ErrorKind::Operation`] if the node refuses, with [`CanOpenError::Aborted`] as the
///   source, or answers wrongly.
/// - Those of [`Bus::send`].
#[derive(Clone, Debug)]
pub struct RemoteNode {
    shared: Arc<Shared>,
    id: NodeId,
    channel: SdoChannel,
}

#[allow(clippy::missing_errors_doc)] // they are above
impl RemoteNode {
    /// The node-ID.
    pub fn id(&self) -> NodeId {
        self.id
    }

    /// The same node, but using another of its SDO servers.
    #[must_use]
    pub fn with_channel(mut self, channel: SdoChannel) -> Self {
        self.channel = channel;
        self
    }

    /// Reads an object as a number, a `String` or a `Vec<u8>`.
    pub fn read<T: Data>(&self, index: u16, subindex: u8) -> Result<T> {
        let data = self.read_data(index, subindex, SdoMode::Normal)?;
        let wrong_type = CanOpenError::WrongType { index, subindex };
        Ok(T::from_data(&data).ok_or(wrong_type)?)
    }

    /// Reads an object, in blocks if wanted.
    pub fn read_data(&self, index: u16, subindex: u8, mode: SdoMode) -> Result<Vec<u8>> {
        let request = |master: &mut Master| master.read(self.channel, index, subindex, mode);
        sdo(self.shared.request(request)?)
    }

    /// Writes an object. The value must have exactly the object's type: `1500_u16` for an
    /// UNSIGNED16.
    pub fn write(&self, index: u16, subindex: u8, value: &impl Data) -> Result<()> {
        self.write_data(index, subindex, value, SdoMode::Normal)
    }

    /// Writes an object, in blocks if wanted.
    pub fn write_data(
        &self,
        index: u16,
        subindex: u8,
        value: &impl Data,
        mode: SdoMode,
    ) -> Result<()> {
        let request =
            |master: &mut Master| master.write(self.channel, index, subindex, value, mode);
        sdo(self.shared.request(request)?).map(drop)
    }

    /// Reads a setting that not every node has.
    fn read_optional<T: Data>(&self, index: u16, subindex: u8) -> Result<Option<T>> {
        match self.read(index, subindex) {
            Ok(value) => Ok(Some(value)),
            Err(e) if is_missing(&e) => Ok(None),
            Err(e) => Err(e),
        }
    }

    /// Tells the node to change its state. There is no answer; see
    /// [`RemoteNode::wait_for`].
    pub fn command(&self, command: NmtCommand) {
        self.shared.lock().master.command(command, Some(self.id));
        self.shared.transmit();
    }

    /// The node's state, as last heard. For that it must have a heartbeat (object 1017) or
    /// be guarded.
    pub fn state(&self) -> Option<NmtState> {
        self.shared.lock().master.state(self.id)
    }

    /// Waits until the node reports a state, and returns whether it did in time.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Closed`] if the bus was closed.
    pub fn wait_for(&self, state: NmtState, timeout: Duration) -> Result<bool> {
        let deadline = Instant::now().checked_add(timeout);
        let mut shared = self.shared.lock();
        loop {
            if shared.master.state(self.id) == Some(state) {
                return Ok(true);
            }
            if shared.closed {
                return Err(closed());
            }
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            if left == Some(Duration::ZERO) {
                return Ok(false);
            }
            shared = self.shared.wait(shared, left);
        }
    }

    /// Expects the node to be heard at least this often, or stops that. Otherwise there is
    /// a [`MasterEvent::Lost`].
    pub fn watch(&self, timeout: Option<Duration>) {
        self.shared.lock().master.watch(self.id, timeout);
    }

    /// Asks the node for its state periodically, for nodes without a heartbeat; see
    /// [`Master::guard`].
    pub fn guard(&self, period: Option<Duration>, factor: u8) {
        let now = self.shared.now();
        self.shared
            .lock()
            .master
            .guard(self.id, period, factor, now);
        self.shared.transmit();
    }

    /// Reads how a PDO is set up.
    pub fn pdo_config(&self, kind: PdoKind, number: u16) -> Result<PdoConfig> {
        let index = kind.index(number)?;
        let cob: u32 = self.read(index, 1)?;
        let count: u8 = self.read(index + 0x200, 0)?;
        // 254 and 255 stand for multiplexed PDOs, which have no mapping.
        let entries = if count < 254 { count } else { 0 };
        let mapping = (1..=entries).map(|sub| self.read(index + 0x200, sub).map(Mapping::from_raw));
        Ok(PdoConfig {
            id: from_cob(cob),
            enabled: cob & COB_INVALID == 0,
            transmission_type: self.read(index, 2)?,
            inhibit_time: self.read_optional(index, 3)?,
            event_timer: self.read_optional(index, 5)?,
            sync_start: self.read_optional(index, 6)?,
            mapping: mapping.collect::<Result<_>>()?,
        })
    }

    /// Sets up a PDO: turns it off, writes the settings and the mapping, and turns it on
    /// again if it is to be enabled.
    pub fn configure_pdo(&self, kind: PdoKind, number: u16, config: &PdoConfig) -> Result<()> {
        let index = kind.index(number)?;
        if config.mapping.len() > 64 {
            return Err(CanOpenError::MappingTooLong.into());
        }
        // Whether it can be requested stays as it is.
        let flags = self.read::<u32>(index, 1)? & COB_BIT_30;
        let cob = to_cob(config.id) | flags;
        self.write(index, 1, &(cob | COB_INVALID))?;
        self.write(index, 2, &config.transmission_type)?;
        if let Some(time) = config.inhibit_time {
            self.write(index, 3, &time)?;
        }
        if let Some(time) = config.event_timer {
            self.write(index, 5, &time)?;
        }
        if let Some(start) = config.sync_start {
            self.write(index, 6, &start)?;
        }
        self.write(index + 0x200, 0, &0_u8)?;
        let mut count: u8 = 0;
        for mapped in &config.mapping {
            count += 1;
            self.write(index + 0x200, count, &mapped.as_raw())?;
        }
        self.write(index + 0x200, 0, &count)?;
        if config.enabled {
            self.write(index, 1, &cob)?;
        }
        Ok(())
    }

    /// Writes all values of an object dictionary to the node, for example from a DCF file:
    /// those that it lets be written, except the SDO servers' settings. PDOs are off
    /// meanwhile. Stops at the first error.
    pub fn configure(&self, objects: &ObjectDictionary) -> Result<()> {
        let entries = |range: core::ops::RangeInclusive<u16>| {
            let objects = objects.objects().filter(move |(i, _)| range.contains(i));
            objects.flat_map(|(index, object)| {
                let entries = object.entries.iter();
                entries.map(move |(&sub, entry)| (index, sub, entry))
            })
        };
        let resolved = |entry: &Entry| entry.resolved(Some(self.id));
        for base in [0x1400, 0x1800] {
            for (index, sub, entry) in entries(base..=base + 0x1FF) {
                let cob = u32::from_data(&resolved(entry)).unwrap_or(0);
                if sub == 1 && entry.access.can_write() {
                    self.write(index, 1, &(cob | COB_INVALID))?;
                }
            }
            for (index, sub, entry) in entries(base + 0x200..=base + 0x3FF) {
                if sub == 0 && entry.access.can_write() {
                    self.write(index, 0, &0_u8)?;
                    // The unused ones have nothing valid in them.
                    let count = entry.value.first().copied().unwrap_or(0);
                    if count < 254 {
                        for sub in 1..=count {
                            if let Some(entry) = objects.get(index, sub) {
                                self.write(index, sub, &resolved(entry))?;
                            }
                        }
                    }
                    self.write(index, 0, &count)?;
                }
            }
        }
        for (index, sub, entry) in entries(0x1000..=0xFFFF) {
            let special = matches!(
                index,
                0x1003 | 0x1010 | 0x1011 | 0x1019 | 0x1200..=0x12FF | 0x1600..=0x17FF | 0x1A00..=0x1BFF
            );
            let identifier = matches!(index, 0x1400..=0x15FF | 0x1800..=0x19FF) && sub == 1;
            let domain = entry.data_type == crate::DataType::Domain && entry.value.is_empty();
            if !entry.access.can_write() || special || identifier || domain {
                continue;
            }
            if (index, sub) == (0x1006, 0) && objects.get(0x1019, 0).is_some() {
                // The counter can only be changed without a period.
                self.write(0x1006, 0, &0_u32)?;
                let counter = objects.value::<u8>(0x1019, 0).unwrap_or(0);
                self.write(0x1019, 0, &counter)?;
            }
            self.write(index, sub, &resolved(entry))?;
        }
        for base in [0x1400, 0x1800] {
            for (index, sub, entry) in entries(base..=base + 0x1FF) {
                if sub == 1 && entry.access.can_write() {
                    self.write(index, 1, &resolved(entry))?;
                }
            }
        }
        Ok(())
    }

    /// Makes the node store its settings, so that it starts with them: all of them, or a
    /// group of object 1010.
    pub fn store_parameters(&self, group: Option<u8>) -> Result<()> {
        self.write(0x1010, group.unwrap_or(1), b"save")
    }

    /// Makes the node start with its original settings from the next reset on.
    pub fn restore_parameters(&self, group: Option<u8>) -> Result<()> {
        self.write(0x1011, group.unwrap_or(1), b"load")
    }
}

fn is_missing(e: &Error) -> bool {
    let source = core::error::Error::source(e).and_then(|s| s.downcast_ref());
    matches!(
        source,
        Some(CanOpenError::Aborted {
            code: AbortCode::NO_OBJECT | AbortCode::NO_SUBINDEX,
            ..
        })
    )
}

fn sdo(outcome: Outcome) -> Result<Vec<u8>> {
    match outcome {
        Outcome::Sdo(result) => Ok(result?),
        Outcome::Lss(_) | Outcome::Bus(_) => Err(closed()),
    }
}

/// A device that this program runs, from [`Network::add_device`]. Dropping it takes it off
/// the bus.
#[derive(Debug)]
pub struct LocalNode {
    shared: Arc<Shared>,
    key: u64,
}

impl LocalNode {
    /// Does something with the device, such as changing a value, and sends the frames that
    /// come of it. The second argument is the present time.
    ///
    /// # Panics
    ///
    /// Never: the device is there as long as this is.
    pub fn with<R>(&self, f: impl FnOnce(&mut Node, Duration) -> R) -> R {
        let now = self.shared.now();
        let mut state = self.shared.lock();
        let device = state.devices.get_mut(&self.key);
        let result = f(&mut device.expect("the device is there").node, now);
        drop(state);
        self.shared.transmit();
        result
    }

    /// The next thing that happened on the device, waiting at most `timeout`, or forever
    /// with `None`. `Ok(None)` means that the timeout ran out.
    ///
    /// The last 16384 are kept until they are asked for.
    ///
    /// # Errors
    ///
    /// Those of [`Network::recv_event`]. Each is only returned by one of them.
    pub fn recv_event(&self, timeout: Option<Duration>) -> Result<Option<NodeEvent>> {
        self.shared.recv(timeout, |state| {
            state.devices.get_mut(&self.key)?.events.pop_front()
        })
    }
}

impl Drop for LocalNode {
    fn drop(&mut self) {
        self.shared.lock().devices.remove(&self.key);
    }
}

fn closed() -> Error {
    Error::new(ErrorKind::Closed, "the bus was closed")
}

fn push<T>(queue: &mut VecDeque<T>, item: T) {
    if queue.len() >= QUEUE_SIZE {
        queue.pop_front();
    }
    queue.push_back(item);
}

impl State {
    /// Starts a request that a thread is going to wait for.
    fn start(&mut self, start: impl FnOnce(&mut Master) -> RequestId) -> RequestId {
        let id = start(&mut self.master);
        self.waiting.insert(id);
        id
    }

    fn handle_events(&mut self) {
        while let Some(event) = self.master.poll_event() {
            match event {
                MasterEvent::SdoDone(id, result) if self.waiting.remove(&id) => {
                    self.results.insert(id, Outcome::Sdo(result));
                }
                MasterEvent::LssDone(id, result) if self.waiting.remove(&id) => {
                    self.results.insert(id, Outcome::Lss(result));
                }
                other => push(&mut self.events, other),
            }
        }
        for device in self.devices.values_mut() {
            while let Some(event) = device.node.poll_event() {
                push(&mut device.events, event);
            }
        }
    }

    fn poll_transmit(&mut self, now: Duration) -> Option<(Sender, Frame)> {
        if let Some(frame) = self.master.poll_transmit(now) {
            return Some((Sender::Master, frame));
        }
        self.devices.iter_mut().find_map(|(&key, device)| {
            let frame = device.node.poll_transmit(now)?;
            Some((Sender::Device(key), frame))
        })
    }

    /// Hands a frame to everyone but its sender.
    fn on_frame(&mut self, sender: Sender, frame: &Frame, now: Duration) {
        if sender != Sender::Master {
            self.master.on_frame(frame, now);
        }
        for (&key, device) in &mut self.devices {
            if sender != Sender::Device(key) {
                device.node.on_frame(frame, now);
            }
        }
    }

    fn on_timeout(&mut self, now: Duration) {
        self.master.on_timeout(now);
        for device in self.devices.values_mut() {
            device.node.on_timeout(now);
        }
    }

    fn next_wakeup(&self) -> Option<Duration> {
        let devices = self.devices.values();
        let devices = devices.filter_map(|d| d.node.next_wakeup());
        devices.chain(self.master.next_wakeup()).min()
    }
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn now(&self) -> Duration {
        self.start.elapsed()
    }

    fn wait<'a>(
        &self,
        state: MutexGuard<'a, State>,
        timeout: Option<Duration>,
    ) -> MutexGuard<'a, State> {
        if let Some(timeout) = timeout {
            let result = self.changed.wait_timeout(state, timeout);
            result.unwrap_or_else(PoisonError::into_inner).0
        } else {
            let result = self.changed.wait(state);
            result.unwrap_or_else(PoisonError::into_inner)
        }
    }

    fn request(&self, start: impl FnOnce(&mut Master) -> RequestId) -> Result<Outcome> {
        let id = self.lock().start(start);
        self.wait_for(id)
    }

    fn wait_for(&self, id: RequestId) -> Result<Outcome> {
        loop {
            // The thread does this too, but may be waiting for a frame.
            self.transmit();
            let mut state = self.lock();
            match state.results.remove(&id) {
                Some(Outcome::Bus(e)) => return Err(e),
                Some(outcome) => return Ok(outcome),
                None if state.closed => return Err(closed()),
                None => {}
            }
            // The thread handles what is overdue, so don't wait for that in a tight loop.
            let next = state.next_wakeup().map(|t| t.saturating_sub(self.now()));
            let next = next.map(|t| t.max(Duration::from_millis(1)));
            drop(self.wait(state, next));
        }
    }

    fn recv<T>(
        &self,
        timeout: Option<Duration>,
        mut next: impl FnMut(&mut State) -> Option<T>,
    ) -> Result<Option<T>> {
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let mut state = self.lock();
        loop {
            if let Some(event) = next(&mut state) {
                return Ok(Some(event));
            }
            if let Some(e) = state.error.take() {
                return Err(e);
            }
            if state.closed {
                return Err(closed());
            }
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            if left == Some(Duration::ZERO) {
                return Ok(None);
            }
            state = self.wait(state, left);
        }
    }

    /// The thread.
    fn run(&self) {
        while !self.stop.load(Ordering::Relaxed) {
            self.transmit();
            // Only when no frame is waiting in the bus is it certain that an answer didn't
            // come. A busy bus is never quiet for long, so don't wait for that.
            let now = self.now();
            let result = match self.bus.recv(Some(Duration::ZERO)) {
                Ok(None) => {
                    let mut state = self.lock();
                    state.on_timeout(now);
                    state.handle_events();
                    let next = state.next_wakeup();
                    drop(state);
                    self.changed.notify_all();
                    let wait = next.map_or(POLL, |t| t.saturating_sub(self.now()).min(POLL));
                    self.bus.recv(Some(wait))
                }
                other => other,
            };
            match result {
                // Not the frames sent here, if the bus reports those.
                Ok(Some(msg)) if msg.direction == Direction::Rx => {
                    let mut state = self.lock();
                    state.on_frame(Sender::Other, &msg.frame, self.now());
                    state.handle_events();
                    drop(state);
                    self.changed.notify_all();
                }
                Ok(_) => {}
                Err(e) => {
                    let closed = e.kind() == ErrorKind::Closed;
                    let mut state = self.lock();
                    state.closed = closed;
                    state.error = Some(e);
                    drop(state);
                    self.changed.notify_all();
                    if closed {
                        return;
                    }
                    // Don't spin on a driver that keeps failing. Nothing comes from it, so
                    // time is up for those who wait.
                    thread::sleep(POLL);
                    let mut state = self.lock();
                    state.on_timeout(self.now());
                    state.handle_events();
                }
            }
        }
    }

    /// Sends the frames that are due.
    fn transmit(&self) {
        loop {
            // Held while sending, so that frames keep their order.
            let mut state = self.lock();
            let now = self.now();
            let Some((sender, frame)) = state.poll_transmit(now) else {
                state.handle_events();
                return;
            };
            let timeout = state.master.config().send_timeout;
            match self.bus.send(&frame, Some(timeout)) {
                Ok(()) => state.on_frame(sender, &frame, now),
                Err(e) => {
                    let failed = match sender {
                        Sender::Master => state.master.on_send_error(),
                        _ => None,
                    };
                    match failed {
                        Some(id) if state.waiting.remove(&id) => {
                            state.results.insert(id, Outcome::Bus(e));
                        }
                        _ => state.error = Some(e),
                    }
                }
            }
            state.handle_events();
            self.changed.notify_all();
        }
    }
}
