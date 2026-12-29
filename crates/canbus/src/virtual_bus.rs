//! The virtual bus: a CAN bus inside this process, for tests and simulations.
//!
//! Every [`VirtualBus`] on the same channel name receives what the others send.
//! Opened through [`open`](crate::open), its interface name is `virtual` and it takes
//! these options in [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `protocol` | from [`BusConfig::fd`] | `classic`, `fd` or `xl` |
//! | `rx_queue_size` | 65536 | received messages kept; 0 is unlimited |
//! | `preserve_timestamps` | false | see [`VirtualBus::send_message`] |
//! | `simulate_timing` | false | see [`VirtualConfig::simulate_timing`] |

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError, Weak};
use std::time::{Duration, Instant};

use crate::detect::{DetectOptions, Detected};
use crate::{
    Bus, BusConfig, BusInfo, BusState, BusStats, Capabilities, Channel, ControllerState, Direction,
    Error, ErrorClass, ErrorFrame, ErrorKind, Filter, Frame, Id, Message, Options, Protocol,
    ProtocolViolation, Result, SoftwareFilters, Timestamp,
};

/// The channel used when none is given, as in python-can.
const DEFAULT_CHANNEL: &str = "channel-0";
const DEFAULT_RX_QUEUE_SIZE: usize = 65_536;

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// How to open a [`VirtualBus`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VirtualConfig {
    /// The channel name.
    pub channel: String,
    /// The newest protocol this bus can carry.
    pub protocol: Protocol,
    /// The nominal bitrate. Only [`VirtualConfig::simulate_timing`] uses it.
    pub bitrate: Option<u32>,
    /// The data phase bitrate; the nominal one if not given.
    pub data_bitrate: Option<u32>,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
    /// How many received messages to keep. When full, the oldest is dropped and
    /// counted in [`VirtualBus::dropped`]. 0 is unlimited.
    pub rx_queue_size: usize,
    /// Whether [`VirtualBus::send_message`] keeps the message's own timestamp.
    pub preserve_timestamps: bool,
    /// Delivers the frames this bus sends only after the time they would take on the
    /// wire at the configured bitrate, one after another across the whole channel.
    /// Stuff bits that depend on the content are not counted, so a real bus is up to
    /// about 20% slower. Sending still returns at once.
    pub simulate_timing: bool,
}

impl VirtualConfig {
    /// A classic bus on the given channel.
    pub fn new(channel: impl Into<String>) -> Self {
        Self {
            channel: channel.into(),
            protocol: Protocol::Classic,
            bitrate: None,
            data_bitrate: None,
            receive_own_messages: false,
            rx_queue_size: DEFAULT_RX_QUEUE_SIZE,
            preserve_timestamps: false,
            simulate_timing: false,
        }
    }
}

/// The channels that this program has open.
#[allow(clippy::unnecessary_wraps)] // as every backend's
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let channels = VirtualBus::channels().into_iter();
    let detected = channels
        .map(|name| Detected::new(BusConfig::virtual_(name), "virtual bus of this program"));
    Ok(detected.collect())
}

impl TryFrom<&BusConfig> for VirtualConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        let mut options = Options::new(config);
        let protocol = match options.string("protocol") {
            None if config.is_fd() => Protocol::Fd,
            None => Protocol::Classic,
            Some(name) => match name.to_ascii_lowercase().as_str() {
                // The second names are python-can's.
                "classic" | "can_20" => Protocol::Classic,
                "fd" | "can_fd" => Protocol::Fd,
                "xl" | "can_xl" => Protocol::Xl,
                _ => {
                    return Err(Error::new(
                        ErrorKind::InvalidInput,
                        format!("`protocol` must be classic, fd or xl, not `{name}`"),
                    ));
                }
            },
        };
        if config.is_fd() && protocol < Protocol::Fd {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "CAN FD was asked for, but `protocol` is classic",
            ));
        }
        let channel = if config.channel.is_empty() {
            DEFAULT_CHANNEL
        } else {
            &config.channel
        };
        let result = Self {
            protocol,
            bitrate: config.nominal_bitrate(),
            data_bitrate: config.data_bitrate(),
            receive_own_messages: config.receive_own_messages,
            rx_queue_size: options
                .int("rx_queue_size")?
                .unwrap_or(DEFAULT_RX_QUEUE_SIZE),
            preserve_timestamps: options.bool("preserve_timestamps")?.unwrap_or(false),
            simulate_timing: options.bool("simulate_timing")?.unwrap_or(false),
            ..Self::new(channel)
        };
        options.finish();
        Ok(result)
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(VirtualBus::open(config.try_into()?)?))
}

/// The receiving side of one bus.
#[derive(Debug)]
struct Endpoint {
    protocol: Protocol,
    rx_queue_size: usize,
    state: Mutex<EndpointState>,
    ready: Condvar,
}

#[derive(Debug)]
struct EndpointState {
    /// Messages, and when each has fully arrived. The times never decrease.
    queue: VecDeque<(Instant, Message)>,
    dropped: u64,
    controller: ControllerState,
    listen_only: bool,
}

impl Endpoint {
    fn push(&self, arrival: Instant, mut msg: Message) {
        let mut state = lock(&self.state);
        if let Frame::Error(e) = &msg.frame {
            if e.class.contains(ErrorClass::BUS_OFF) {
                state.controller = ControllerState::BusOff;
            } else if let Some(controller) = e.controller_state {
                state.controller = controller;
            } else if e.class.contains(ErrorClass::RESTARTED) {
                state.controller = ControllerState::Active;
            }
        } else if state.controller == ControllerState::BusOff {
            return;
        } else if msg.frame.protocol() > self.protocol {
            // What an older controller makes of a frame format it doesn't know.
            msg.frame = ErrorFrame::new(ErrorClass::PROTOCOL)
                .with_protocol_violation(ProtocolViolation::Form)
                .into();
        }
        if self.rx_queue_size > 0 && state.queue.len() >= self.rx_queue_size {
            state.queue.pop_front();
            if state.dropped == 0 {
                log::warn!("virtual: a receive queue is full, dropping the oldest messages");
            }
            state.dropped += 1;
        }
        state.queue.push_back((arrival, msg));
        drop(state);
        self.ready.notify_all();
    }

    fn pop(&self, timeout: Option<Duration>) -> Option<Message> {
        self.pop_first(timeout).0
    }

    /// Adds what has arrived to `messages`, at most `max`, once there is something.
    fn pop_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> usize {
        let (Some(first), mut state) = self.pop_first(timeout) else {
            return 0;
        };
        messages.push(first);
        let (now, mut count) = (Instant::now(), 1);
        while count < max && state.queue.front().is_some_and(|(at, _)| *at <= now) {
            messages.extend(state.queue.pop_front().map(|(_, msg)| msg));
            count += 1;
        }
        count
    }

    fn pop_first(
        &self,
        timeout: Option<Duration>,
    ) -> (Option<Message>, MutexGuard<'_, EndpointState>) {
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let mut state = lock(&self.state);
        loop {
            let now = Instant::now();
            let arrival = state.queue.front().map(|(arrival, _)| *arrival);
            if arrival.is_some_and(|a| a <= now) {
                return (state.queue.pop_front().map(|(_, msg)| msg), state);
            }
            if deadline.is_some_and(|d| d <= now) {
                return (None, state);
            }
            state = match [arrival, deadline].into_iter().flatten().min() {
                Some(wake) => {
                    self.ready
                        .wait_timeout(state, wake.saturating_duration_since(now))
                        .unwrap_or_else(PoisonError::into_inner)
                        .0
                }
                None => self
                    .ready
                    .wait(state)
                    .unwrap_or_else(PoisonError::into_inner),
            };
        }
    }
}

/// What the buses on one channel share.
#[derive(Debug, Default)]
struct Medium {
    state: Mutex<MediumState>,
}

#[derive(Debug, Default)]
struct MediumState {
    endpoints: Vec<Weak<Endpoint>>,
    /// When the last simulated frame ends.
    busy_until: Option<Instant>,
}

/// The open channels, by name.
static CHANNELS: Mutex<BTreeMap<String, Weak<Medium>>> = Mutex::new(BTreeMap::new());

/// One node on a virtual CAN bus.
///
/// ```
/// use canbus::virtual_bus::{VirtualBus, VirtualConfig};
/// use canbus::{Bus, BusState, ControllerState, ErrorClass, ErrorFrame};
///
/// let app = VirtualBus::open(VirtualConfig::new("errors-example"))?;
/// let network = VirtualBus::open(VirtualConfig::new("errors-example"))?;
/// network.inject_error(ErrorFrame::new(ErrorClass::BUS_OFF));
/// assert_eq!(app.state()?, BusState::BusOff);
/// # Ok::<(), canbus::Error>(())
/// ```
#[derive(Debug)]
pub struct VirtualBus {
    info: BusInfo,
    config: VirtualConfig,
    /// The channel as messages carry it.
    channel: Channel,
    medium: Arc<Medium>,
    endpoint: Arc<Endpoint>,
    filters: SoftwareFilters,
}

impl VirtualBus {
    /// Opens a bus, creating the channel if this is the first one on it.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if timing is to be simulated without a bitrate.
    pub fn open(config: VirtualConfig) -> Result<Self> {
        if config.simulate_timing && config.bitrate.is_none_or(|b| b == 0) {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "`simulate_timing` needs a bitrate",
            ));
        }
        let mut capabilities =
            Capabilities::OWN_MESSAGES | Capabilities::LISTEN_ONLY | Capabilities::ERROR_FRAMES;
        capabilities.set(Capabilities::FD, config.protocol >= Protocol::Fd);
        capabilities.set(Capabilities::XL, config.protocol >= Protocol::Xl);
        let mut info = BusInfo::new("virtual", config.channel.clone(), config.protocol)
            .with_capabilities(capabilities);
        info.bitrate = config.bitrate;
        info.data_bitrate = config.data_bitrate;

        let endpoint = Arc::new(Endpoint {
            protocol: config.protocol,
            rx_queue_size: config.rx_queue_size,
            state: Mutex::new(EndpointState {
                queue: VecDeque::new(),
                dropped: 0,
                controller: ControllerState::Active,
                listen_only: false,
            }),
            ready: Condvar::new(),
        });
        let medium = {
            let mut channels = lock(&CHANNELS);
            channels.retain(|_, medium| medium.strong_count() > 0);
            let open = channels.get(&config.channel).and_then(Weak::upgrade);
            open.unwrap_or_else(|| {
                let medium = Arc::<Medium>::default();
                channels.insert(config.channel.clone(), Arc::downgrade(&medium));
                medium
            })
        };
        lock(&medium.state)
            .endpoints
            .push(Arc::downgrade(&endpoint));
        Ok(Self {
            info,
            channel: config.channel.as_str().into(),
            config,
            medium,
            endpoint,
            filters: SoftwareFilters::new(),
        })
    }

    /// The names of the channels that are open in this process, sorted.
    pub fn channels() -> Vec<String> {
        lock(&CHANNELS)
            .iter()
            .filter(|(_, medium)| medium.strong_count() > 0)
            .map(|(name, _)| name.clone())
            .collect()
    }

    /// How many received messages were dropped because the queue was full.
    pub fn dropped(&self) -> u64 {
        lock(&self.endpoint.state).dropped
    }

    /// Sends a message's frame. With [`VirtualConfig::preserve_timestamps`], the
    /// others receive it with the message's timestamp instead of the current time,
    /// for example to replay a log.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::send`].
    pub fn send_message(&self, msg: &Message) -> Result<()> {
        let timestamp = self.config.preserve_timestamps.then_some(msg.timestamp);
        self.transmit(&msg.frame, timestamp)
    }

    /// Makes every *other* bus on the channel receive an error frame, to test how a
    /// program handles errors.
    ///
    /// The others also take on the controller state it reports. After
    /// [`ErrorClass::BUS_OFF`] they can't send and receive nothing but error frames,
    /// until [`Bus::set_state`] with [`BusState::Active`] or an injected
    /// [`ErrorClass::RESTARTED`].
    pub fn inject_error(&self, error: ErrorFrame) {
        self.deliver(&error.into(), None, false);
    }

    fn transmit(&self, frame: &Frame, timestamp: Option<Timestamp>) -> Result<()> {
        self.info.check_send(frame)?;
        {
            let state = lock(&self.endpoint.state);
            let refusal = if state.controller == ControllerState::BusOff {
                Some("the bus is off")
            } else if state.listen_only {
                Some("the bus is in listen-only mode")
            } else {
                None
            };
            if let Some(why) = refusal {
                return Err(Error::new(ErrorKind::Operation, why));
            }
        }
        self.deliver(frame, timestamp, self.config.receive_own_messages);
        Ok(())
    }

    fn deliver(&self, frame: &Frame, timestamp: Option<Timestamp>, echo: bool) {
        // Held throughout, so that every bus sees the same order.
        let mut medium = lock(&self.medium.state);
        let now = Instant::now();
        let start = medium.busy_until.map_or(now, |busy| busy.max(now));
        let arrival = match self.config.bitrate {
            Some(bitrate) if self.config.simulate_timing => {
                let data_bitrate = self.config.data_bitrate.unwrap_or(bitrate);
                let end = start + wire_time(frame, bitrate, data_bitrate);
                medium.busy_until = Some(end);
                end
            }
            _ => start,
        };
        let timestamp =
            timestamp.unwrap_or_else(|| (std::time::SystemTime::now() + (arrival - now)).into());
        let msg = Message::new(frame.clone(), timestamp).with_channel(self.channel.clone());

        medium.endpoints.retain(|e| e.strong_count() > 0);
        for endpoint in medium.endpoints.iter().filter_map(Weak::upgrade) {
            if !Arc::ptr_eq(&endpoint, &self.endpoint) {
                endpoint.push(arrival, msg.clone());
            } else if echo {
                endpoint.push(arrival, msg.clone().with_direction(Direction::Tx));
            }
        }
    }
}

impl Bus for VirtualBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    /// Sends a frame. There is always room, so this never waits.
    fn send(&self, frame: &Frame, _timeout: Option<Duration>) -> Result<()> {
        self.transmit(frame, None)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters.recv(timeout, |t| Ok(self.endpoint.pop(t)))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |m, max, t| {
                Ok(self.endpoint.pop_batch(m, max, t))
            })
    }

    fn stats(&self) -> Result<BusStats> {
        Ok(BusStats::new().with_rx_dropped(self.dropped()))
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }

    fn state(&self) -> Result<BusState> {
        let state = lock(&self.endpoint.state);
        Ok(match state.controller {
            ControllerState::BusOff => BusState::BusOff,
            _ if state.listen_only => BusState::ListenOnly,
            other => other.into(),
        })
    }

    /// [`BusState::Active`] also ends an injected error state.
    fn set_state(&self, new: BusState) -> Result<()> {
        let listen_only = match new {
            BusState::Active => false,
            BusState::ListenOnly => true,
            _ => {
                return Err(Error::new(
                    ErrorKind::Unsupported,
                    format!("a bus can't be put in state {new:?}"),
                ));
            }
        };
        let mut state = lock(&self.endpoint.state);
        state.listen_only = listen_only;
        state.controller = ControllerState::Active;
        Ok(())
    }
}

/// How long a frame takes on the wire, including the space after it, without the stuff
/// bits that depend on its content.
fn wire_time(frame: &Frame, bitrate: u32, data_bitrate: u32) -> Duration {
    // Identifier and format bits an extended frame has on top of a standard one.
    let extended = |classic: u64, fd: u64| match frame.id() {
        Some(Id::Extended(_)) => (classic, fd),
        _ => (0, 0),
    };
    let data = 8 * frame.len() as u64;
    // Bits at the nominal bitrate, and bits at the data bitrate.
    let (nominal, fast) = match frame {
        Frame::Data(_) => (47 + extended(20, 0).0 + data, 0),
        Frame::Remote(_) => (47 + extended(20, 0).0, 0),
        Frame::Fd(fd) => {
            // Start to BRS, then acknowledgement to intermission.
            let arbitration = 17 + extended(0, 19).1 + 12;
            // ESI, DLC, data, stuff count, CRC with its fixed stuff bits, delimiter.
            let crc = if fd.len() <= 16 { 17 + 6 } else { 21 + 7 };
            let rest = 1 + 4 + data + 4 + crc + 1;
            if fd.brs() {
                (arbitration, rest)
            } else {
                (arbitration + rest, 0)
            }
        }
        // Approximate: the header and both CRCs, with one fixed stuff bit in ten.
        Frame::Xl(_) => (32, (108 + data) * 11 / 10),
        _ => (0, 0),
    };
    let nanos = |bits: u64, rate: u32| bits * 1_000_000_000 / u64::from(rate.max(1));
    Duration::from_nanos(nanos(nominal, bitrate) + nanos(fast, data_bitrate))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DataFrame, FdFrame, RemoteFrame, TimestampSource, id};

    const SOON: Option<Duration> = Some(Duration::from_secs(2));
    const NOW: Option<Duration> = Some(Duration::ZERO);

    fn frame(n: u8) -> Frame {
        DataFrame::new(id::standard(0x100).unwrap(), &[n])
            .unwrap()
            .into()
    }

    fn fd_frame() -> Frame {
        FdFrame::new(id::standard(1).unwrap(), &[0; 64])
            .unwrap()
            .into()
    }

    fn open(channel: &str) -> VirtualBus {
        VirtualBus::open(VirtualConfig::new(channel)).unwrap()
    }

    #[test]
    fn channels_are_separate_and_listed_while_open() {
        let (a, b, other) = (open("sep-1"), open("sep-1"), open("sep-2"));
        a.send(&frame(1), None).unwrap();
        let msg = b.recv(NOW).unwrap().unwrap();
        assert_eq!(msg.channel, Some("sep-1".into()));
        assert!(other.recv(NOW).unwrap().is_none());
        assert!(VirtualBus::channels().contains(&"sep-1".to_owned()));
        drop((a, b));
        assert!(!VirtualBus::channels().contains(&"sep-1".to_owned()));
    }

    #[test]
    fn a_full_queue_drops_the_oldest() {
        let a = open("overflow");
        let b = VirtualBus::open(VirtualConfig {
            rx_queue_size: 2,
            ..VirtualConfig::new("overflow")
        })
        .unwrap();
        for n in 0..5 {
            a.send(&frame(n), None).unwrap();
        }
        assert_eq!(b.dropped(), 3);
        assert_eq!(b.stats().unwrap().rx_dropped, Some(3));
        assert_eq!(b.recv(NOW).unwrap().unwrap().frame, frame(3));
        assert_eq!(b.recv(NOW).unwrap().unwrap().frame, frame(4));
        assert!(b.recv(NOW).unwrap().is_none());
    }

    #[test]
    fn protocol_mismatch() {
        let classic = open("mismatch");
        let fd = VirtualBus::open(VirtualConfig {
            protocol: Protocol::Fd,
            ..VirtualConfig::new("mismatch")
        })
        .unwrap();
        let err = classic.send(&fd_frame(), None).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
        fd.send(&fd_frame(), None).unwrap();
        let Frame::Error(e) = classic.recv(NOW).unwrap().unwrap().frame else {
            panic!("a classic bus received an FD frame");
        };
        assert_eq!(e.protocol_violation, Some(ProtocolViolation::Form));
    }

    #[test]
    fn injected_errors_change_the_state() {
        let (app, network) = (open("inject"), open("inject"));
        let passive =
            ErrorFrame::new(ErrorClass::CONTROLLER).with_controller_state(ControllerState::Passive);
        network.inject_error(passive);
        assert_eq!(app.recv(NOW).unwrap().unwrap().frame, passive.into());
        assert_eq!(app.state().unwrap(), BusState::Passive);
        assert_eq!(network.state().unwrap(), BusState::Active);

        network.inject_error(ErrorFrame::new(ErrorClass::BUS_OFF));
        assert!(app.recv(NOW).unwrap().is_some());
        let err = app.send(&frame(1), None).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Operation);
        network.send(&frame(1), None).unwrap();
        assert!(app.recv(NOW).unwrap().is_none());

        app.set_state(BusState::Active).unwrap();
        app.send(&frame(2), None).unwrap();
        assert_eq!(network.recv(NOW).unwrap().unwrap().frame, frame(2));
    }

    #[test]
    fn listen_only_receives_but_does_not_send() {
        let (a, b) = (open("listen"), open("listen"));
        a.set_state(BusState::ListenOnly).unwrap();
        assert_eq!(a.state().unwrap(), BusState::ListenOnly);
        assert!(a.send(&frame(1), None).is_err());
        b.send(&frame(1), None).unwrap();
        assert!(a.recv(NOW).unwrap().is_some());
        assert_eq!(
            a.set_state(BusState::BusOff).unwrap_err().kind(),
            ErrorKind::Unsupported
        );
    }

    #[test]
    fn timestamps_are_kept_only_when_asked() {
        let old = Timestamp::from_nanos(42, TimestampSource::Hardware);
        for keep in [false, true] {
            let a = VirtualBus::open(VirtualConfig {
                preserve_timestamps: keep,
                ..VirtualConfig::new("stamps")
            })
            .unwrap();
            let b = open("stamps");
            a.send_message(&Message::new(frame(1), old)).unwrap();
            let got = b.recv(NOW).unwrap().unwrap().timestamp;
            assert_eq!(got == old, keep);
        }
    }

    #[test]
    fn frame_lengths() {
        let us = |f: &Frame| wire_time(f, 1_000_000, 4_000_000).as_nanos();
        let (std, ext) = (id::standard(1).unwrap(), id::extended(1).unwrap());
        // The well-known lengths without stuffing: 47 + 8n and 67 + 8n bits.
        assert_eq!(us(&DataFrame::new(std, &[0; 8]).unwrap().into()), 111_000);
        assert_eq!(us(&DataFrame::new(ext, &[0; 8]).unwrap().into()), 131_000);
        assert_eq!(us(&RemoteFrame::new(std, 8).unwrap().into()), 47_000);
        // 29 arbitration bits, and 550 more that BRS speeds up.
        let fd = FdFrame::new(std, &[0; 64]).unwrap();
        assert_eq!(us(&fd.into()), 579_000);
        assert_eq!(us(&fd.with_brs(true).into()), 29_000 + 137_500);
    }

    #[test]
    fn simulated_frames_arrive_one_after_another() {
        let slow = || {
            VirtualBus::open(VirtualConfig {
                bitrate: Some(1_000),
                simulate_timing: true,
                ..VirtualConfig::new("timing")
            })
            .unwrap()
        };
        let (a, b, c) = (slow(), slow(), open("timing"));
        let start = Instant::now();
        a.send(&frame(1), None).unwrap(); // 55 bits, so 55 ms
        b.send(&frame(2), None).unwrap();
        assert!(c.recv(NOW).unwrap().is_none());
        let first = c.recv(SOON).unwrap().unwrap();
        assert!(start.elapsed() >= Duration::from_millis(55));
        let second = c.recv(SOON).unwrap().unwrap();
        assert!(start.elapsed() >= Duration::from_millis(110));
        assert_eq!((first.frame, second.frame), (frame(1), frame(2)));
        assert!(second.timestamp > first.timestamp);
    }

    #[test]
    fn options() {
        let parse = |c: BusConfig| VirtualConfig::try_from(&c);
        let base = BusConfig::virtual_("");
        assert_eq!(
            parse(base.clone()).unwrap(),
            VirtualConfig::new(DEFAULT_CHANNEL)
        );
        let c = parse(
            base.clone()
                .with_extra("protocol", "CAN_FD")
                .with_extra("rx_queue_size", 10),
        )
        .unwrap();
        assert_eq!((c.protocol, c.rx_queue_size), (Protocol::Fd, 10));
        assert!(parse(base.clone().with_extra("protocol", "can")).is_err());
        assert!(parse(base.clone().with_extra("rx_queue_size", -1)).is_err());
        let fd = BusConfig {
            fd: Some(crate::FdConfig::default()),
            ..base.clone()
        };
        assert_eq!(parse(fd.clone()).unwrap().protocol, Protocol::Fd);
        assert!(parse(fd.with_extra("protocol", "classic")).is_err());
        assert!(base.with_extra("simulate_timing", true).open().is_err());
    }
}
