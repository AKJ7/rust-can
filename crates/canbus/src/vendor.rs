//! What the backends for vendor libraries share: taking turns at receiving, retrying
//! sends, clocks, and bit timings.

use std::ops::BitOr;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant, SystemTime};

use crate::frame::len_to_dlc;
use crate::{
    BitTiming, BitTimingFd, Bus, BusConfig, BusInfo, BusState, BusStats, Capabilities,
    ControllerState, CyclicTask, DataFrame, Error, ErrorClass, ErrorFrame, ErrorKind, FdFrame,
    Filter, Frame, IdExt as _, Message, Options, Protocol, ProtocolViolation, RemoteFrame, Result,
    SoftwareFilters, Timestamp, TimestampSource, Timing, id,
};

/// python-can's default for these backends.
pub(crate) const DEFAULT_BITRATE: u32 = 500_000;
/// Where bits are sampled when only a CAN FD bitrate is given: `CiA`'s recommendation.
const FD_SAMPLE_POINT: f64 = 80.0;
/// The same for classic CAN. The vendors' own timings are close to it.
const SAMPLE_POINT: f64 = 87.5;

/// The longest wait before looking at the driver again, in case it doesn't signal that
/// the adapter was unplugged.
const MAX_WAIT: Duration = Duration::from_secs(1);
/// The same after [`Reading::Unsure`].
const UNSURE_WAIT: Duration = Duration::from_millis(10);
/// How long to wait before trying again when the transmit queue is full. The drivers have
/// no event for when it has room.
const QUEUE_FULL_PAUSE: Duration = Duration::from_millis(1);

/// How long to go on sending when the library doesn't say why it doesn't.
const UNKNOWN_REASON_LIMIT: Duration = Duration::from_secs(2);

pub(crate) fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// What reading the driver's queue gave.
#[derive(Debug)]
pub(crate) enum Reading<M = Message> {
    Message(M),
    /// A message, but others before it were lost.
    #[cfg_attr(not(any(feature = "kvaser", feature = "vector")), allow(dead_code))]
    AfterLoss(M),
    /// Nothing, but messages were lost. With the error that says so.
    #[allow(dead_code)] // depends on the backends
    Lost(Error),
    /// Something that is not for the program. There may be more.
    #[cfg_attr(
        not(any(feature = "pcan", feature = "vector", feature = "kvaser_mac")),
        allow(dead_code)
    )]
    Skip,
    /// Nothing is waiting.
    Empty,
    /// The driver gave no message, but didn't say that there is none.
    #[cfg_attr(not(feature = "pcan"), allow(dead_code))]
    Unsure,
}

/// Lets one thread at a time receive from the driver, while others wait for their turn
/// no longer than they would for a message. Otherwise, one thread could take the event
/// for a frame that another one waits for.
#[derive(Debug)]
pub(crate) struct Receiver<M = Message> {
    state: Mutex<ReceiverState<M>>,
    free: Condvar,
    /// How often messages were lost.
    overruns: AtomicU64,
}

#[derive(Debug)]
struct ReceiverState<M> {
    busy: bool,
    /// Read, but reported as lost messages first.
    pending: Option<M>,
}

impl<M> Default for Receiver<M> {
    fn default() -> Self {
        Self {
            state: Mutex::new(ReceiverState {
                busy: false,
                pending: None,
            }),
            free: Condvar::new(),
            overruns: AtomicU64::new(0),
        }
    }
}

struct Turn<'a, M>(&'a Receiver<M>);

impl<M> Drop for Turn<'_, M> {
    fn drop(&mut self) {
        lock(&self.0.state).busy = false;
        self.0.free.notify_one();
    }
}

impl<M> Receiver<M> {
    /// Receives the next message. `read` waits for a message no longer than it is told,
    /// and is only called by one thread at a time.
    pub(crate) fn recv(
        &self,
        timeout: Option<Duration>,
        mut read: impl FnMut(Duration) -> Result<Reading<M>>,
    ) -> Result<Option<M>> {
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let Some(_turn) = self.turn(deadline) else {
            return Ok(None);
        };
        self.next(deadline, &mut read)
    }

    /// Receives as `Bus::recv_batch` does, with `read` as for [`Receiver::recv`]. The turn is
    /// kept until the end.
    #[allow(dead_code)] // depends on the backends
    pub(crate) fn recv_batch(
        &self,
        messages: &mut Vec<M>,
        max: usize,
        timeout: Option<Duration>,
        mut read: impl FnMut(Duration) -> Result<Reading<M>>,
    ) -> Result<usize> {
        let mut deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let Some(_turn) = self.turn(deadline) else {
            return Ok(0);
        };
        for count in 0..max {
            match self.next(deadline, &mut read)? {
                Some(msg) => messages.push(msg),
                None => return Ok(count),
            }
            if count == 0 {
                // From now on, only what is there.
                deadline = Some(Instant::now());
            }
        }
        Ok(max)
    }

    /// For drivers that tell when messages are lost.
    #[allow(dead_code)] // depends on the backends
    pub(crate) fn stats(&self) -> BusStats {
        BusStats::new().with_rx_overruns(self.overruns.load(Ordering::Relaxed))
    }

    /// The next message, for the thread whose turn it is.
    fn next(
        &self,
        deadline: Option<Instant>,
        read: &mut impl FnMut(Duration) -> Result<Reading<M>>,
    ) -> Result<Option<M>> {
        if let Some(msg) = lock(&self.state).pending.take() {
            return Ok(Some(msg));
        }
        // The driver may have signalled only once for several messages, so look first.
        let mut wait = Duration::ZERO;
        loop {
            let longest = match read(wait)? {
                Reading::Message(msg) => return Ok(Some(msg)),
                Reading::AfterLoss(msg) => {
                    lock(&self.state).pending = Some(msg);
                    self.overruns.fetch_add(1, Ordering::Relaxed);
                    return Err(messages_lost());
                }
                Reading::Lost(error) => {
                    self.overruns.fetch_add(1, Ordering::Relaxed);
                    return Err(error);
                }
                Reading::Skip => {
                    wait = Duration::ZERO;
                    continue;
                }
                Reading::Empty => MAX_WAIT,
                Reading::Unsure => UNSURE_WAIT,
            };
            wait = match deadline {
                Some(d) => d.saturating_duration_since(Instant::now()).min(longest),
                None => longest,
            };
            if wait.is_zero() {
                return Ok(None);
            }
        }
    }

    fn turn(&self, deadline: Option<Instant>) -> Option<Turn<'_, M>> {
        let mut state = lock(&self.state);
        while state.busy {
            state = if let Some(deadline) = deadline {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return None;
                }
                self.free
                    .wait_timeout(state, remaining)
                    .unwrap_or_else(PoisonError::into_inner)
                    .0
            } else {
                self.free
                    .wait(state)
                    .unwrap_or_else(PoisonError::into_inner)
            };
        }
        state.busy = true;
        Some(Turn(self))
    }
}

/// How long to wait before looking again, for drivers that can't wait for a message.
const POLL_PAUSE: Duration = Duration::from_millis(1);

/// What a `read` for [`Receiver::recv`] returns when a driver without an event had nothing.
/// It must not hold the driver's lock, so that others can send meanwhile.
pub(crate) fn nothing_yet<M>(wait: Duration) -> Reading<M> {
    if !wait.is_zero() {
        thread::sleep(wait.min(POLL_PAUSE));
    }
    Reading::Empty
}

/// The option `poll_interval`: how many seconds to wait before looking for messages again.
pub(crate) fn poll_interval(options: &mut Options<'_>, default: Duration) -> Result<Duration> {
    let Some(text) = options.string("poll_interval") else {
        return Ok(default);
    };
    let seconds = text.trim().parse().ok();
    let interval = seconds.and_then(|s| Duration::try_from_secs_f64(s).ok());
    interval.filter(|i| !i.is_zero()).ok_or_else(|| {
        Error::new(
            ErrorKind::InvalidInput,
            format!("`poll_interval` must be a number of seconds, not `{text}`"),
        )
    })
}

/// The error frame for a violation of the protocol.
pub(crate) fn violation(violation: ProtocolViolation) -> ErrorFrame {
    let class = match violation {
        ProtocolViolation::Ack => ErrorClass::NO_ACK | ErrorClass::PROTOCOL,
        _ => ErrorClass::PROTOCOL,
    };
    ErrorFrame::new(class | ErrorClass::BUS_ERROR).with_protocol_violation(violation)
}

/// The error frame for a new state of the controller.
pub(crate) fn new_state(state: ControllerState) -> ErrorFrame {
    let class = match state {
        ControllerState::BusOff => ErrorClass::BUS_OFF | ErrorClass::CONTROLLER,
        _ => ErrorClass::CONTROLLER,
    };
    ErrorFrame::new(class).with_controller_state(state)
}

/// The error for messages the driver had no room for.
pub(crate) fn messages_lost() -> Error {
    Error::new(
        ErrorKind::Operation,
        "messages were lost because the receive queue was full",
    )
}

/// The error for listen-only mode without the right to configure the controller. Going on
/// in normal mode would disturb a bus that the program only wants to watch.
#[cfg_attr(not(any(feature = "kvaser", feature = "vector")), allow(dead_code))]
pub(crate) fn cannot_listen(why: &str) -> Error {
    Error::new(
        ErrorKind::Initialization,
        format!("can't open the bus in listen-only mode: {why}"),
    )
}

/// The error for sending in listen-only mode.
pub(crate) fn listening_only() -> Error {
    Error::new(ErrorKind::Operation, "the bus is in listen-only mode")
}

/// Sends with `attempt`, which returns whether there was room in the transmit queue,
/// until the timeout runs out.
pub(crate) fn send(
    timeout: Option<Duration>,
    mut attempt: impl FnMut() -> Result<bool>,
) -> Result<()> {
    let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
    while !attempt()? {
        if deadline.is_some_and(|d| Instant::now() >= d) {
            return Err(Error::new(
                ErrorKind::Timeout,
                "the transmit queue stayed full",
            ));
        }
        thread::sleep(QUEUE_FULL_PAUSE);
    }
    Ok(())
}

/// Nanoseconds since 1970.
pub(crate) fn wall_clock() -> u64 {
    Timestamp::from(SystemTime::now()).as_nanos()
}

/// Turns an adapter's clock into the time of day, by what both said at one moment.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Clock {
    /// Nanoseconds since 1970.
    wall: u64,
    /// What the adapter's clock said then, in nanoseconds.
    adapter: u64,
}

impl Clock {
    pub(crate) fn new(wall: u64, adapter: u64) -> Self {
        Self { wall, adapter }
    }

    /// Compares the clocks now. `read` returns the adapter's, in nanoseconds.
    #[cfg_attr(not(any(feature = "kvaser", feature = "vector")), allow(dead_code))]
    pub(crate) fn compare(read: impl FnOnce() -> Result<u64>) -> Result<Self> {
        let before = wall_clock();
        let adapter = read()?;
        // Reading it can take a trip over USB.
        let wall = before + wall_clock().saturating_sub(before) / 2;
        Ok(Self::new(wall, adapter))
    }

    pub(crate) fn timestamp(&self, adapter: u64) -> Timestamp {
        let wall = if adapter >= self.adapter {
            self.wall.saturating_add(adapter - self.adapter)
        } else {
            self.wall.saturating_sub(self.adapter - adapter)
        };
        Timestamp::from_nanos(wall, TimestampSource::Hardware)
    }
}

/// A frame's fields, as drivers have them.
#[derive(Debug)]
#[allow(clippy::struct_excessive_bools)] // they are flags
pub(crate) struct RawFrame<'a> {
    pub(crate) id: u32,
    pub(crate) extended: bool,
    pub(crate) remote: bool,
    pub(crate) fd: bool,
    pub(crate) brs: bool,
    pub(crate) esi: bool,
    /// In bytes; for a remote frame, the number asked for.
    pub(crate) len: usize,
    pub(crate) data: &'a [u8],
}

impl RawFrame<'_> {
    pub(crate) fn build(&self) -> Result<Frame> {
        // Some drivers use the bits above the identifier for flags.
        let id = if self.extended {
            id::extended(self.id & 0x1FFF_FFFF)
        } else {
            #[allow(clippy::cast_possible_truncation)] // masked
            id::standard((self.id & 0x7FF) as u16)
        }?;
        if self.fd {
            let data = &self.data[..self.len.min(self.data.len())];
            let frame = FdFrame::new(id, data)?;
            return Ok(frame.with_brs(self.brs).with_esi(self.esi).into());
        }
        // A classic frame may say 9 to 15, which means 8.
        let len = self.len.min(8);
        if self.remote {
            #[allow(clippy::cast_possible_truncation)] // at most 8
            return Ok(RemoteFrame::new(id, len as u8)?.into());
        }
        Ok(DataFrame::new(id, &self.data[..len])?.into())
    }
}

/// A frame to send, with its fields as drivers want them.
#[allow(clippy::struct_excessive_bools)] // they are flags
pub(crate) struct Outgoing {
    pub(crate) id: u32,
    pub(crate) extended: bool,
    pub(crate) remote: bool,
    pub(crate) fd: bool,
    pub(crate) brs: bool,
    pub(crate) esi: bool,
    /// In bytes; for a remote frame, the number asked for.
    pub(crate) len: u8,
    pub(crate) dlc: u8,
    /// Followed by zeros.
    pub(crate) data: [u8; 64],
}

impl Outgoing {
    /// `BusInfo::check_send` made sure that the frame is no longer than 64 bytes.
    pub(crate) fn new(frame: &Frame) -> Self {
        let bytes = frame.data();
        let mut data = [0; 64];
        data[..bytes.len()].copy_from_slice(bytes);
        let (fd, brs, esi) = match frame {
            Frame::Fd(f) => (true, f.brs(), f.esi()),
            _ => (false, false, false),
        };
        let (remote, len, dlc) = match frame {
            Frame::Remote(f) => (true, f.dlc(), f.dlc()),
            _ => (
                false,
                u8::try_from(bytes.len()).unwrap_or(64),
                len_to_dlc(bytes.len()).unwrap_or(15),
            ),
        };
        Self {
            id: frame.id().map_or(0, |id| id.as_raw()),
            extended: frame.id().is_some_and(|id| id.is_extended()),
            remote,
            fd,
            brs,
            esi,
            len,
            dlc,
            data,
        }
    }

    /// The first eight bytes, for a classic frame.
    pub(crate) fn classic_data(&self) -> [u8; 8] {
        let mut data = [0; 8];
        data.copy_from_slice(&self.data[..8]);
        data
    }
}

/// What the configurations of these backends have in common.
pub(crate) struct Basics {
    pub(crate) fd: bool,
    pub(crate) bitrate: u32,
    pub(crate) data_bitrate: Option<u32>,
    pub(crate) timing: Option<Timing>,
    pub(crate) own_messages: bool,
    /// From the option `listen_only`, or `state`, which python-can calls it.
    pub(crate) listen_only: bool,
    pub(crate) library: Option<PathBuf>,
}

impl Basics {
    pub(crate) fn new(config: &BusConfig, options: &mut Options<'_>) -> Result<Self> {
        check_timing(config)?;
        let state = options.string("state").unwrap_or_default();
        let passive = match state.to_ascii_lowercase().as_str() {
            "" | "active" => false,
            "passive" => true,
            _ => {
                return Err(Error::new(
                    ErrorKind::InvalidInput,
                    format!("`state` must be active or passive, not `{state}`"),
                ));
            }
        };
        Ok(Self {
            fd: config.is_fd(),
            bitrate: config.nominal_bitrate().unwrap_or(DEFAULT_BITRATE),
            data_bitrate: config.data_bitrate(),
            timing: config.timing,
            own_messages: config.receive_own_messages,
            listen_only: options.bool("listen_only")?.unwrap_or(false) || passive,
            library: library_option(options),
        })
    }

    /// Refuses what adapters can't do. `what` is the subject of a sentence.
    pub(crate) fn refuse(
        &self,
        what: &str,
        fd: bool,
        timing: bool,
        listen_only: bool,
    ) -> Result<()> {
        let missing = if fd && self.fd {
            "CAN FD"
        } else if timing && self.timing.is_some() {
            "a `timing`, only bitrates"
        } else if listen_only && self.listen_only {
            "a listen-only mode"
        } else {
            return Ok(());
        };
        let message = format!("{what} has no way to set {missing}");
        Err(Error::new(ErrorKind::Unsupported, message))
    }

    pub(crate) fn info(
        &self,
        interface: &'static str,
        channel: impl Into<String>,
        capabilities: Capabilities,
    ) -> BusInfo {
        let protocol = if self.fd {
            Protocol::Fd
        } else {
            Protocol::Classic
        };
        let mut info = BusInfo::new(interface, channel, protocol)
            .with_bitrate(self.bitrate)
            .with_capabilities(capabilities);
        info.capabilities.set(Capabilities::FD, self.fd);
        if self.fd {
            info.data_bitrate = Some(self.data_bitrate.unwrap_or(self.bitrate));
        }
        info
    }
}

/// The bits whose conditions are true.
pub(crate) fn flags<T: Copy + Default + BitOr<Output = T>>(all: &[(bool, T)]) -> T {
    let set = all.iter().filter(|(on, _)| *on);
    set.fold(T::default(), |flags, (_, bit)| flags | *bit)
}

/// A bitrate that has to be one of those in a list, and what the list has for it.
pub(crate) fn listed<T: Copy>(rates: &[(u32, T)], bitrate: u32) -> Result<T> {
    let found = rates.iter().find(|(rate, _)| *rate == bitrate);
    found.map(|(_, value)| *value).ok_or_else(|| {
        let rates: Vec<String> = rates.iter().map(|(rate, _)| rate.to_string()).collect();
        Error::new(
            ErrorKind::InvalidInput,
            format!(
                "the adapter can't do {bitrate} bit/s, only {}",
                rates.join(", ")
            ),
        )
    })
}

/// What a backend does with its library. [`DriverBus`] does the rest.
pub(crate) trait Driver: Send + Sync {
    /// Whether `write` knows that the queue is full. If the library only says that it didn't
    /// send, it can also be for good, so that sending without a timeout must give up too.
    const KNOWS_WHY: bool = true;

    /// Whether `read` reports lost messages, with [`Reading::AfterLoss`] or [`Reading::Lost`].
    const TELLS_LOSSES: bool = false;

    /// Hands over a frame. `false` means that there was no room for it.
    fn write(&self, frame: &Outgoing) -> Result<bool>;

    /// See [`Receiver::recv`]. Messages without a channel get that of the bus.
    fn read(&self, wait: Duration) -> Result<Reading>;

    fn state(&self) -> Result<BusState> {
        Ok(BusState::Active)
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        Err(Error::new(
            ErrorKind::Unsupported,
            format!("the library can't change the state to {state:?}"),
        ))
    }

    fn flush(&self) -> Result<()> {
        Ok(())
    }

    /// Whether the adapter now only lets through what the filters do.
    fn filter(&self, filters: &[Filter]) -> Result<bool> {
        let _ = filters;
        Ok(false)
    }

    fn periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        let _ = (frames, period, duration);
        Ok(None)
    }
}

/// A bus on a [`Driver`].
pub(crate) struct DriverBus<D> {
    info: BusInfo,
    listen_only: bool,
    driver: D,
    receiver: Receiver,
    filters: SoftwareFilters,
}

impl<D: Driver> DriverBus<D> {
    pub(crate) fn new(info: BusInfo, listen_only: bool, driver: D) -> Self {
        Self {
            info,
            listen_only,
            driver,
            receiver: Receiver::default(),
            filters: SoftwareFilters::new(),
        }
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let channel = |msg: Message| match msg.channel {
            Some(_) => msg,
            None => msg.with_channel(self.info.channel.as_str()),
        };
        Ok(match self.driver.read(wait)? {
            Reading::Message(msg) => Reading::Message(channel(msg)),
            Reading::AfterLoss(msg) => Reading::AfterLoss(channel(msg)),
            other => other,
        })
    }
}

impl<D: Driver> Bus for DriverBus<D> {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        if self.listen_only {
            return Err(listening_only());
        }
        let frame = Outgoing::new(frame);
        let timeout = timeout.or((!D::KNOWS_WHY).then_some(UNKNOWN_REASON_LIMIT));
        send(timeout, || self.driver.write(&frame))
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters
            .recv(timeout, |t| self.receiver.recv(t, |wait| self.read(wait)))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |m, max, t| {
                self.receiver.recv_batch(m, max, t, |wait| self.read(wait))
            })
    }

    fn stats(&self) -> Result<BusStats> {
        Ok(if D::TELLS_LOSSES {
            self.receiver.stats()
        } else {
            BusStats::new()
        })
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        let exact = self.driver.filter(filters)?;
        self.filters.set(filters, exact);
        Ok(())
    }

    fn state(&self) -> Result<BusState> {
        Ok(match self.driver.state()? {
            BusState::BusOff => BusState::BusOff,
            _ if self.listen_only => BusState::ListenOnly,
            state => state,
        })
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        self.driver.set_state(state)
    }

    fn flush_tx(&self) -> Result<()> {
        self.driver.flush()
    }

    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        if self.listen_only {
            return Err(listening_only());
        }
        for frame in frames {
            self.info.check_send(frame)?;
        }
        self.driver.periodic(frames, period, duration)
    }
}

/// The options every one of these backends has.
pub(crate) fn library_option(options: &mut Options<'_>) -> Option<PathBuf> {
    options.string("library").map(PathBuf::from)
}

/// Refuses a classic bit timing for a CAN FD bus.
pub(crate) fn check_timing(config: &BusConfig) -> Result<()> {
    if config.fd.is_some() && matches!(config.timing, Some(Timing::Classic(_))) {
        return Err(Error::new(
            ErrorKind::InvalidInput,
            "a CAN FD bus needs a bit timing for CAN FD, not a classic one",
        ));
    }
    Ok(())
}

fn no_timing(what: &str, e: crate::BitTimingError) -> Error {
    Error::new(ErrorKind::InvalidInput, format!("{what}: {e}")).with_source(e)
}

/// A classic timing for a clock the adapter has: the one given, or one for the bitrate.
pub(crate) fn classic_timing(
    timing: Option<&BitTiming>,
    bitrate: u32,
    clock: u32,
) -> Result<BitTiming> {
    match timing {
        Some(t) if t.f_clock() == clock => Ok(*t),
        Some(t) => t
            .recreate_with_f_clock(clock)
            .map_err(|e| no_timing(&format!("the timing doesn't work at {clock} Hz"), e)),
        None => BitTiming::from_sample_point(clock, bitrate, SAMPLE_POINT)
            .map_err(|e| no_timing(&format!("the adapter can't do {bitrate} bit/s"), e)),
    }
}

/// A CAN FD timing for one of the clocks the adapter has, the first that works: the one
/// given, or one for the bitrates.
pub(crate) fn fd_timing(
    timing: Option<&BitTimingFd>,
    bitrate: u32,
    data_bitrate: u32,
    clocks: &[u32],
) -> Result<BitTimingFd> {
    if let Some(t) = timing.filter(|t| clocks.contains(&t.f_clock())) {
        return Ok(*t);
    }
    let mut last = crate::BitTimingError::NoSolution;
    for &clock in clocks {
        let found = match timing {
            Some(t) => t.recreate_with_f_clock(clock),
            None => BitTimingFd::from_sample_point(
                clock,
                bitrate,
                FD_SAMPLE_POINT,
                data_bitrate,
                FD_SAMPLE_POINT,
            ),
        };
        match found {
            Ok(t) => return Ok(t),
            Err(e) => last = e,
        }
    }
    Err(no_timing(
        &format!("the adapter can't do {bitrate}/{data_bitrate} bit/s"),
        last,
    ))
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;

    use super::*;

    fn message(data: u8) -> Message {
        let frame = DataFrame::new(id::standard(1).unwrap(), &[data]).unwrap();
        Message::now(frame.into())
    }

    fn data(msg: Option<Message>) -> u8 {
        msg.unwrap().frame.data()[0]
    }

    #[test]
    fn a_loss_is_reported_before_the_next_message() {
        let receiver = Receiver::default();
        let mut readings = VecDeque::from([
            Reading::Skip,
            Reading::AfterLoss(message(1)),
            Reading::Unsure,
            Reading::Message(message(2)),
        ]);
        let mut recv = || {
            receiver.recv(Some(Duration::from_secs(1)), |_| {
                Ok(readings.pop_front().unwrap_or(Reading::Empty))
            })
        };
        assert_eq!(recv().unwrap_err().kind(), ErrorKind::Operation);
        assert_eq!(data(recv().unwrap()), 1);
        assert_eq!(data(recv().unwrap()), 2);
        assert_eq!(receiver.stats().rx_overruns, Some(1));
    }

    #[test]
    fn batches_end_at_a_loss() {
        let receiver = Receiver::default();
        let mut readings = VecDeque::from([
            Reading::Message(message(1)),
            Reading::Skip,
            Reading::Message(message(2)),
            Reading::AfterLoss(message(3)),
            Reading::Message(message(4)),
            Reading::Empty,
            Reading::Message(message(5)),
            Reading::Lost(messages_lost()),
        ]);
        let mut messages = Vec::new();
        let mut recv = |max| {
            receiver.recv_batch(&mut messages, max, Some(Duration::ZERO), |_| {
                Ok(readings.pop_front().unwrap_or(Reading::Empty))
            })
        };
        assert_eq!(recv(10).unwrap_err().kind(), ErrorKind::Operation);
        assert_eq!(recv(10).unwrap(), 2);
        assert_eq!(recv(1).unwrap(), 1);
        assert!(recv(1).is_err());
        assert_eq!(recv(1).unwrap(), 0);
        let messages: Vec<u8> = messages.into_iter().map(|m| data(Some(m))).collect();
        assert_eq!(messages, [1, 2, 3, 4, 5]);
        assert_eq!(receiver.stats().rx_overruns, Some(2));
    }

    #[test]
    fn waiting_for_a_turn_times_out() {
        let receiver = Receiver::default();
        let (entered, wait_entered) = std::sync::mpsc::channel();
        let (finish, wait_finish) = std::sync::mpsc::channel::<()>();
        let receiver = &receiver;
        thread::scope(|s| {
            s.spawn(move || {
                let got = receiver.recv(None, |_| {
                    entered.send(()).unwrap();
                    wait_finish.recv().unwrap();
                    Ok(Reading::Message(message(1)))
                });
                assert_eq!(data(got.unwrap()), 1);
            });
            wait_entered.recv().unwrap();
            let short = Some(Duration::from_millis(10));
            let got = receiver.recv(short, |_| panic!("two threads in the driver"));
            assert!(got.unwrap().is_none());
            finish.send(()).unwrap();
            let got = receiver.recv(None, |_| Ok(Reading::Message(message(2))));
            assert_eq!(data(got.unwrap()), 2);
        });
    }

    #[test]
    fn a_full_queue_times_out() {
        let mut tries = 0;
        send(None, || {
            tries += 1;
            Ok(tries == 3)
        })
        .unwrap();
        let err = send(Some(Duration::ZERO), || Ok(false)).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Timeout);
    }

    #[test]
    fn clocks() {
        let clock = Clock::new(1_000, 300);
        assert_eq!(clock.timestamp(350).as_nanos(), 1_050);
        assert_eq!(clock.timestamp(200).as_nanos(), 900);
        assert_eq!(clock.timestamp(0).as_nanos(), 700);
    }

    #[test]
    fn timings_from_bitrates() {
        for (nominal, data) in [
            (500_000, 2_000_000),
            (500_000, 500_000),
            (1_000_000, 8_000_000),
            (250_000, 5_000_000),
            (125_000, 1_000_000),
        ] {
            let t = fd_timing(None, nominal, data, &[80_000_000]).unwrap();
            assert_eq!((t.nom_bitrate(), t.data_bitrate()), (nominal, data));
        }
        let err = fd_timing(None, 500_000, 7_777_777, &[80_000_000]).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
        assert_eq!(
            classic_timing(None, 83_333, 8_000_000).unwrap().f_clock(),
            8_000_000
        );
        assert!(classic_timing(None, 3, 8_000_000).is_err());
    }
}
