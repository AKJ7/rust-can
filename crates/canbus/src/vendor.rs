//! What the backends for vendor libraries share: taking turns at receiving, retrying
//! sends, clocks, and bit timings.

use std::path::PathBuf;
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant, SystemTime};

use crate::{
    BitTiming, BitTimingFd, BusConfig, DataFrame, Error, ErrorKind, FdFrame, Frame, Message,
    Options, RemoteFrame, Result, Timestamp, TimestampSource, Timing, id,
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
    /// Something that is not for the program. There may be more.
    #[cfg_attr(not(any(feature = "pcan", feature = "vector")), allow(dead_code))]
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
                    return Err(messages_lost());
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
