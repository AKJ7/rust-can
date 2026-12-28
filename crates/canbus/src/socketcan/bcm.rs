//! Periodic sending by the kernel's broadcast manager (`linux/can/bcm.h`).

use std::collections::HashMap;
use std::io;
use std::os::fd::{AsFd as _, OwnedFd};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, Weak};
use std::time::{Duration, Instant, SystemTime};

use super::{sys, wire};
use crate::{CyclicTask, Error, ErrorKind, Frame, Protocol, Result};

const TX_SETUP: u32 = 1;
const TX_DELETE: u32 = 2;

const SET_TIMER: u32 = 0x0001;
const START_TIMER: u32 = 0x0002;
const CAN_FD_FRAME: u32 = 0x0800;

/// The most frames in one task (`MAX_NFRAMES`).
const MAX_FRAMES: usize = 256;
/// The kernel refuses periods above 400 days. This leaves some room.
const MAX_PERIOD: Duration = Duration::from_secs(365 * 24 * 60 * 60);

/// Frames that a task sent until just now may still be on their way, by nanoseconds.
const GRACE: u64 = 10_000_000;
/// How long the frames of ended tasks are remembered, in nanoseconds: longer than they
/// wait in a receive buffer.
const MEMORY: u64 = 60_000_000_000;

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The time as the kernel stamps frames, in nanoseconds since the Unix epoch.
fn now() -> u64 {
    SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX))
}

/// A socket of the broadcast manager. Closing it ends its tasks.
#[derive(Debug)]
pub(super) struct BroadcastManager {
    shared: Arc<Shared>,
}

#[derive(Debug)]
struct Shared {
    socket: OwnedFd,
    state: Mutex<State>,
}

#[derive(Debug, Default)]
struct State {
    /// What tells the tasks of one socket apart.
    last_id: u32,
    own: OwnFrames,
}

/// The frames that tasks send, to recognize them when they are received: the kernel
/// delivers them as if another program had sent them.
#[derive(Debug, Default)]
struct OwnFrames(HashMap<Frame, Use>);

#[derive(Debug, Default)]
struct Use {
    /// How many tasks send it now.
    tasks: u32,
    /// When the last one stopped to, in the kernel's time.
    until: u64,
}

impl OwnFrames {
    fn add(&mut self, frames: &[Frame]) {
        for frame in frames {
            self.0.entry(frame.clone()).or_default().tasks += 1;
        }
    }

    fn remove(&mut self, frames: &[Frame], now: u64) {
        for frame in frames {
            if let Some(usage) = self.0.get_mut(frame) {
                usage.tasks = usage.tasks.saturating_sub(1);
                usage.until = now;
            }
        }
        self.0
            .retain(|_, u| u.tasks > 0 || u.until.saturating_add(MEMORY) > now);
    }

    fn contain(&self, frame: &Frame, received: u64) -> bool {
        self.0
            .get(frame)
            .is_some_and(|u| u.tasks > 0 || received <= u.until.saturating_add(GRACE))
    }
}

impl BroadcastManager {
    pub(super) fn open(interface: &str) -> io::Result<Self> {
        Ok(Self {
            shared: Arc::new(Shared {
                socket: sys::open_bcm(interface)?,
                state: Mutex::default(),
            }),
        })
    }

    /// Whether a task here sent a frame that was received at this time.
    pub(super) fn sent(&self, frame: &Frame, received: Option<u64>) -> bool {
        let state = lock(&self.shared.state);
        !state.own.0.is_empty() && state.own.contain(frame, received.unwrap_or_else(now))
    }

    /// Starts a task. `None` if the broadcast manager can't do it.
    pub(super) fn start(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> io::Result<Option<BcmTask>> {
        let fd = frames.first().map(Frame::protocol) == Some(Protocol::Fd);
        let mixed = frames
            .iter()
            .any(|f| (f.protocol() == Protocol::Fd) != fd || f.protocol() > Protocol::Fd);
        let count = match duration {
            // One frame at the start of each period that begins within the duration.
            Some(d) => u32::try_from(d.as_nanos().div_ceil(period.as_nanos().max(1))),
            None => Ok(0),
        };
        let (Ok(count), 1..=MAX_FRAMES, false) = (count, frames.len(), mixed) else {
            return Ok(None);
        };
        // It counts in microseconds.
        if period < Duration::from_micros(1) || period > MAX_PERIOD {
            return Ok(None);
        }

        let mut state = lock(&self.shared.state);
        state.last_id = state.last_id.wrapping_add(1);
        let head = Head {
            opcode: TX_SETUP,
            flags: SET_TIMER | START_TIMER | if fd { CAN_FD_FRAME } else { 0 },
            count: if duration.is_some() { count.max(1) } else { 0 },
            period,
            id: state.last_id,
        };
        // Before the first can arrive.
        state.own.add(frames);
        if let Err(e) = sys::send(self.shared.socket.as_fd(), &head.message(frames)) {
            state.own.remove(frames, now());
            return Err(e);
        }
        Ok(Some(BcmTask {
            shared: Arc::downgrade(&self.shared),
            id: head.id,
            fd,
            frames: frames.to_vec(),
            end: duration.and_then(|d| Instant::now().checked_add(d)),
            stopped: false,
        }))
    }
}

/// `struct bcm_msg_head`, as far as sending needs it.
struct Head {
    opcode: u32,
    flags: u32,
    /// How many frames to send; 0 for no end.
    count: u32,
    period: Duration,
    id: u32,
}

impl Head {
    /// The message with this head and these frames.
    fn message(&self, frames: &[Frame]) -> Vec<u8> {
        #[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)] // checked: a year
        let seconds = self.period.as_secs() as libc::c_long;
        let micros = libc::c_long::from(i32::try_from(self.period.subsec_micros()).unwrap_or(0));
        // With a count, the first interval is used that many times and then the second,
        // where zero means to stop. Without, only the second is used.
        let intervals = if self.count > 0 {
            [seconds, micros, 0, 0]
        } else {
            [0, 0, seconds, micros]
        };

        let mut bytes = Vec::new();
        for field in [self.opcode, self.flags, self.count] {
            bytes.extend(field.to_ne_bytes());
        }
        pad(&mut bytes, align_of::<libc::c_long>());
        for field in intervals {
            bytes.extend(field.to_ne_bytes());
        }
        bytes.extend(self.id.to_ne_bytes());
        #[allow(clippy::cast_possible_truncation)] // checked: at most 256
        bytes.extend((frames.len() as u32).to_ne_bytes());
        // The data in the frames is aligned to 8 bytes.
        pad(&mut bytes, 8);
        for (frame, size) in frames.iter().filter_map(wire::encode) {
            bytes.extend(&frame[..size]);
        }
        bytes
    }
}

fn pad(bytes: &mut Vec<u8>, align: usize) {
    bytes.resize(bytes.len().next_multiple_of(align), 0);
}

/// A task that the kernel runs.
#[derive(Debug)]
pub(super) struct BcmTask {
    /// Gone once the bus is closed.
    shared: Weak<Shared>,
    id: u32,
    fd: bool,
    frames: Vec<Frame>,
    end: Option<Instant>,
    stopped: bool,
}

impl BcmTask {
    fn head(&self, opcode: u32) -> Head {
        Head {
            opcode,
            flags: if self.fd { CAN_FD_FRAME } else { 0 },
            count: 0,
            period: Duration::ZERO,
            id: self.id,
        }
    }
}

fn failed(doing: &str, e: io::Error) -> Error {
    let error = Error::new(
        ErrorKind::Operation,
        format!("{doing} a periodic task failed: {e}"),
    );
    match e.raw_os_error() {
        Some(code) => error.with_code(code.into()),
        None => error,
    }
    .with_source(e)
}

impl CyclicTask for BcmTask {
    fn update(&mut self, frames: &[Frame]) -> Result<()> {
        let shared = self.shared.upgrade().filter(|_| self.is_running());
        let Some(shared) = shared else {
            return Err(Error::new(ErrorKind::Closed, "the periodic task has ended"));
        };
        let fits = |(new, old): (&Frame, &Frame)| new.protocol() == old.protocol();
        if frames.len() != self.frames.len() || !frames.iter().zip(&self.frames).all(fits) {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "an update needs as many frames as before, of the same protocols",
            ));
        }
        let mut state = lock(&shared.state);
        state.own.add(frames);
        // Without the timer flags, only the frames change.
        let message = self.head(TX_SETUP).message(frames);
        if let Err(e) = sys::send(shared.socket.as_fd(), &message) {
            state.own.remove(frames, now());
            return Err(failed("updating", e));
        }
        state.own.remove(&self.frames, now());
        self.frames = frames.to_vec();
        Ok(())
    }

    fn stop(&mut self) -> Result<()> {
        if std::mem::replace(&mut self.stopped, true) {
            return Ok(());
        }
        let Some(shared) = self.shared.upgrade() else {
            return Ok(());
        };
        let mut state = lock(&shared.state);
        let result = sys::send(shared.socket.as_fd(), &self.head(TX_DELETE).message(&[]));
        state.own.remove(&self.frames, now());
        match result {
            // The kernel deleted it, as the interface is gone.
            Err(e)
                if matches!(
                    e.raw_os_error(),
                    Some(libc::EINVAL | libc::ENOTCONN | libc::ENODEV)
                ) =>
            {
                Ok(())
            }
            result => result.map_err(|e| failed("stopping", e)),
        }
    }

    fn is_running(&self) -> bool {
        !self.stopped
            && self.shared.strong_count() > 0
            && self.end.is_none_or(|end| Instant::now() < end)
    }
}

impl Drop for BcmTask {
    fn drop(&mut self) {
        if let Err(e) = self.stop() {
            log::error!("{e}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DataFrame, id};

    fn frame(n: u8) -> Frame {
        DataFrame::new(id::standard(1).unwrap(), &[n])
            .unwrap()
            .into()
    }

    #[test]
    #[cfg(target_pointer_width = "64")]
    fn messages_are_laid_out_as_the_kernel_wants() {
        let head = Head {
            opcode: TX_SETUP,
            flags: 3,
            count: 5,
            period: Duration::from_millis(1500),
            id: 9,
        };
        let bytes = head.message(&[frame(1), frame(2)]);
        assert_eq!(bytes.len(), 56 + 2 * 16);
        assert_eq!(bytes[16..24], 1i64.to_ne_bytes());
        assert_eq!(bytes[24..32], 500_000i64.to_ne_bytes());
        assert_eq!(bytes[48..52], 9u32.to_ne_bytes());
        assert_eq!(bytes[52..56], 2u32.to_ne_bytes());
        assert_eq!(bytes[56 + 16 + 8], 2);
    }

    #[test]
    fn frames_stay_own_for_a_while() {
        let mut own = OwnFrames::default();
        own.add(&[frame(1), frame(1)]);
        own.add(&[frame(1)]);
        own.remove(&[frame(1), frame(1)], 100);
        assert!(own.contain(&frame(1), u64::MAX));
        assert!(!own.contain(&frame(2), 0));
        own.remove(&[frame(1)], 1_000);
        // Received late, but sent before the end.
        assert!(own.contain(&frame(1), 900));
        assert!(!own.contain(&frame(1), 1_001 + GRACE));
        own.remove(&[], 1_000 + MEMORY);
        assert!(own.0.is_empty());
    }
}
