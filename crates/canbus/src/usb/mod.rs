//! USB adapters with an open protocol. They need no vendor's library, and no libusb.
//!
//! | Interface and feature | Module | Adapters |
//! | --- | --- | --- |
//! | `gs_usb` | [`gs`] | candleLight, `CANable` with that firmware, and others that Linux's `gs_usb` driver knows |
//! | `cantact` | [`gs`] | `CANtact` and `CANtact` Pro |
//! | `canalystii` | [`canalyst`] | `CANalyst-II` |
//! | `panda` | [`panda`] | comma.ai's red panda, and the one in the comma three, 3X and four |
//!
//! Each module lists its options.
//!
//! # What they have in common
//!
//! - **A bus is one channel** of an adapter. A program can open several channels of the same
//!   adapter, but two programs can't share one.
//! - **On Linux**, a user needs permission to use the device, which a udev rule gives:
//!   `SUBSYSTEM=="usb", ATTR{idVendor}=="1d50", ATTR{idProduct}=="606f", TAG+="uaccess"`.
//!   Where the kernel has a driver for it, the adapter is a network interface, and
//!   `socketcan` is the backend to use.
//! - **On Windows**, the device needs the `WinUSB` driver. candleLight's firmware asks for it
//!   by itself; for others, [Zadig](https://zadig.akeo.ie) installs it.
// Each backend needs only a part of what they share.
#![cfg_attr(
    not(all(feature = "canalystii", feature = "gs_usb", feature = "panda")),
    allow(dead_code, unused_imports)
)]

#[cfg(feature = "canalystii")]
pub mod canalyst;
mod device;
#[cfg(any(feature = "gs_usb", feature = "cantact"))]
pub mod gs;
#[cfg(feature = "panda")]
pub mod panda;
#[cfg(test)]
mod sim;

#[cfg(feature = "usb2can")]
pub(crate) use device::serial_numbers;

use std::collections::BTreeMap;
use std::fmt;
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, Weak};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::wire::{Queue, is_timeout, lock};
use crate::{
    Bus, BusInfo, BusState, BusStats, Channel, Direction, Error, ErrorKind, Filter, Frame, Message,
    Result, SoftwareFilters, Timestamp,
};
use device::{Device, Found};

/// How long the receiving thread waits for data, after which it looks whether to stop.
const READ_TIMEOUT: Duration = Duration::from_millis(50);
/// For "forever", as there is no such USB timeout.
const VERY_LONG: Duration = Duration::from_secs(7 * 24 * 3600);

/// A channel that is open, as the receiving thread sees it.
struct Port {
    queue: Queue,
    channel: Channel,
    own_messages: bool,
}

impl Port {
    fn new(interface: &'static str, channel: impl Into<Channel>, own_messages: bool) -> Self {
        Self {
            queue: Queue::new(interface),
            channel: channel.into(),
            own_messages,
        }
    }

    fn received(&self, frame: Frame, time: Timestamp) {
        let msg = Message::new(frame, time).with_channel(self.channel.clone());
        self.queue.push(msg);
    }

    /// Something this bus sent, which is only reported if that was asked for.
    fn sent(&self, frame: Frame, time: Timestamp) {
        if self.own_messages {
            let msg = Message::new(frame, time)
                .with_channel(self.channel.clone())
                .with_direction(Direction::Tx);
            self.queue.push(msg);
        }
    }
}

/// What a backend does with an open channel.
trait Line: Send + Sync {
    fn port(&self) -> &Port;

    /// `None` if this can't be told.
    fn state(&self) -> Option<BusState> {
        None
    }

    /// Sends a frame that the bus can carry.
    fn send(&self, device: &dyn Device, frame: &Frame, timeout: Option<Duration>) -> Result<()>;

    fn set_state(&self, _device: &dyn Device, state: BusState) -> Result<()> {
        let message = format!("this adapter can't change its state to {state:?}");
        Err(Error::new(ErrorKind::Unsupported, message))
    }

    /// Takes the channel off the bus. The adapter may be gone.
    fn stop(&self, device: &dyn Device);
}

/// What a backend does with an adapter as a whole. `L` is its kind of [`Line`].
trait Driver<L>: Send {
    /// Receives once, for about [`READ_TIMEOUT`] at most.
    fn receive(&mut self, device: &dyn Device, lines: &Lines<L>) -> io::Result<()>;

    /// Is called after the last channel was closed.
    fn finish(&mut self, _device: &dyn Device) {}
}

/// The open channels by number.
type Lines<L> = Mutex<BTreeMap<u8, Arc<L>>>;

/// An adapter with at least one open channel.
struct Adapter<L: Line> {
    device: Arc<dyn Device>,
    lines: Arc<Lines<L>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl<L: Line + 'static> Adapter<L> {
    fn new(
        interface: &'static str,
        device: Arc<dyn Device>,
        mut driver: impl Driver<L> + 'static,
    ) -> Result<Self> {
        let lines = Arc::<Lines<L>>::default();
        let stop = Arc::<AtomicBool>::default();
        let thread = thread::Builder::new()
            .name(format!("canbus-{interface}"))
            .spawn({
                let (device, lines, stop) = (device.clone(), lines.clone(), stop.clone());
                move || {
                    while !stop.load(Ordering::Relaxed) {
                        match driver.receive(&*device, &lines) {
                            Ok(()) => {}
                            Err(e) if is_timeout(&e) => {}
                            Err(e) => {
                                for line in lock(&lines).values() {
                                    let why = format!("lost the connection to the adapter: {e}");
                                    line.port().queue.close(format!("{interface}: {why}"));
                                }
                                // Channels may still be opened, and then find out.
                                thread::sleep(READ_TIMEOUT);
                            }
                        }
                    }
                    driver.finish(&*device);
                }
            })
            .map_err(|e| {
                let message = format!("{interface}: can't start a thread: {e}");
                Error::new(ErrorKind::Initialization, message).with_source(e)
            })?;
        Ok(Self {
            device,
            lines,
            stop,
            thread: Some(thread),
        })
    }
}

impl<L: Line> Drop for Adapter<L> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// The adapters of one kind that this program has open, by what identifies them.
///
/// Locked while opening and closing, so that an adapter isn't opened again before it is
/// closed.
struct Shared<L: Line>(Mutex<Vec<(String, Weak<Adapter<L>>)>>);

impl<L: Line + 'static> Shared<L> {
    const fn new() -> Self {
        Self(Mutex::new(Vec::new()))
    }

    /// Opens channels of an adapter. `start` gets the adapter's lines to add its own, and
    /// has to undo what it did if it fails, except that.
    fn open<D: Driver<L> + 'static>(
        &'static self,
        interface: &'static str,
        found: &Found,
        driver: impl FnOnce(&dyn Device) -> Result<D>,
        start: impl FnOnce(&dyn Device, &Lines<L>, bool) -> Result<(u8, Arc<L>, BusInfo)>,
    ) -> Result<UsbBus> {
        let mut open = lock(&self.0);
        open.retain(|(_, adapter)| adapter.strong_count() > 0);
        let known = open.iter().find(|(key, _)| *key == found.key);
        let known = known.and_then(|(_, adapter)| adapter.upgrade());
        let first = known.is_none();
        let adapter = if let Some(adapter) = known {
            adapter
        } else {
            let device = found.open(interface)?;
            let driver = driver(&*device)?;
            let adapter = Arc::new(Adapter::new(interface, device, driver)?);
            open.push((found.key.clone(), Arc::downgrade(&adapter)));
            adapter
        };
        let before: Vec<u8> = lock(&adapter.lines).keys().copied().collect();
        match start(&*adapter.device, &adapter.lines, first) {
            Ok((number, line, info)) => Ok(UsbBus {
                info,
                filters: SoftwareFilters::new(),
                inner: Box::new(Opened {
                    shared: self,
                    adapter: Some(adapter),
                    number,
                    line,
                }),
            }),
            Err(e) => {
                lock(&adapter.lines).retain(|number, _| before.contains(number));
                Err(e)
            }
        }
    }
}

/// Hides which backend a bus is of.
trait Inner: Send + Sync {
    fn port(&self) -> &Port;
    fn state(&self) -> Option<BusState>;
    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()>;
    fn set_state(&self, state: BusState) -> Result<()>;
}

struct Opened<L: Line + 'static> {
    shared: &'static Shared<L>,
    /// `None` only while closing.
    adapter: Option<Arc<Adapter<L>>>,
    number: u8,
    line: Arc<L>,
}

impl<L: Line> Opened<L> {
    fn device(&self) -> Result<&dyn Device> {
        let adapter = self.adapter.as_ref();
        adapter
            .map(|a| &*a.device)
            .ok_or_else(|| Error::new(ErrorKind::Closed, "the bus is closed"))
    }
}

impl<L: Line> Inner for Opened<L> {
    fn port(&self) -> &Port {
        self.line.port()
    }

    fn state(&self) -> Option<BusState> {
        self.line.state()
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.line.send(self.device()?, frame, timeout)
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        self.line.set_state(self.device()?, state)
    }
}

impl<L: Line + 'static> Drop for Opened<L> {
    fn drop(&mut self) {
        let _open = lock(&self.shared.0);
        if let Some(adapter) = self.adapter.take() {
            lock(&adapter.lines).remove(&self.number);
            self.line.stop(&*adapter.device);
        }
    }
}

/// A channel of a USB adapter.
pub struct UsbBus {
    info: BusInfo,
    filters: SoftwareFilters,
    inner: Box<dyn Inner>,
}

impl fmt::Debug for UsbBus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("UsbBus")
            .field("info", &self.info)
            .finish_non_exhaustive()
    }
}

impl Bus for UsbBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        if self.state()? == BusState::ListenOnly {
            return Err(Error::new(
                ErrorKind::Operation,
                "a bus in listen-only mode can't send",
            ));
        }
        self.inner.port().queue.check_open()?;
        self.inner.send(frame, timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        let queue = &self.inner.port().queue;
        self.filters.recv(timeout, |t| queue.pop(t))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |m, max, t| {
                self.inner.port().queue.pop_batch(m, max, t)
            })
    }

    fn stats(&self) -> Result<BusStats> {
        Ok(self.inner.port().queue.stats())
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }

    fn state(&self) -> Result<BusState> {
        Ok(self.inner.state().unwrap_or(BusState::Active))
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        self.inner.set_state(state)
    }
}

/// An error of setting an adapter up.
fn setup_error(interface: &str, doing: &str, e: io::Error) -> Error {
    let message = format!("{interface}: {doing} failed: {e}");
    Error::new(ErrorKind::Initialization, message).with_source(e)
}

/// Sends the bytes of a frame, and closes the bus if the adapter is gone.
fn write_frame(
    device: &dyn Device,
    port: &Port,
    endpoint: Option<u8>,
    bytes: &[u8],
    timeout: Option<Duration>,
) -> Result<()> {
    // Zero could end it before it begins.
    let timeout = timeout.map_or(VERY_LONG, |t| t.max(Duration::from_millis(1)));
    device.write(endpoint, bytes, timeout).map_err(|e| {
        if is_timeout(&e) {
            return Error::new(ErrorKind::Timeout, "the adapter takes no more frames");
        }
        let why = format!("writing to the adapter failed: {e}");
        port.queue.close(why.clone());
        Error::new(ErrorKind::Closed, why).with_source(e)
    })
}

fn already_open(interface: &str, channel: &str) -> Error {
    Error::new(
        ErrorKind::Initialization,
        format!("{interface}: this program already has channel {channel} of the adapter open"),
    )
}

/// Reads little-endian numbers.
fn u32_at(bytes: &[u8], at: usize) -> Option<u32> {
    let bytes = bytes.get(at..at + 4)?;
    Some(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
}

/// An identifier from its number.
fn make_id(raw: u32, extended: bool) -> Option<crate::Id> {
    if extended {
        crate::id::extended(raw).ok()
    } else {
        crate::id::standard(u16::try_from(raw).ok()?).ok()
    }
}
