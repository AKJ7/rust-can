//! The in-memory CAN bus behind the simulated vendor libraries.
//!
//! A simulated library exports a vendor's C functions and implements them with a
//! [`Port`] per open channel. Ports on the same channel hear each other, as adapters on
//! one cable do. What differs by vendor (error codes, structs, how the event is handed
//! out) stays in the simulator.
//!
//! Each simulated library has its own copy of this crate, so channels are shared within
//! one library only.

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError, Weak};
use std::time::{Duration, SystemTime};

use canbus_core::{ErrorClass, ErrorFrame, Frame, Protocol, ProtocolViolation};

mod controls;
mod event;
pub use controls::Controls;
pub use event::Event;
pub mod lin;
pub mod raw;
pub mod testing;

/// How to open a [`Port`].
#[derive(Debug, Clone, Copy)]
pub struct PortConfig {
    /// The newest protocol the port is set up for.
    pub protocol: Protocol,
    /// How many received frames the driver keeps.
    pub queue_size: usize,
    /// Whether the port receives what it sends, until [`Port::set_echo`].
    pub echo: bool,
    /// For drivers that open one adapter channel several times: which one this port
    /// belongs to. Ports of the same node only hear each other after
    /// [`Port::set_local_echo`].
    pub node: Option<u32>,
}

/// A frame in a port's receive queue.
#[derive(Debug, Clone)]
pub struct Received {
    /// The frame.
    pub frame: Frame,
    /// When it was sent.
    pub time: SystemTime,
    /// Whether this port sent it.
    pub own: bool,
    /// Whether another port of the same node sent it.
    pub local: bool,
}

/// Why a port refused to send.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refused {
    /// An FD frame on a classic port, or an error frame.
    Protocol,
    /// The controller is bus-off.
    BusOff,
    /// The port was taken off the bus with [`Port::set_online`].
    Offline,
}

#[derive(Debug)]
struct Shared {
    config: PortConfig,
    state: Mutex<State>,
    event: Event,
    arrived: Condvar,
}

#[derive(Debug, Default)]
#[allow(clippy::struct_excessive_bools)] // independent switches
struct State {
    queue: VecDeque<Received>,
    overrun: bool,
    bus_off: bool,
    offline: bool,
    echo: bool,
    local_echo: bool,
    /// An event the program gave the driver, by its handle.
    #[cfg(windows)]
    program_event: isize,
}

type Channels = BTreeMap<String, Vec<Weak<Shared>>>;
static CHANNELS: Mutex<Channels> = Mutex::new(BTreeMap::new());

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Shared {
    fn push(&self, received: Received) {
        let mut state = lock(&self.state);
        if state.offline || (received.own && !state.echo) || (received.local && !state.local_echo) {
            return;
        }
        if state.queue.len() >= self.config.queue_size {
            // As drivers do: the new frame is lost, and the next read says so.
            state.overrun = true;
            return;
        }
        state.queue.push_back(received);
        // Under the lock, so that it can't cross with the reset in `read`.
        self.event.set();
        #[cfg(windows)]
        event::set_raw(state.program_event);
        self.arrived.notify_all();
    }
}

/// One open channel of a simulated adapter.
#[derive(Debug)]
pub struct Port {
    channel: String,
    shared: Arc<Shared>,
}

impl Port {
    /// Opens a port on a channel.
    ///
    /// # Errors
    ///
    /// If the system can't create the receive event.
    pub fn open(channel: &str, config: PortConfig) -> std::io::Result<Self> {
        let shared = Arc::new(Shared {
            config,
            state: Mutex::new(State {
                echo: config.echo,
                ..State::default()
            }),
            event: Event::new()?,
            arrived: Condvar::new(),
        });
        lock(&CHANNELS)
            .entry(channel.to_owned())
            .or_default()
            .push(Arc::downgrade(&shared));
        Ok(Self {
            channel: channel.to_owned(),
            shared,
        })
    }

    /// Sends a frame to every other port on the channel.
    ///
    /// # Errors
    ///
    /// [`Refused`] if this port can't send it.
    pub fn send(&self, frame: &Frame) -> Result<(), Refused> {
        if matches!(frame, Frame::Error(_)) || frame.protocol() > self.shared.config.protocol {
            return Err(Refused::Protocol);
        }
        {
            let state = lock(&self.shared.state);
            if state.bus_off {
                return Err(Refused::BusOff);
            }
            if state.offline {
                return Err(Refused::Offline);
            }
        }
        let time = SystemTime::now();
        // Held throughout, so that every port sees the same order.
        let mut channels = lock(&CHANNELS);
        let ports = channels.entry(self.channel.clone()).or_default();
        ports.retain(|p| p.strong_count() > 0);
        for port in ports.iter().filter_map(Weak::upgrade) {
            let own = Arc::ptr_eq(&port, &self.shared);
            let node = self.shared.config.node;
            let local = !own && node.is_some() && node == port.config.node;
            let frame = if frame.protocol() > port.config.protocol {
                // What a classic controller makes of an FD frame.
                ErrorFrame::new(ErrorClass::PROTOCOL)
                    .with_protocol_violation(ProtocolViolation::Form)
                    .into()
            } else {
                frame.clone()
            };
            port.push(Received {
                frame,
                time,
                own,
                local,
            });
        }
        Ok(())
    }

    /// The next received frame. The event is signalled as long as there is one.
    pub fn read(&self) -> Option<Received> {
        let mut state = lock(&self.shared.state);
        let received = state.queue.pop_front();
        if state.queue.is_empty() {
            self.shared.event.reset();
        }
        received
    }

    /// Waits until there is a received frame. `false` means the timeout ran out.
    pub fn wait(&self, timeout: Duration) -> bool {
        let state = lock(&self.shared.state);
        let (state, _) = self
            .shared
            .arrived
            .wait_timeout_while(state, timeout, |s| s.queue.is_empty())
            .unwrap_or_else(PoisonError::into_inner);
        !state.queue.is_empty()
    }

    /// Puts a frame in this port's queue alone, such as an error only it saw.
    pub fn inject(&self, frame: impl Into<Frame>) {
        self.shared.push(Received {
            frame: frame.into(),
            time: SystemTime::now(),
            own: false,
            local: false,
        });
    }

    /// Goes on or off the bus. Ports start on it.
    pub fn set_online(&self, online: bool) {
        lock(&self.shared.state).offline = !online;
    }

    /// Whether to receive what this port sends.
    pub fn set_echo(&self, on: bool) {
        lock(&self.shared.state).echo = on;
    }

    /// Whether to receive what other ports of the same node send. Off at first.
    pub fn set_local_echo(&self, on: bool) {
        lock(&self.shared.state).local_echo = on;
    }

    /// Also signals an event of the program, by its handle; 0 for none. It must stay
    /// open until it is replaced.
    #[cfg(windows)]
    pub fn set_program_event(&self, handle: isize) {
        lock(&self.shared.state).program_event = handle;
    }

    /// Whether no received frame is waiting.
    pub fn is_empty(&self) -> bool {
        lock(&self.shared.state).queue.is_empty()
    }

    /// Whether frames were lost since the last call because the queue was full.
    pub fn take_overrun(&self) -> bool {
        std::mem::take(&mut lock(&self.shared.state).overrun)
    }

    /// Puts the controller in or out of bus-off.
    pub fn set_bus_off(&self, bus_off: bool) {
        lock(&self.shared.state).bus_off = bus_off;
    }

    /// Whether the controller is bus-off.
    pub fn is_bus_off(&self) -> bool {
        lock(&self.shared.state).bus_off
    }

    /// The receive event, for as long as the port is open.
    pub fn event(&self) -> &Event {
        &self.shared.event
    }
}

impl Drop for Port {
    fn drop(&mut self) {
        let mut channels = lock(&CHANNELS);
        if let Some(ports) = channels.get_mut(&self.channel) {
            ports.retain(|p| {
                p.strong_count() > 0 && !std::ptr::eq(p.as_ptr(), &raw const *self.shared)
            });
            if ports.is_empty() {
                channels.remove(&self.channel);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use canbus_core::{DataFrame, FdFrame, id};

    use super::*;

    const CLASSIC: PortConfig = PortConfig {
        protocol: Protocol::Classic,
        queue_size: 2,
        echo: false,
        node: None,
    };

    fn frame(data: u8) -> Frame {
        DataFrame::new(id::standard(1).unwrap(), &[data])
            .unwrap()
            .into()
    }

    #[test]
    fn a_full_queue_loses_the_newest() {
        let a = Port::open("overrun", CLASSIC).unwrap();
        let b = Port::open("overrun", CLASSIC).unwrap();
        for i in 0..3 {
            a.send(&frame(i)).unwrap();
        }
        assert!(b.take_overrun());
        assert!(!b.take_overrun());
        assert_eq!(b.read().unwrap().frame, frame(0));
        assert_eq!(b.read().unwrap().frame, frame(1));
        assert!(b.read().is_none());
        assert!(a.read().is_none());
    }

    #[test]
    fn protocols_and_bus_off() {
        let fd = PortConfig {
            protocol: Protocol::Fd,
            ..CLASSIC
        };
        let a = Port::open("protocols", fd).unwrap();
        let b = Port::open("protocols", CLASSIC).unwrap();
        let fd_frame: Frame = FdFrame::new(id::standard(1).unwrap(), &[1]).unwrap().into();
        a.send(&fd_frame).unwrap();
        assert!(matches!(b.read().unwrap().frame, Frame::Error(_)));
        assert_eq!(b.send(&fd_frame), Err(Refused::Protocol));
        b.set_bus_off(true);
        assert_eq!(b.send(&frame(1)), Err(Refused::BusOff));
    }

    #[test]
    fn nodes_and_the_bus() {
        let of = |node| PortConfig {
            node: Some(node),
            ..CLASSIC
        };
        let a = Port::open("nodes", of(1)).unwrap();
        let same = Port::open("nodes", of(1)).unwrap();
        let other = Port::open("nodes", of(2)).unwrap();
        a.send(&frame(1)).unwrap();
        assert!(same.read().is_none());
        assert!(!other.read().unwrap().local);
        same.set_local_echo(true);
        other.set_online(false);
        a.send(&frame(2)).unwrap();
        assert!(same.wait(Duration::ZERO));
        assert!(same.read().unwrap().local);
        assert!(!other.wait(Duration::from_millis(1)));
        assert_eq!(other.send(&frame(3)), Err(Refused::Offline));
        other.inject(frame(4));
        assert!(other.read().is_none());
    }
}
