//! [`Gmlan`]: a tester that asks one control unit.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::format;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;
use std::sync::{Mutex, PoisonError};
use std::time::Instant;

use canbus_core::{Bus, BusInfo, Direction, Filter, Frame, Id, IdExt as _, Message};
use canbus_isotp::{Address, Config, IsoTp};

use super::{GmlanAddress, GmlanDtc, GmlanStatus, Nrc, ProgrammedState, Service};
use crate::error::{Result, UdsError};
use crate::exchange::{Rules, Timing};
use crate::tester::{Present, Tester};
use crate::transport::Transport;

const PRESENT: Present = Present {
    request: &[Service::TESTER_PRESENT.0],
    answered: true,
};

const RULES: Rules = Rules {
    // To start programming, which was asked for before.
    silent: |request| matches!(request, [0xA5, 3, ..]),
    answers: |request, message| match (request, message) {
        ([service, ..], [0x7F, refused, _, ..]) => service == refused,
        ([service, about @ ..], [first, rest @ ..]) => {
            let repeated = match service {
                0x1A | 0x27 | 0x3B | 0xAE => 1,
                0x22 => 2,
                _ => 0,
            };
            *first == service.wrapping_add(0x40)
                && about.iter().take(repeated).eq(rest.iter().take(repeated))
        }
        _ => false,
    },
    refusal: |service, code| UdsError::Gmlan {
        service: Service(service),
        code: Nrc(code),
    },
};

/// How long to look for a message before looking for packets.
const POLL: Duration = Duration::from_millis(5);
/// Packets that nobody took. A control unit can send them for ever.
const MAX_PACKETS: usize = 1024;

/// Asks a control unit in GMLAN, blocking. It works like [`Client`](crate::Client), but a
/// refusal is an [`UdsError::Gmlan`].
///
/// ```no_run
/// use canbus_uds::gmlan::{Gmlan, GmlanAddress, GmlanStatus};
///
/// let bus = canbus::open("socketcan:can0".parse()?)?;
/// let engine = Gmlan::new(bus, GmlanAddress::powertrain(0)?)?;
/// println!("{}", String::from_utf8_lossy(&engine.read_data(0x90)?));
/// for dtc in engine.dtcs(GmlanStatus::CURRENT | GmlanStatus::HISTORY)? {
///     println!("{dtc}");
/// }
/// # Ok::<(), canbus::Error>(())
/// ```
#[derive(Debug)]
pub struct Gmlan<B: Bus = Box<dyn Bus>> {
    tester: Tester<Link<B>>,
}

impl<B: Bus> Gmlan<B> {
    /// Uses a bus for one control unit. This replaces its filters.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if the bus rejects the filters.
    pub fn new(bus: B, address: GmlanAddress) -> Result<Self> {
        Self::with_config(bus, address, Config::default())
    }

    /// The same with other settings of ISO-TP.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::new`], and if the settings are invalid.
    pub fn with_config(bus: B, address: GmlanAddress, config: Config) -> Result<Self> {
        let packets = Packets::default();
        let bus = Split {
            bus,
            id: address.packets().into(),
            packets: Arc::clone(&packets),
        };
        let messages = Address::normal(address.request(), address.response());
        let link = Link {
            isotp: IsoTp::new(bus, messages, config)?,
            packets,
        };
        Ok(Self {
            tester: Tester::new(link, RULES, PRESENT),
        })
    }

    /// With other times to wait.
    #[must_use]
    pub fn with_timing(self, timing: Timing) -> Self {
        self.tester.lock().timing = timing;
        self
    }

    /// Sends an encoded request and returns the answer as it is. `None` means that the service
    /// has none.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Gmlan`] if the control unit refuses.
    /// - [`UdsError::Timeout`] if it doesn't answer.
    /// - [`UdsError::Transport`] if sending or receiving fails.
    pub fn request_raw(&self, request: &[u8]) -> Result<Option<Vec<u8>>> {
        self.tester.lock().exchange(request)
    }

    /// Asks for a service, and returns what follows the first byte of the answer.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn request(&self, service: Service, data: &[u8]) -> Result<Vec<u8>> {
        let answer = self.request_raw(&[&[service.0], data].concat())?;
        let mut answer = answer.ok_or(UdsError::Timeout)?;
        answer.remove(0);
        Ok(answer)
    }

    /// The same, without the identifier that the answer repeats.
    fn about(&self, service: Service, id: &[u8], data: &[u8]) -> Result<Vec<u8>> {
        let answer = self.request(service, &[id, data].concat())?;
        Ok(answer.get(id.len()..).unwrap_or_default().to_vec())
    }

    // States

    /// Has the control unit stop looking for faults, until [`Gmlan::return_to_normal`].
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn disable_dtcs(&self) -> Result<()> {
        self.request(Service::INITIATE, &[2]).map(drop)
    }

    /// Has the control unit look for faults also while [`Gmlan::device_control`] is used.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn enable_dtcs_during_control(&self) -> Result<()> {
        self.request(Service::INITIATE, &[3]).map(drop)
    }

    /// Has the control unit send nothing but answers, until [`Gmlan::return_to_normal`].
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn disable_communication(&self) -> Result<()> {
        self.request(Service::DISABLE_COMMUNICATION, &[]).map(drop)
    }

    /// Ends all that a tester asked for.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn return_to_normal(&self) -> Result<()> {
        self.request(Service::RETURN_TO_NORMAL, &[]).map(drop)
    }

    /// Tells the control unit that somebody is here, once.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn tester_present(&self) -> Result<()> {
        self.request(Service::TESTER_PRESENT, &[]).map(drop)
    }

    /// Sends `TesterPresent` from a thread whenever nothing else was sent for this long, so
    /// that the control unit doesn't return to normal by itself. 2 s is usual.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Invalid`] if the interval is zero.
    /// - [`UdsError::Transport`] if there can be no thread.
    pub fn keep_alive(&self, interval: Duration) -> Result<()>
    where
        B: 'static,
    {
        self.tester.keep_alive(interval)
    }

    /// Ends [`Gmlan::keep_alive`].
    pub fn stop_keep_alive(&self) {
        self.tester.stop_keep_alive();
    }

    // Data

    /// Reads data with an identifier of one byte, such as `90` for the vehicle's number.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn read_data(&self, id: u8) -> Result<Vec<u8>> {
        self.about(Service::READ_DATA, &[id], &[])
    }

    /// Writes data with an identifier of one byte.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn write_data(&self, id: u8, data: &[u8]) -> Result<()> {
        self.about(Service::WRITE_DATA, &[id], data).map(drop)
    }

    /// Reads a parameter, with an identifier of two bytes.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn read_parameter(&self, id: u16) -> Result<Vec<u8>> {
        self.about(Service::READ_PARAMETER, &id.to_be_bytes(), &[])
    }

    /// Reads packets once, by their identifiers. Each one has up to 7 bytes, and comes after
    /// its identifier.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn read_packets(&self, ids: &[u8]) -> Result<Vec<(u8, Vec<u8>)>> {
        let mut missing = ids.to_vec();
        let mut found = Vec::new();
        if missing.is_empty() {
            return Ok(found);
        }
        self.packets(&[&[Service::READ_PACKETS.0, 1], ids].concat(), |packet| {
            let [id, data @ ..] = packet else {
                return Ok(false);
            };
            if let Some(index) = missing.iter().position(|m| m == id) {
                missing.swap_remove(index);
                found.push((*id, data.to_vec()));
            }
            Ok(missing.is_empty())
        })?;
        Ok(found)
    }

    /// Controls an output, with an identifier and what it wants to know.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn device_control(&self, id: u8, data: &[u8]) -> Result<Vec<u8>> {
        self.about(Service::DEVICE_CONTROL, &[id], data)
    }

    // Fault codes

    /// Reads the fault codes that have one of these states.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn dtcs(&self, mask: GmlanStatus) -> Result<Vec<GmlanDtc>> {
        let mut dtcs = Vec::new();
        let request = [Service::READ_DTCS.0, 0x81, mask.bits()];
        self.packets(&request, |packet| {
            // Others can have been asked for before.
            if packet.first() != Some(&0x81) {
                return Ok(false);
            }
            let dtc = GmlanDtc::from_packet(packet)?;
            dtcs.extend(dtc);
            Ok(dtc.is_none())
        })?;
        Ok(dtcs)
    }

    /// Clears the fault codes.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn clear_dtcs(&self) -> Result<()> {
        self.request(Service::CLEAR_DTCS, &[]).map(drop)
    }

    /// Sends a request that packets answer. Gives them to `take` until it has all.
    fn packets(&self, request: &[u8], mut take: impl FnMut(&[u8]) -> Result<bool>) -> Result<()> {
        let mut inner = self.tester.lock();
        inner.drain()?;
        let timing = inner.timing;
        let mut repeats = 0;
        let end = Instant::now() + timing.total;
        'request: loop {
            inner.transport.take_packets();
            inner.transport.send(request)?;
            let mut until = Instant::now() + timing.p2;
            loop {
                let message = inner.transport.recv(Some(POLL))?;
                // They were sent before a refusal.
                for packet in inner.transport.take_packets() {
                    if take(&packet)? {
                        return Ok(());
                    }
                    until = Instant::now() + timing.p2;
                }
                match message.as_deref() {
                    Some([0x7F, service, code, ..]) if *service == request[0] => match Nrc(*code) {
                        Nrc::RESPONSE_PENDING => {
                            until = Instant::now() + timing.p2_extended;
                        }
                        Nrc::BUSY if repeats < timing.busy_repeats => {
                            repeats += 1;
                            std::thread::sleep(timing.busy_delay);
                            continue 'request;
                        }
                        code => return Err((RULES.refusal)(*service, code.0)),
                    },
                    Some(message) => inner.keep(message.to_vec()),
                    None => {}
                }
                if Instant::now() >= until.min(end) {
                    return Err(UdsError::Timeout);
                }
            }
        }
    }

    // Access and programming

    /// Unlocks a level: asks for its seed, and sends the key that `key` makes of it. Does
    /// nothing if it is unlocked already.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`], [`UdsError::Invalid`] if the level is even, as those are
    /// for keys, and those of `key`.
    pub fn security_access(
        &self,
        level: u8,
        key: impl FnOnce(&[u8]) -> Result<Vec<u8>>,
    ) -> Result<()> {
        if level % 2 == 0 || level == u8::MAX {
            return Err(UdsError::invalid(
                "the level of a seed is odd, and at most FD",
            ));
        }
        let seed = self.about(Service::SECURITY_ACCESS, &[level], &[])?;
        if seed.iter().all(|byte| *byte == 0) {
            return Ok(());
        }
        let key = key(&seed)?;
        self.about(Service::SECURITY_ACCESS, &[level + 1], &key)
            .map(drop)
    }

    /// Asks what is programmed.
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`], and [`UdsError::Malformed`] if the answer is empty.
    pub fn programmed_state(&self) -> Result<ProgrammedState> {
        let answer = self.request(Service::PROGRAMMED_STATE, &[])?;
        let state = answer.first().copied().map(ProgrammedState);
        state.ok_or_else(|| UdsError::malformed("the answer has no state"))
    }

    /// Starts programming: asks whether it is possible, and then switches to it. With
    /// `high_speed`, control units on the single-wire bus change to 83.3 kbit/s; the bus here
    /// has to follow.
    ///
    /// Other control units have to be silent before, with [`Gmlan::disable_communication`].
    ///
    /// # Errors
    ///
    /// Those of [`Gmlan::request_raw`].
    pub fn start_programming(&self, high_speed: bool) -> Result<()> {
        self.request(Service::PROGRAMMING_MODE, &[if high_speed { 2 } else { 1 }])?;
        self.request_raw(&[Service::PROGRAMMING_MODE.0, 3])
            .map(drop)
    }
}

type Packets = Arc<Mutex<VecDeque<Vec<u8>>>>;

/// ISO-TP, and the packets beside it.
#[derive(Debug)]
struct Link<B: Bus> {
    isotp: IsoTp<Split<B>>,
    packets: Packets,
}

impl<B: Bus> Link<B> {
    fn take_packets(&self) -> VecDeque<Vec<u8>> {
        let mut packets = self.packets.lock().unwrap_or_else(PoisonError::into_inner);
        core::mem::take(&mut *packets)
    }
}

impl<B: Bus> Transport for Link<B> {
    fn send(&mut self, message: &[u8]) -> Result<()> {
        Ok(self.isotp.send(message)?)
    }

    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        Ok(self.isotp.recv(timeout)?)
    }
}

/// A bus that puts the packets aside.
struct Split<B> {
    bus: B,
    /// The identifier of packets.
    id: Id,
    packets: Packets,
}

impl<B: Bus> fmt::Debug for Split<B> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&format!("{:?}", self.bus.info()))
    }
}

impl<B: Bus> Bus for Split<B> {
    fn info(&self) -> &BusInfo {
        self.bus.info()
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> canbus_core::Result<()> {
        self.bus.send(frame, timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> canbus_core::Result<Option<Message>> {
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        loop {
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            let Some(msg) = self.bus.recv(left)? else {
                return Ok(None);
            };
            if msg.frame.id() != Some(self.id) {
                return Ok(Some(msg));
            }
            if msg.direction == Direction::Rx {
                let mut packets = self.packets.lock().unwrap_or_else(PoisonError::into_inner);
                if packets.len() == MAX_PACKETS {
                    packets.pop_front();
                }
                packets.push_back(msg.frame.data().to_vec());
            }
        }
    }

    fn set_filters(&self, filters: &[Filter]) -> canbus_core::Result<()> {
        let packets = Filter::standard(self.id.as_raw(), 0x7FF);
        self.bus.set_filters(&[filters, &[packets]].concat())
    }
}
