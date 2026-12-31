//! [`Obd`]: a tester that asks a whole car.

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;
use std::time::Instant;

use canbus_core::{Bus, DataFrame, Direction, Error, ErrorKind, Filter, Frame, Id, IdExt as _, id};
use canbus_isotp::{Address, Config, Event, Link};

use super::{DtcKind, ObdDtc, Pid, Reading, SaeCode, Status, TestResult, Unit};
use crate::endpoint::{FUNCTIONAL, FUNCTIONAL_EXTENDED};
use crate::error::{Result, UdsError};
use crate::service::{Nrc, Service};

/// The tester's address.
const TESTER: u8 = 0xF1;
/// How long to wait for the first answer. Control units have 50 ms, but some adapters are slow.
const WAIT: Duration = Duration::from_millis(600);
/// How long to wait after each frame.
const PAUSE: Duration = Duration::from_millis(300);
/// After "response pending".
const WAIT_LONGER: Duration = Duration::from_millis(5500);
/// The first answer on a K-Line comes after waking up, which can take 2.5 s at 5 baud.
const WAKE_UP: Duration = Duration::from_millis(3500);
/// No answer takes longer, whatever control units say.
const MAX_WAIT: Duration = Duration::from_secs(60);
const SEND_TIMEOUT: Duration = Duration::from_secs(5);
/// More control units than any car has for this.
const MAX_UNITS: usize = 32;

const CURRENT: u8 = 0x01;
const FREEZE_FRAME: u8 = 0x02;
const CLEAR: u8 = 0x04;
const TESTS: u8 = 0x06;
const INFORMATION: u8 = 0x09;
/// UDS, as SAE J1979-2 has it.
const READ_DATA: u8 = 0x22;
const READ_DTCS: u8 = 0x19;
const CLEAR_DTCS: u8 = 0x14;
/// The functional group of emissions.
const EMISSIONS: u8 = 0x33;

/// How a car wants to be asked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Identifiers {
    /// On CAN, with 11 bits: `7DF`, and answers from `7E8` to `7EF`.
    Standard,
    /// On CAN, with 29 bits: `18DB33F1`, and answers from `18DAF1xx`.
    Extended,
    /// On J1850 VPW and ISO 9141-2: the header `68 6A F1`.
    Header,
    /// On ISO 14230: the header `C0 33 F1`, with the length.
    Kwp,
}

/// Asks all control units of a car in OBD-II, blocking.
///
/// ```no_run
/// use canbus_uds::obd::{DtcKind, Obd, Pid, describe};
///
/// let mut car = Obd::connect(canbus::open("socketcan:can0".parse()?)?)?;
/// println!("{:?}", car.vin()?);
/// for reading in car.current(&[Pid::ENGINE_SPEED, Pid::COOLANT_TEMPERATURE])? {
///     for value in reading.values() {
///         println!("{}: {value}", reading.unit);
///     }
/// }
/// for dtc in car.dtcs(DtcKind::Stored)? {
///     println!("{dtc}: {}", describe(dtc.code).unwrap_or_default());
/// }
/// # Ok::<(), canbus::Error>(())
/// ```
pub struct Obd<B: Bus = Box<dyn Bus>> {
    bus: B,
    identifiers: Identifiers,
    /// Whether it wants UDS.
    uds: bool,
    /// On CAN, what assembles the answers of each control unit.
    links: BTreeMap<Unit, Link>,
    start: Instant,
    awake: bool,
    /// Which parameters each control unit has.
    units: BTreeMap<Unit, Vec<u8>>,
    /// Which information about the vehicle each has, once somebody asked.
    information: Option<BTreeMap<Unit, Vec<u8>>>,
}

impl<B: Bus> fmt::Debug for Obd<B> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Obd")
            .field("bus", self.bus.info())
            .field("identifiers", &self.identifiers)
            .field("uds", &self.uds)
            .field("units", &self.units)
            .finish_non_exhaustive()
    }
}

/// Messages, and who sent them.
type Messages = Vec<(Unit, Vec<u8>)>;
/// What each control unit answered, after the first byte.
type Answers = BTreeMap<Unit, Result<Vec<u8>>>;

impl<B: Bus> Obd<B> {
    /// Finds out how the car wants to be asked, and which control units it has. The bus has to
    /// have the right bitrate, which on CAN is 500 kbit/s for almost all cars and 250 kbit/s
    /// for some. This replaces its filters.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Timeout`] if nobody answers. The ignition has to be on.
    /// - [`UdsError::Transport`] if sending or receiving fails.
    pub fn connect(bus: B) -> Result<Self> {
        let ways: &[_] = match &*bus.info().interface {
            "elm327_vpw" => &[Identifiers::Header],
            "elm327_kline" => &[Identifiers::Kwp, Identifiers::Header],
            "kline_raw" => &[Identifiers::Kwp],
            _ => &[Identifiers::Standard, Identifiers::Extended],
        };
        Self::connect_with(bus, ways)
    }

    /// The same, but tries only these ways to ask.
    ///
    /// # Errors
    ///
    /// Those of [`Obd::connect`].
    pub fn connect_with(bus: B, ways: &[Identifiers]) -> Result<Self> {
        let mut this = Self {
            bus,
            identifiers: Identifiers::Standard,
            uds: false,
            links: BTreeMap::new(),
            start: Instant::now(),
            awake: false,
            units: BTreeMap::new(),
            information: None,
        };
        for way in ways {
            this.identifiers = *way;
            this.links.clear();
            this.bus.set_filters(&[this.filter()])?;
            let has_uds = matches!(way, Identifiers::Standard | Identifiers::Extended);
            for uds in [false, true] {
                if uds && !has_uds {
                    continue;
                }
                this.uds = uds;
                this.units = this.supported(CURRENT)?;
                if !this.units.is_empty() {
                    return Ok(this);
                }
            }
        }
        Err(UdsError::Timeout)
    }

    /// The bus.
    pub fn bus(&self) -> &B {
        &self.bus
    }

    /// How the car wants to be asked.
    pub fn identifiers(&self) -> Identifiers {
        self.identifiers
    }

    /// Whether the car uses UDS for OBD (SAE J1979-2).
    pub fn is_uds(&self) -> bool {
        self.uds
    }

    /// The control units that answered, and which parameters each has.
    pub fn units(&self) -> impl Iterator<Item = (Unit, impl Iterator<Item = Pid> + '_)> + '_ {
        let units = self.units.iter();
        units.map(|(unit, pids)| (*unit, pids.iter().copied().map(Pid)))
    }

    // Requests

    fn filter(&self) -> Filter {
        match self.identifiers {
            Identifiers::Standard => Filter::standard(0x7E8, 0x7F8),
            Identifiers::Extended => Filter::extended(0x18DA_F100, 0x1FFF_FF00),
            Identifiers::Header => Filter::extended(0x48_6B00, 0xFF_FF00),
            Identifiers::Kwp => Filter::extended(u32::from(TESTER) << 8, 0xFF00),
        }
    }

    fn is_can(&self) -> bool {
        matches!(
            self.identifiers,
            Identifiers::Standard | Identifiers::Extended
        )
    }

    fn send(&self, request: &[u8]) -> Result<()> {
        let frame = match self.identifiers {
            Identifiers::Standard | Identifiers::Extended => {
                let to = if self.identifiers == Identifiers::Standard {
                    FUNCTIONAL
                } else {
                    FUNCTIONAL_EXTENDED
                };
                let mut link = Link::new(Address::normal(to, to), Config::default())?;
                link.send(request).map_err(Error::from)?;
                let frame = link.poll_transmit(Duration::ZERO);
                let frame = frame.filter(|_| !link.is_sending());
                frame.ok_or_else(|| UdsError::invalid("a request has to fit into one frame"))?
            }
            Identifiers::Header | Identifiers::Kwp => {
                let len = u8::try_from(request.len()).unwrap_or(u8::MAX);
                if !(1..=7).contains(&len) {
                    return Err(UdsError::invalid("a request has 1 to 7 bytes"));
                }
                let header = if self.identifiers == Identifiers::Header {
                    [0, 0x68, 0x6A, TESTER]
                } else {
                    [0, 0xC0 | len, 0x33, TESTER]
                };
                let id = id::extended(u32::from_be_bytes(header)).map_err(Error::from)?;
                DataFrame::new(id, request).map_err(Error::from)?.into()
            }
        };
        Ok(self.bus.send(&frame, Some(SEND_TIMEOUT))?)
    }

    /// The complete messages that a frame brings, and who sent them.
    fn on_frame(&mut self, frame: &Frame) -> Result<Messages> {
        let Some(id) = frame.id() else {
            return Ok(Vec::new());
        };
        let raw = id.as_raw();
        let [_, format, _, source] = raw.to_be_bytes();
        match self.identifiers {
            Identifiers::Header => {
                return Ok(vec![(Unit(source.into()), frame.data().to_vec())]);
            }
            Identifiers::Kwp => {
                // Zeros can follow, as CAN FD doesn't have all lengths.
                let len = match format & 0x3F {
                    0 => frame.data().len(),
                    len => frame.data().len().min(len.into()),
                };
                return Ok(vec![(Unit(source.into()), frame.data()[..len].to_vec())]);
            }
            Identifiers::Standard | Identifiers::Extended => {}
        }
        // The filter let only these through.
        let unit = Unit(raw);
        if !self.links.contains_key(&unit) {
            if self.links.len() == MAX_UNITS {
                return Ok(Vec::new());
            }
            let answers_to: Id = if self.identifiers == Identifiers::Standard {
                let to = u16::try_from(raw - 8).unwrap_or_default();
                id::standard(to).map_err(Error::from)?
            } else {
                let to = u32::from_be_bytes([0x18, 0xDA, source, TESTER]);
                id::extended(to).map_err(Error::from)?
            };
            let link = Link::new(Address::normal(answers_to, id), Config::default())?;
            self.links.insert(unit, link);
        }
        let mut messages = Vec::new();
        let now = self.start.elapsed();
        if let Some(link) = self.links.get_mut(&unit) {
            link.on_frame(frame, now);
            // It may go on sending.
            while let Some(frame) = link.poll_transmit(now) {
                self.bus.send(&frame, Some(SEND_TIMEOUT))?;
            }
            while let Some(event) = link.poll_event() {
                if let Event::Received(message) = event {
                    messages.push((unit, message));
                }
            }
        }
        Ok(messages)
    }

    /// Receives the next messages. `None` if there is nothing in time.
    fn recv(&mut self, until: Instant) -> Result<Option<Messages>> {
        let left = until.saturating_duration_since(Instant::now());
        match self.bus.recv(Some(left)) {
            Ok(None) => Ok(None),
            Ok(Some(msg)) if msg.direction == Direction::Rx => self.on_frame(&msg.frame).map(Some),
            // An adapter for the older buses says that nobody answered.
            Err(e) if e.kind() != ErrorKind::Operation => Err(e.into()),
            Ok(Some(_)) | Err(_) => Ok(Some(Vec::new())),
        }
    }

    /// Asks all, and waits until those in `expected` have answered, or nothing more comes.
    ///
    /// Several messages of a control unit are joined. That is how the older buses send what is
    /// long.
    fn ask(&mut self, request: &[u8], expected: &[Unit]) -> Result<Answers> {
        while self.bus.recv(Some(Duration::ZERO))?.is_some() {}
        for link in self.links.values_mut() {
            link.reset();
            while link.poll_event().is_some() {}
        }
        match self.send(request) {
            Err(UdsError::Transport(e)) if e.kind() == ErrorKind::Operation && !self.is_can() => {
                // The adapter couldn't wake up anybody.
                return Ok(Answers::new());
            }
            result => result?,
        }
        let end = Instant::now() + MAX_WAIT;
        let first = if self.awake || self.is_can() {
            WAIT
        } else {
            WAKE_UP
        };
        let mut until = Instant::now() + first;
        let mut parts: BTreeMap<Unit, Vec<Vec<u8>>> = BTreeMap::new();
        let mut refused = BTreeMap::new();
        // Only on CAN is an answer one message.
        let single = self.is_can() || matches!(request[0], CURRENT | FREEZE_FRAME);
        while let Some(messages) = self.recv(until.min(end))? {
            for (unit, message) in messages {
                match message[..] {
                    [0x7F, service, code, ..] if service == request[0] => {
                        if Nrc(code) == Nrc::RESPONSE_PENDING {
                            until = until.max(Instant::now() + WAIT_LONGER);
                            continue;
                        }
                        let service = Service(service);
                        let code = Nrc(code);
                        refused.insert(unit, UdsError::Negative { service, code });
                    }
                    [first, ref rest @ ..] if answers(request, first, rest) => {
                        parts.entry(unit).or_default().push(rest.to_vec());
                    }
                    _ => {}
                }
            }
            until = until.max(Instant::now() + PAUSE);
            let is_done = |unit: &Unit| parts.contains_key(unit) || refused.contains_key(unit);
            if single && !expected.is_empty() && expected.iter().all(is_done) {
                break;
            }
        }
        let mut all: Answers = refused.into_iter().map(|(u, e)| (u, Err(e))).collect();
        self.awake |= !parts.is_empty();
        for (unit, parts) in parts {
            all.insert(unit, Ok(join(request, parts, self.is_can())));
        }
        Ok(all)
    }

    /// Asks all control units for a service, and returns what follows the first byte of each
    /// answer. Control units that don't know the service usually say nothing.
    ///
    /// For what has no method: services 05 and 08, and parameters of the manufacturer.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Invalid`] if the request doesn't fit into a frame.
    /// - [`UdsError::Transport`] if sending or receiving fails.
    pub fn request(&mut self, service: u8, data: &[u8]) -> Result<Vec<(Unit, Result<Vec<u8>>)>> {
        let answers = self.ask(&[&[service], data].concat(), &[])?;
        Ok(answers.into_iter().collect())
    }

    /// The request for a number of a service, by the car's way.
    fn numbered(&self, service: u8, number: u8) -> Vec<u8> {
        if !self.uds {
            return vec![service, number];
        }
        let group = match service {
            TESTS => 0xF6,
            INFORMATION => 0xF8,
            _ => 0xF4,
        };
        vec![READ_DATA, group, number]
    }

    /// Asks for a number of a service, and returns what follows it. Refusals are left out.
    fn read(&mut self, service: u8, number: u8, from: &[Unit]) -> Result<Messages> {
        let request = self.numbered(service, number);
        let skip = request.len() - 1;
        let answers = self.ask(&request, from)?;
        let answers = answers.into_iter().filter_map(|(unit, data)| {
            let data = data.ok()?;
            Some((unit, data.get(skip..)?.to_vec()))
        });
        Ok(answers.collect())
    }

    /// Which numbers of a service each control unit has.
    fn supported(&mut self, service: u8) -> Result<BTreeMap<Unit, Vec<u8>>> {
        let mut all: BTreeMap<Unit, Vec<u8>> = BTreeMap::new();
        // Whom to ask for the next list.
        let mut from: Vec<Unit> = Vec::new();
        for base in (0..=0xE0).step_by(0x20) {
            let mut more = Vec::new();
            for (unit, data) in self.read(service, base, &from)? {
                // Before CAN, a byte can be in front.
                let Some(mask) = data.last_chunk::<4>().filter(|_| data.len() <= 5) else {
                    continue;
                };
                if base != 0 && !from.contains(&unit) {
                    continue;
                }
                let mask = u32::from_be_bytes(*mask);
                let numbers = (1..=0x20_u8).filter(|n| mask >> (0x20 - n) & 1 != 0);
                let numbers = numbers.filter_map(|n| base.checked_add(n));
                all.entry(unit).or_default().extend(numbers);
                if mask & 1 != 0 {
                    more.push(unit);
                }
            }
            if more.is_empty() {
                break;
            }
            from = more;
        }
        for numbers in all.values_mut() {
            numbers.retain(|n| !Pid(*n).is_list());
        }
        Ok(all)
    }

    /// Those that have a number.
    fn having(supported: &BTreeMap<Unit, Vec<u8>>, number: u8) -> Vec<Unit> {
        let having = supported.iter().filter(|(_, n)| n.contains(&number));
        having.map(|(unit, _)| *unit).collect()
    }

    // Values

    /// Reads parameters. Those that no control unit has are left out.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if sending or receiving fails.
    pub fn current(&mut self, pids: &[Pid]) -> Result<Vec<Reading>> {
        let mut readings = Vec::new();
        for pid in pids {
            let from = Self::having(&self.units, pid.0);
            if from.is_empty() {
                continue;
            }
            let answers = self.read(CURRENT, pid.0, &from)?;
            readings.extend(answers.into_iter().map(|(unit, data)| Reading {
                unit,
                pid: *pid,
                data,
            }));
        }
        Ok(readings)
    }

    /// Reads all parameters that the car has.
    ///
    /// # Errors
    ///
    /// Those of [`Obd::current`].
    pub fn current_all(&mut self) -> Result<Vec<Reading>> {
        let mut pids: Vec<_> = self.units.values().flatten().copied().map(Pid).collect();
        pids.sort_unstable();
        pids.dedup();
        self.current(&pids)
    }

    /// Whether the warning lamp is on, and what was tested.
    ///
    /// # Errors
    ///
    /// Those of [`Obd::current`].
    pub fn status(&mut self) -> Result<Vec<(Unit, Status)>> {
        let readings = self.current(&[Pid::STATUS])?;
        let status = |r: Reading| Some((r.unit, Status::from_data(&r.data)?));
        Ok(readings.into_iter().filter_map(status).collect())
    }

    /// Reads what was measured when a fault was found. Number 0 is the one that every car
    /// has. [`Pid::FREEZE_FRAME_CODE`] is the fault code. Empty if there was no fault.
    ///
    /// # Errors
    ///
    /// Those of [`Obd::current`], and [`UdsError::Invalid`] for cars with UDS, for which this
    /// is missing.
    pub fn freeze_frame(&mut self, number: u8) -> Result<Vec<Reading>> {
        if self.uds {
            return Err(UdsError::invalid(
                "freeze frames can't be read from cars with UDS yet",
            ));
        }
        let mut readings = Vec::new();
        let read = |this: &mut Self, pid: u8, from: &[Unit]| -> Result<Messages> {
            let answers = this.ask(&[FREEZE_FRAME, pid, number], from)?;
            let answers = answers.into_iter().filter_map(|(unit, data)| {
                // After the parameter and the number.
                Some((unit, data.ok()?.get(2..)?.to_vec()))
            });
            Ok(answers.collect())
        };
        let code = Pid::FREEZE_FRAME_CODE;
        let mut from = Vec::new();
        for (unit, data) in read(self, code.0, &[])? {
            // No code, no frame.
            if data.len() >= 2 && data[..2] != [0, 0] {
                from.push(unit);
                readings.push(Reading {
                    unit,
                    pid: code,
                    data,
                });
            }
        }
        let mut base = 0;
        while !from.is_empty() {
            let mut more = Vec::new();
            let mut pids: BTreeMap<u8, Vec<Unit>> = BTreeMap::new();
            for (unit, data) in read(self, base, &from)? {
                let Some(mask) = data.first_chunk::<4>().filter(|_| from.contains(&unit)) else {
                    continue;
                };
                let mask = u32::from_be_bytes(*mask);
                for n in (1..0x20_u8).filter(|n| mask >> (0x20 - n) & 1 != 0) {
                    pids.entry(base + n).or_default().push(unit);
                }
                if mask & 1 != 0 {
                    more.push(unit);
                }
            }
            pids.remove(&code.0);
            for (pid, from) in pids {
                for (unit, data) in read(self, pid, &from)? {
                    readings.push(Reading {
                        unit,
                        pid: Pid(pid),
                        data,
                    });
                }
            }
            from = more;
            match base.checked_add(0x20) {
                Some(next) => base = next,
                None => break,
            }
        }
        Ok(readings)
    }

    // Fault codes

    /// Reads fault codes.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Timeout`] if nobody answers, which means that the car doesn't have this
    ///   kind.
    /// - [`UdsError::Transport`] if sending or receiving fails.
    pub fn dtcs(&mut self, kind: DtcKind) -> Result<Vec<ObdDtc>> {
        let request: &[u8] = match (self.uds, kind) {
            (false, DtcKind::Stored) => &[0x03],
            (false, DtcKind::Pending) => &[0x07],
            (false, DtcKind::Permanent) => &[0x0A],
            // The status mask, and all severities.
            (true, DtcKind::Stored) => &[READ_DTCS, 0x42, EMISSIONS, 0x08, 0x1E],
            (true, DtcKind::Pending) => &[READ_DTCS, 0x42, EMISSIONS, 0x04, 0x1E],
            (true, DtcKind::Permanent) => &[READ_DTCS, 0x55, EMISSIONS],
        };
        let units: Vec<_> = self.units.keys().copied().collect();
        let answers = self.ask(request, &units)?;
        let mut answered = false;
        let mut dtcs = Vec::new();
        for (unit, data) in answers {
            let Ok(data) = data else { continue };
            answered = true;
            let (codes, len, at) = match kind {
                // On CAN, how many there are comes first.
                _ if !self.uds => (data.get(usize::from(self.is_can())..), 2, 0),
                DtcKind::Permanent => (data.get(4..), 4, 0),
                // The severity of each comes first.
                _ => (data.get(5..), 5, 1),
            };
            for code in codes.unwrap_or_default().chunks_exact(len) {
                let number = SaeCode(u16::from_be_bytes([code[at], code[at + 1]]));
                // The older buses fill messages with zeros.
                if number.0 != 0 {
                    dtcs.push(ObdDtc {
                        unit,
                        code: number,
                        failure_type: self.uds.then(|| code[at + 2]),
                    });
                }
            }
        }
        if answered {
            Ok(dtcs)
        } else {
            Err(UdsError::Timeout)
        }
    }

    /// Clears the fault codes, freeze frames and test results. The car then has to test
    /// everything again, which takes some days of driving and matters for an inspection.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Negative`] if a control unit refuses, such as while the engine runs.
    /// - [`UdsError::Timeout`] if nobody answers.
    /// - [`UdsError::Transport`] if sending or receiving fails.
    pub fn clear(&mut self) -> Result<()> {
        let request: &[u8] = if self.uds {
            &[CLEAR_DTCS, 0xFF, 0xFF, EMISSIONS]
        } else {
            &[CLEAR]
        };
        let units: Vec<_> = self.units.keys().copied().collect();
        let answers = self.ask(request, &units)?;
        if answers.is_empty() {
            return Err(UdsError::Timeout);
        }
        answers
            .into_values()
            .try_for_each(|answer| answer.map(drop))
    }

    /// Reads how the car's own tests went.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if sending or receiving fails.
    pub fn tests(&mut self) -> Result<Vec<TestResult>> {
        let supported = self.supported(TESTS)?;
        let mut numbers: Vec<_> = supported.values().flatten().copied().collect();
        numbers.sort_unstable();
        numbers.dedup();
        let mut results = Vec::new();
        for number in numbers {
            let from = Self::having(&supported, number);
            for (unit, data) in self.read(TESTS, number, &from)? {
                if self.uds {
                    results.extend(TestResult::from_can(unit, number, &data));
                } else if self.is_can() {
                    // The number is in front of each, and was taken off the first.
                    for result in [&[number], &data[..]].concat().chunks_exact(9) {
                        results.extend(TestResult::from_can(unit, number, &result[1..]));
                    }
                } else {
                    results.extend(results_before_can(unit, number, &data));
                }
            }
        }
        Ok(results)
    }

    // The vehicle

    /// Reads information about the vehicle by its number, such as 2 for the vehicle's number.
    /// It is as it came, but without how many items there are. Control units that don't have it
    /// aren't asked.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if sending or receiving fails.
    pub fn information(&mut self, number: u8) -> Result<Messages> {
        let supported = match self.information.take() {
            Some(supported) => supported,
            None => self.supported(INFORMATION)?,
        };
        let from = Self::having(&supported, number);
        // Some don't have the list, but the vehicle's number.
        let has_list = !supported.is_empty();
        self.information = Some(supported);
        if from.is_empty() && (has_list || number != 2) {
            return Ok(Vec::new());
        }
        let mut answers = self.read(INFORMATION, number, &from)?;
        if self.is_can() && !self.uds {
            for (_, data) in &mut answers {
                if !data.is_empty() {
                    data.remove(0);
                }
            }
        }
        Ok(answers)
    }

    /// The vehicle's number. `None` if no control unit has it, as in many older cars.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if sending or receiving fails.
    pub fn vin(&mut self) -> Result<Option<String>> {
        let answers = self.information(2)?;
        let vins = answers.iter().map(|(_, data)| text(data));
        Ok(vins.into_iter().find(|vin| !vin.is_empty()))
    }

    /// The numbers of the calibrations, which are what the software is set to.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if sending or receiving fails.
    pub fn calibrations(&mut self) -> Result<Vec<(Unit, String)>> {
        let mut all = Vec::new();
        for (unit, data) in self.information(4)? {
            let texts = items(&data, 16).map(text).filter(|t| !t.is_empty());
            all.extend(texts.map(|text| (unit, text)));
        }
        Ok(all)
    }

    /// The checksums of the calibrations.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if sending or receiving fails.
    pub fn calibration_checksums(&mut self) -> Result<Vec<(Unit, u32)>> {
        let mut all = Vec::new();
        for (unit, data) in self.information(6)? {
            let sums = items(&data, 4);
            all.extend(sums.map(|s| (unit, u32::from_be_bytes([s[0], s[1], s[2], s[3]]))));
        }
        Ok(all)
    }

    /// What the control units are called.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if sending or receiving fails.
    pub fn names(&mut self) -> Result<Vec<(Unit, String)>> {
        let answers = self.information(0x0A)?;
        let names = answers.iter().map(|(unit, data)| (*unit, text(data)));
        Ok(names.filter(|(_, name)| !name.is_empty()).collect())
    }
}

/// Whether a message answers a request. `first` is its first byte.
fn answers(request: &[u8], first: u8, rest: &[u8]) -> bool {
    let repeated = match request[0] {
        CURRENT | TESTS | INFORMATION | READ_DTCS => 1,
        FREEZE_FRAME | READ_DATA | 0x05 => 2,
        _ => 0,
    };
    let about = request.get(1..).unwrap_or_default();
    let about = &about[..about.len().min(repeated)];
    first == request[0].wrapping_add(0x40) && rest.starts_with(about)
}

/// Makes one answer of several messages, without the first byte of each.
fn join(request: &[u8], mut parts: Vec<Vec<u8>>, is_can: bool) -> Vec<u8> {
    if is_can || parts.is_empty() || matches!(request[0], CURRENT | FREEZE_FRAME) {
        return parts.into_iter().next().unwrap_or_default();
    }
    if request[0] == INFORMATION && request.len() > 1 {
        // After the number, each has its place.
        parts.sort_by_key(|part| part.get(1).copied());
        let data = parts.iter().filter_map(|part| part.get(2..));
        return [&request[1..2], &data.collect::<Vec<_>>().concat()].concat();
    }
    if request[0] == TESTS && request.len() > 1 {
        let data = parts.iter().filter_map(|part| part.get(1..));
        return [&request[1..2], &data.collect::<Vec<_>>().concat()].concat();
    }
    parts.concat()
}

/// The results in the messages of the older buses: a component, whose upper bit says that the
/// limit is the lowest value, then what was measured and the limit.
fn results_before_can(unit: Unit, test: u8, data: &[u8]) -> Vec<TestResult> {
    let results = data.chunks_exact(5).map(|d| {
        let limit = Some(u16::from_be_bytes([d[3], d[4]]));
        let is_min = d[0] & 0x80 != 0;
        TestResult {
            unit,
            monitor: None,
            test,
            scaling: None,
            value: u16::from_be_bytes([d[1], d[2]]),
            min: limit.filter(|_| is_min),
            max: limit.filter(|_| !is_min),
        }
    });
    results.collect()
}

/// The items in some data, without the ends of incomplete ones. Whether their number is in front
/// with UDS is not clear, so it is taken off if it is there.
fn items(data: &[u8], len: usize) -> impl Iterator<Item = &[u8]> {
    data[usize::from(data.len() % len == 1)..].chunks_exact(len)
}

/// The text in some data, which can be filled with zeros or spaces on both sides.
fn text(data: &[u8]) -> String {
    let printable = data.iter().filter(|b| b.is_ascii_graphic() || **b == b' ');
    let text: String = printable.map(|b| char::from(*b)).collect();
    text.trim().into()
}
