//! [`Server`]: a simulated control unit.

use alloc::boxed::Box;
use alloc::collections::{BTreeMap, VecDeque};
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;

use crate::auth::{AuthenticationRequest, AuthenticationResponse};
use crate::dtc::{Dtc, DtcCode, DtcQuery, DtcReport, StatusMask};
use crate::event::{Event, EventRequest, EventResponse, WINDOW_INFINITE};
use crate::file::{FileRequest, FileResponse, FileUpload};
use crate::memory::MemoryArea;
use crate::message::{DataRecords, Definition, LinkControl, Request, Response, SessionTiming};
use crate::secured::Protect;
use crate::service::{
    CommunicationControl, IoControl, Nrc, PeriodicRate, Reset, RoutineControl, Service, Session,
};

/// How long a session lasts without a request (S3).
const S3: Duration = Duration::from_secs(5);
/// How long no key is taken after too many wrong ones.
const LOCKED: Duration = Duration::from_secs(10);
const MAX_ATTEMPTS: u8 = 3;
/// The routine that erases memory.
const ERASE: u16 = 0xFF00;
/// The data that says which session is active.
const ACTIVE_SESSION: u16 = 0xF186;

type Reply = Result<Response, Nrc>;
type Routine = Box<dyn FnMut(RoutineControl, &[u8]) -> Result<Vec<u8>, Nrc> + Send>;
type Handler = Box<dyn FnMut(&Request) -> Option<Reply> + Send>;
type Key = Box<dyn Fn(u8, &[u8]) -> Vec<u8> + Send>;
/// The values of some data when a fault was found, with the number of the record.
type Snapshot = (DtcCode, u8, Vec<(u16, Vec<u8>)>);
type Verify = Box<dyn Fn(&[u8], &[u8], &[u8]) -> bool + Send>;

/// Some data of a [`Server`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct DataItem {
    /// Its value.
    pub value: Vec<u8>,
    /// Whether it can be written, with as many bytes as it has.
    pub writable: bool,
    /// Which level has to be unlocked to write or control it, if any.
    pub level: Option<u8>,
    /// Whether the client has to be authenticated to read or write it.
    pub authenticated: bool,
    /// Whether it can only be read and written with protected requests.
    pub secured: bool,
    /// What [`Request::ReadScaling`] says about it.
    pub scaling: Option<Vec<u8>>,
    /// The value while the client controls it.
    controlled: Option<Vec<u8>>,
}

impl DataItem {
    /// Data that can only be read.
    pub fn new(value: impl Into<Vec<u8>>) -> Self {
        Self {
            value: value.into(),
            writable: false,
            level: None,
            authenticated: false,
            secured: false,
            scaling: None,
            controlled: None,
        }
    }

    /// That can be written and controlled.
    #[must_use]
    pub const fn writable(mut self) -> Self {
        self.writable = true;
        self
    }

    /// That can be written and controlled once this level is unlocked.
    #[must_use]
    pub const fn with_level(mut self, level: u8) -> Self {
        self.writable = true;
        self.level = Some(level);
        self
    }

    /// Only for an authenticated client.
    #[must_use]
    pub const fn authenticated(mut self) -> Self {
        self.authenticated = true;
        self
    }

    /// Only with protected requests.
    #[must_use]
    pub const fn secured(mut self) -> Self {
        self.secured = true;
        self
    }

    /// With a scaling.
    #[must_use]
    pub fn with_scaling(mut self, scaling: impl Into<Vec<u8>>) -> Self {
        self.scaling = Some(scaling.into());
        self
    }

    fn current(&self) -> &[u8] {
        self.controlled.as_ref().unwrap_or(&self.value)
    }
}

/// Where the data of a transfer goes, or comes from.
#[derive(Debug)]
enum Target {
    Memory(u64),
    File(String),
    /// To the client.
    Client,
}

#[derive(Debug)]
struct Transfer {
    target: Target,
    data: Vec<u8>,
    size: usize,
    /// How much was sent to the client.
    position: usize,
    /// The counter of the next block.
    counter: u8,
    /// The answer to the last block, in case it is asked for again.
    last: Option<Response>,
}

/// A simulated control unit, for tests.
///
/// It has the data, fault codes, routines, memory and files that it is given, and all services
/// for them. It keeps to the rules: memory is only written in the programming session, a
/// session ends after 5 s without a request, and after three wrong keys it takes no more for
/// 10 s.
///
/// [`Server::start`] runs it on a transport. Without `std`, give requests to
/// [`Server::on_request`], and send what [`Server::poll_transmit`] returns.
///
/// ```
/// use core::time::Duration;
/// use canbus_uds::{DataItem, Server};
///
/// let mut server = Server::new().with_data(0xF190, DataItem::new(*b"VIN"));
/// let now = Duration::ZERO;
/// server.on_request(&[0x22, 0xF1, 0x90], false, now);
/// assert_eq!(server.poll_transmit(now).unwrap(), b"\x62\xF1\x90VIN");
/// ```
#[allow(clippy::struct_excessive_bools)] // independent of each other
pub struct Server {
    data: BTreeMap<u16, DataItem>,
    dtcs: Vec<Dtc>,
    snapshots: Vec<Snapshot>,
    extended: Vec<(DtcCode, u8, Vec<u8>)>,
    routines: BTreeMap<u16, Routine>,
    memory: BTreeMap<u64, Vec<u8>>,
    files: BTreeMap<String, Vec<u8>>,
    /// Files whose transfer was interrupted.
    partial: BTreeMap<String, Vec<u8>>,
    handler: Option<Handler>,
    protect: Option<Box<dyn Protect + Send>>,
    seed: Vec<u8>,
    key: Option<Key>,
    verify: Option<Verify>,
    delays: BTreeMap<Service, Duration>,
    timing: SessionTiming,
    max_block_len: usize,

    session: Session,
    last_request: Duration,
    unlocked: Option<u8>,
    /// The level whose seed was sent.
    asked: Option<u8>,
    attempts: u8,
    locked_until: Option<Duration>,
    authenticated: bool,
    certificate: Vec<u8>,
    challenge: Option<Vec<u8>>,
    communication: CommunicationControl,
    notices_faults: bool,
    verified_bitrate: bool,
    definitions: BTreeMap<u16, Vec<Definition>>,
    periodic: BTreeMap<u8, (PeriodicRate, Duration)>,
    events: Vec<EventRequest>,
    events_on: bool,
    transfer: Option<Transfer>,
    /// The answer that is still to come, and when.
    delayed: Option<(Duration, Vec<u8>)>,
    out: VecDeque<Vec<u8>>,
}

impl fmt::Debug for Server {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Server")
            .field("session", &self.session)
            .field("unlocked", &self.unlocked)
            .field("data", &self.data)
            .field("dtcs", &self.dtcs)
            .finish_non_exhaustive()
    }
}

impl Default for Server {
    fn default() -> Self {
        Self::new()
    }
}

impl Server {
    /// A control unit that has nothing yet.
    pub fn new() -> Self {
        Self {
            data: BTreeMap::new(),
            dtcs: Vec::new(),
            snapshots: Vec::new(),
            extended: Vec::new(),
            routines: BTreeMap::new(),
            memory: BTreeMap::new(),
            files: BTreeMap::new(),
            partial: BTreeMap::new(),
            handler: None,
            protect: None,
            seed: Vec::new(),
            key: None,
            verify: None,
            delays: BTreeMap::new(),
            timing: SessionTiming {
                p2: Duration::from_millis(50),
                p2_extended: Duration::from_secs(5),
            },
            max_block_len: 0x402,
            session: Session::DEFAULT,
            last_request: Duration::ZERO,
            unlocked: None,
            asked: None,
            attempts: 0,
            locked_until: None,
            authenticated: false,
            certificate: Vec::new(),
            challenge: None,
            communication: CommunicationControl::ENABLE,
            notices_faults: true,
            verified_bitrate: false,
            definitions: BTreeMap::new(),
            periodic: BTreeMap::new(),
            events: Vec::new(),
            events_on: false,
            transfer: None,
            delayed: None,
            out: VecDeque::new(),
        }
    }

    /// With some data.
    #[must_use]
    pub fn with_data(mut self, id: u16, item: DataItem) -> Self {
        self.data.insert(id, item);
        self
    }

    /// With a fault code.
    #[must_use]
    pub fn with_dtc(mut self, dtc: Dtc) -> Self {
        self.dtcs.push(dtc);
        self
    }

    /// With the values of some data when a fault was found.
    #[must_use]
    pub fn with_snapshot(
        mut self,
        code: DtcCode,
        record: u8,
        values: impl Into<Vec<(u16, Vec<u8>)>>,
    ) -> Self {
        self.snapshots.push((code, record, values.into()));
        self
    }

    /// With other data about a fault.
    #[must_use]
    pub fn with_extended_data(
        mut self,
        code: DtcCode,
        record: u8,
        data: impl Into<Vec<u8>>,
    ) -> Self {
        self.extended.push((code, record, data.into()));
        self
    }

    /// With a routine. It gets what to do and its parameters, and returns what it says.
    #[must_use]
    pub fn with_routine(
        mut self,
        id: u16,
        routine: impl FnMut(RoutineControl, &[u8]) -> Result<Vec<u8>, Nrc> + Send + 'static,
    ) -> Self {
        self.routines.insert(id, Box::new(routine));
        self
    }

    /// With memory, which the routine `0xFF00` erases to `0xFF`.
    #[must_use]
    pub fn with_memory(mut self, address: u64, data: impl Into<Vec<u8>>) -> Self {
        self.memory.insert(address, data.into());
        self
    }

    /// With a file.
    #[must_use]
    pub fn with_file(mut self, path: impl Into<String>, data: impl Into<Vec<u8>>) -> Self {
        self.files.insert(path.into(), data.into());
        self
    }

    /// With a seed for all levels, and how a key follows from the level and the seed.
    #[must_use]
    pub fn with_security(
        mut self,
        seed: impl Into<Vec<u8>>,
        key: impl Fn(u8, &[u8]) -> Vec<u8> + Send + 'static,
    ) -> Self {
        self.seed = seed.into();
        self.key = Some(Box::new(key));
        self
    }

    /// With authentication. `verify` gets the certificate, the challenge and its signature.
    /// The certificate is empty if the client only answers a challenge. The challenge is
    /// always the seed of [`Server::with_security`], or a fixed number.
    #[must_use]
    pub fn with_authentication(
        mut self,
        verify: impl Fn(&[u8], &[u8], &[u8]) -> bool + Send + 'static,
    ) -> Self {
        self.verify = Some(Box::new(verify));
        self
    }

    /// With protected requests.
    #[must_use]
    pub fn with_protection(mut self, protect: impl Protect + Send + 'static) -> Self {
        self.protect = Some(Box::new(protect));
        self
    }

    /// Asks this function first. Where it returns `None`, the server answers itself.
    #[must_use]
    pub fn with_handler(
        mut self,
        handler: impl FnMut(&Request) -> Option<Result<Response, Nrc>> + Send + 'static,
    ) -> Self {
        self.handler = Some(Box::new(handler));
        self
    }

    /// Takes this long to answer a service, and says before that it needs longer.
    #[must_use]
    pub fn with_delay(mut self, service: Service, delay: Duration) -> Self {
        self.delays.insert(service, delay);
        self
    }

    /// With other times that it says it needs: 50 ms and 5 s by default. It doesn't keep to
    /// them by itself.
    #[must_use]
    pub const fn with_timing(mut self, timing: SessionTiming) -> Self {
        self.timing = timing;
        self
    }

    /// With another limit for messages that carry the data of memory and files, at least 3:
    /// 1026 bytes by default.
    #[must_use]
    pub const fn with_max_block_len(mut self, max_block_len: usize) -> Self {
        self.max_block_len = if max_block_len < 3 { 3 } else { max_block_len };
        self
    }

    /// The session.
    pub const fn session(&self) -> Session {
        self.session
    }

    /// The level that is unlocked.
    pub const fn unlocked(&self) -> Option<u8> {
        self.unlocked
    }

    /// Which messages it may receive and send.
    pub const fn communication(&self) -> CommunicationControl {
        self.communication
    }

    /// The value of some data.
    pub fn data(&self, id: u16) -> Option<&[u8]> {
        self.data.get(&id).map(DataItem::current)
    }

    /// Changes some data, which can cause events.
    pub fn set_data(&mut self, id: u16, value: impl Into<Vec<u8>>) {
        let value = value.into();
        let item = self.data.entry(id).or_insert_with(|| DataItem::new([]));
        if item.value != value {
            item.value = value;
            self.happened(|event| *event == Event::OnChange(id));
        }
    }

    /// The fault codes.
    pub fn dtcs(&self) -> &[Dtc] {
        &self.dtcs
    }

    /// Changes the status of a fault code, or adds it, which can cause events. Does nothing
    /// while the client has switched faults off.
    pub fn set_dtc(&mut self, code: DtcCode, status: StatusMask) {
        if !self.notices_faults {
            return;
        }
        let known = self.dtcs.iter_mut().find(|dtc| dtc.code == code);
        let before = known.and_then(|dtc| dtc.status.replace(status));
        if self.dtcs.iter().all(|dtc| dtc.code != code) {
            self.dtcs.push(Dtc::new(code).with_status(status));
        }
        let before = before.unwrap_or_default();
        let changed = before ^ status;
        self.happened(
            |event| matches!(event, Event::OnDtcStatus(mask) if mask.intersects(changed)),
        );
    }

    /// The memory that starts at this address.
    pub fn memory(&self, address: u64) -> Option<&[u8]> {
        self.memory.get(&address).map(Vec::as_slice)
    }

    /// A file.
    pub fn file(&self, path: &str) -> Option<&[u8]> {
        self.files.get(path).map(Vec::as_slice)
    }

    /// Answers a request. `functional` says that it was for all control units, so some
    /// refusals are not sent. Time counts from any point, but never backwards.
    pub fn on_request(&mut self, message: &[u8], functional: bool, now: Duration) {
        self.end_session(now);
        self.last_request = now;
        let Some(service) = message.first().map(|byte| Service(*byte)) else {
            return;
        };
        if self.delayed.is_some() {
            // It does one thing at a time, but TesterPresent may come at any time.
            if message != [Service::TESTER_PRESENT.0, 0x80] {
                self.send(&Response::negative(service, Nrc::BUSY));
            }
            return;
        }
        let (response, suppressed) = self.answer(message, false, now);
        let delay = self.delays.get(&service).copied();
        if let Response::Negative { code, .. } = response {
            if functional && code.is_silent_when_functional() {
                return;
            }
        } else if suppressed && delay.is_none() {
            return;
        }
        match delay {
            Some(delay) => {
                self.send(&Response::negative(service, Nrc::RESPONSE_PENDING));
                let message = Self::encode(&response);
                self.delayed = Some((now + delay, message));
            }
            None => self.send(&response),
        }
    }

    /// The next message to send now, if there is one.
    pub fn poll_transmit(&mut self, now: Duration) -> Option<Vec<u8>> {
        self.end_session(now);
        if self.delayed.as_ref().is_some_and(|(at, _)| *at <= now) {
            // The wait doesn't count for the end of the session.
            self.last_request = now;
            self.out
                .extend(self.delayed.take().map(|(_, message)| message));
        }
        if self.out.is_empty() {
            let due = self.periodic.iter().find(|(_, (_, at))| *at <= now);
            if let Some((id, rate)) = due.map(|(id, (rate, _))| (*id, *rate)) {
                self.periodic.insert(id, (rate, now + period(rate)));
                let data = self.read(0xF200 | u16::from(id), true).unwrap_or_default();
                self.send(&Response::PeriodicData { id, data });
            }
        }
        self.out.pop_front()
    }

    /// When to call [`Server::poll_transmit`] again, unless a request comes first.
    pub fn next_wakeup(&self) -> Option<Duration> {
        if !self.out.is_empty() {
            return Some(Duration::ZERO);
        }
        let delayed = self.delayed.as_ref().map(|(at, _)| *at);
        let periodic = self.periodic.values().map(|(_, at)| *at).min();
        [delayed, periodic].into_iter().flatten().min()
    }

    fn encode(response: &Response) -> Vec<u8> {
        // Only a handler can make one that can't be encoded.
        response
            .encode()
            .unwrap_or_else(|_| alloc::vec![0x7F, response.service().0, Nrc::GENERAL_REJECT.0])
    }

    fn send(&mut self, response: &Response) {
        let message = Self::encode(response);
        self.out.push_back(message);
    }

    /// Falls back to the default session if nobody asked for a while.
    fn end_session(&mut self, now: Duration) {
        let idle = now.saturating_sub(self.last_request);
        if self.session != Session::DEFAULT && self.delayed.is_none() && idle > S3 {
            self.enter(Session::DEFAULT);
        }
    }

    fn enter(&mut self, session: Session) {
        self.unlocked = None;
        self.asked = None;
        self.abort_transfer();
        self.session = session;
        if session == Session::DEFAULT {
            self.authenticated = false;
            self.challenge = None;
            self.communication = CommunicationControl::ENABLE;
            self.notices_faults = true;
            self.verified_bitrate = false;
            self.periodic.clear();
            for item in self.data.values_mut() {
                item.controlled = None;
            }
        }
    }

    fn abort_transfer(&mut self) {
        if let Some(Transfer {
            target: Target::File(path),
            data,
            ..
        }) = self.transfer.take()
        {
            self.partial.insert(path, data);
        }
    }

    /// Sends the answers of the events that this one is.
    fn happened(&mut self, is: impl Fn(&Event) -> bool) {
        if !self.events_on {
            return;
        }
        let requests = self
            .events
            .iter()
            .filter(|e| is(&e.event))
            .map(|e| e.response.clone());
        for request in requests.collect::<Vec<_>>() {
            let now = self.last_request;
            let (response, _) = self.answer(&request, false, now);
            self.send(&response);
        }
    }

    fn answer(&mut self, message: &[u8], secured: bool, now: Duration) -> (Response, bool) {
        let service = Service(message.first().copied().unwrap_or_default());
        let Ok((request, suppressed)) = Request::decode(message) else {
            let code = if unknown_sub_function(message) {
                Nrc::SUB_FUNCTION_NOT_SUPPORTED
            } else {
                Nrc::WRONG_LENGTH
            };
            return (Response::negative(service, code), false);
        };
        let own = self.handler.as_mut().and_then(|handler| handler(&request));
        let reply = own.unwrap_or_else(|| self.reply(request, secured, now));
        let response = reply.unwrap_or_else(|code| Response::negative(service, code));
        (response, suppressed)
    }

    #[allow(clippy::too_many_lines)] // one arm for each service
    fn reply(&mut self, request: Request, secured: bool, now: Duration) -> Reply {
        Ok(match request {
            Request::SessionControl(session) => {
                if session.name().is_none() {
                    return Err(Nrc::SUB_FUNCTION_NOT_SUPPORTED);
                }
                self.enter(session);
                Response::SessionControl {
                    session,
                    timing: Some(self.timing),
                }
            }
            Request::EcuReset(reset) => {
                if reset.name().is_none() {
                    return Err(Nrc::SUB_FUNCTION_NOT_SUPPORTED);
                }
                let shutdown = reset == Reset::ENABLE_RAPID_POWER_SHUTDOWN;
                if !shutdown && reset != Reset::DISABLE_RAPID_POWER_SHUTDOWN {
                    self.enter(Session::DEFAULT);
                    self.definitions.clear();
                    self.events.retain(|event| event.store);
                    self.events_on &= !self.events.is_empty();
                }
                Response::EcuReset {
                    reset,
                    power_down_time: shutdown.then_some(0xFF),
                }
            }
            Request::ClearDtcs { group, memory } => {
                if memory.is_some() {
                    return Err(Nrc::OUT_OF_RANGE);
                }
                let before = self.dtcs.len();
                self.dtcs
                    .retain(|dtc| group != DtcCode::ALL && dtc.code != group);
                if group != DtcCode::ALL && self.dtcs.len() == before {
                    return Err(Nrc::OUT_OF_RANGE);
                }
                let left = |code: &DtcCode| self.dtcs.iter().any(|dtc| dtc.code == *code);
                self.snapshots.retain(|(code, ..)| left(code));
                self.extended.retain(|(code, ..)| left(code));
                Response::ClearDtcs
            }
            Request::ReadDtcs(query) => Response::ReadDtcs(self.report(&query)?),
            Request::ReadData(ids) => {
                let mut records = Vec::new();
                for id in ids {
                    self.check_access(id, secured)?;
                    // Those that it doesn't have are left out.
                    if let Some(data) = self.read(id, true) {
                        records.push((id, data));
                    }
                }
                if records.is_empty() {
                    return Err(Nrc::OUT_OF_RANGE);
                }
                Response::ReadData(DataRecords::new(
                    records.iter().map(|(id, data)| (*id, data.as_slice())),
                ))
            }
            Request::ReadMemory(area) => Response::ReadMemory(self.at(area)?.to_vec()),
            Request::ReadScaling(id) => {
                let item = self.data.get(&id).and_then(|item| item.scaling.clone());
                let scaling = item.ok_or(Nrc::OUT_OF_RANGE)?;
                Response::ReadScaling { id, scaling }
            }
            Request::SecurityAccess { level, data } => self.security(level, &data, now)?,
            Request::CommunicationControl { control, .. } => {
                self.not_in_default()?;
                if control.name().is_none() {
                    return Err(Nrc::SUB_FUNCTION_NOT_SUPPORTED);
                }
                self.communication = control;
                Response::CommunicationControl(control)
            }
            Request::Authentication(request) => {
                Response::Authentication(self.authentication(request)?)
            }
            Request::ReadPeriodic { rate, ids } => self.set_periodic(rate, &ids, secured, now)?,
            Request::DefineData(definition) => self.define(definition, secured)?,
            Request::WriteData { id, data } => {
                self.check_access(id, secured)?;
                let item = self.writable(id)?;
                if data.len() != item.value.len() {
                    return Err(Nrc::WRONG_LENGTH);
                }
                self.set_data(id, data);
                Response::WriteData(id)
            }
            Request::IoControl { id, control, data } => {
                self.not_in_default()?;
                let item = self.writable(id)?;
                match control {
                    IoControl::RETURN_CONTROL => item.controlled = None,
                    IoControl::RESET_TO_DEFAULT => {
                        item.controlled = Some(alloc::vec![0; item.value.len()]);
                    }
                    IoControl::FREEZE => item.controlled = Some(item.current().to_vec()),
                    IoControl::ADJUST if data.len() == item.value.len() => {
                        item.controlled = Some(data);
                    }
                    IoControl::ADJUST => return Err(Nrc::WRONG_LENGTH),
                    _ => return Err(Nrc::OUT_OF_RANGE),
                }
                let data = item.current().to_vec();
                Response::IoControl { id, control, data }
            }
            Request::RoutineControl { control, id, data } => {
                if control.name().is_none() {
                    return Err(Nrc::SUB_FUNCTION_NOT_SUPPORTED);
                }
                let data = match self.routines.get_mut(&id) {
                    Some(routine) => routine(control, &data)?,
                    None if id == ERASE && control == RoutineControl::START => {
                        self.erase(&data)?;
                        Vec::new()
                    }
                    None => return Err(Nrc::OUT_OF_RANGE),
                };
                Response::RoutineControl { control, id, data }
            }
            Request::RequestDownload { format, area } => {
                self.can_program()?;
                self.at(area)?;
                no_format(format)?;
                self.begin(Target::Memory(area.address), Vec::new(), area.size)?;
                Response::RequestDownload {
                    max_block_len: self.max_block_len as u64,
                }
            }
            Request::RequestUpload { format, area } => {
                self.can_program()?;
                let data = self.at(area)?.to_vec();
                no_format(format)?;
                self.begin(Target::Client, data, area.size)?;
                Response::RequestUpload {
                    max_block_len: self.max_block_len as u64,
                }
            }
            Request::TransferData { counter, data } => self.transfer(counter, &data)?,
            Request::TransferExit(_) => self.finish_transfer()?,
            Request::FileTransfer(request) => self.file_transfer(request)?,
            Request::WriteMemory { area, data } => {
                self.not_in_default()?;
                self.at(area)?.copy_from_slice(&data);
                Response::WriteMemory(area)
            }
            Request::TesterPresent => Response::TesterPresent,
            Request::Secured(message) => {
                if secured {
                    return Err(Nrc::OUT_OF_RANGE);
                }
                let protect = self.protect.as_mut().ok_or(Nrc::SERVICE_NOT_SUPPORTED)?;
                let inside = protect
                    .unprotect(&message)
                    .map_err(|_| Nrc::SECURE_DATA_VERIFICATION_FAILED)?;
                // One without a response still has one here, as the outer request does.
                let (response, _) = self.answer(&inside, true, now);
                let response = Self::encode(&response);
                let protect = self.protect.as_mut().ok_or(Nrc::SERVICE_NOT_SUPPORTED)?;
                Response::Secured(
                    protect
                        .protect(&response)
                        .map_err(|_| Nrc::GENERAL_REJECT)?,
                )
            }
            Request::ControlDtcSetting { setting, .. } => {
                self.not_in_default()?;
                self.notices_faults = match setting {
                    1 => true,
                    2 => false,
                    _ => return Err(Nrc::SUB_FUNCTION_NOT_SUPPORTED),
                };
                Response::ControlDtcSetting(setting)
            }
            Request::ResponseOnEvent(request) => {
                Response::ResponseOnEvent(self.control_events(&request)?)
            }
            Request::LinkControl(control) => {
                self.not_in_default()?;
                match control {
                    LinkControl::VerifyFixed(_) | LinkControl::Verify(_) => {
                        self.verified_bitrate = true;
                    }
                    LinkControl::Transition if self.verified_bitrate => {
                        self.verified_bitrate = false;
                    }
                    LinkControl::Transition => return Err(Nrc::REQUEST_SEQUENCE_ERROR),
                }
                Response::LinkControl(control.kind())
            }
            Request::Other { .. } => return Err(Nrc::SERVICE_NOT_SUPPORTED),
        })
    }

    fn not_in_default(&self) -> Result<(), Nrc> {
        if self.session == Session::DEFAULT {
            return Err(Nrc::SERVICE_NOT_IN_SESSION);
        }
        Ok(())
    }

    /// Whether memory may be written.
    fn can_program(&self) -> Result<(), Nrc> {
        if self.session != Session::PROGRAMMING {
            return Err(Nrc::SERVICE_NOT_IN_SESSION);
        }
        if self.key.is_some() && self.unlocked.is_none() {
            return Err(Nrc::SECURITY_ACCESS_DENIED);
        }
        Ok(())
    }

    fn check_access(&self, id: u16, secured: bool) -> Result<(), Nrc> {
        let Some(item) = self.data.get(&id) else {
            return Ok(());
        };
        if item.authenticated && !self.authenticated {
            return Err(Nrc::AUTHENTICATION_REQUIRED);
        }
        if item.secured && !secured {
            return Err(Nrc::SECURE_DATA_REQUIRED);
        }
        Ok(())
    }

    fn writable(&mut self, id: u16) -> Result<&mut DataItem, Nrc> {
        let item = self.data.get_mut(&id).filter(|item| item.writable);
        let item = item.ok_or(Nrc::OUT_OF_RANGE)?;
        if item.level.is_some() && item.level != self.unlocked {
            return Err(Nrc::SECURITY_ACCESS_DENIED);
        }
        Ok(item)
    }

    /// The value of data, also of what the client defined. A definition may use others, but
    /// those not again others.
    fn read(&mut self, id: u16, definitions: bool) -> Option<Vec<u8>> {
        if id == ACTIVE_SESSION {
            return Some(alloc::vec![self.session.0]);
        }
        if let Some(item) = self.data.get(&id) {
            return Some(item.current().to_vec());
        }
        if !definitions {
            return None;
        }
        let mut data = Vec::new();
        for definition in self.definitions.get(&id)?.clone() {
            match definition {
                Definition::Data { parts, .. } => {
                    for part in parts {
                        let source = self.read(part.id, false)?;
                        let start = usize::from(part.position).checked_sub(1)?;
                        data.extend(source.get(start..start + usize::from(part.size))?);
                    }
                }
                Definition::Memory { areas, .. } => {
                    for area in areas {
                        data.extend_from_slice(self.at(area).ok()?);
                    }
                }
                Definition::Clear { .. } => {}
            }
        }
        Some(data)
    }

    fn at(&mut self, area: MemoryArea) -> Result<&mut [u8], Nrc> {
        let (start, memory) = self
            .memory
            .range_mut(..=area.address)
            .next_back()
            .ok_or(Nrc::OUT_OF_RANGE)?;
        let start = usize::try_from(area.address - start).map_err(|_| Nrc::OUT_OF_RANGE)?;
        let size = usize::try_from(area.size).map_err(|_| Nrc::OUT_OF_RANGE)?;
        let end = start.checked_add(size).ok_or(Nrc::OUT_OF_RANGE)?;
        memory
            .get_mut(start..end)
            .filter(|m| !m.is_empty())
            .ok_or(Nrc::OUT_OF_RANGE)
    }

    fn erase(&mut self, data: &[u8]) -> Result<(), Nrc> {
        self.can_program()?;
        let r = &mut crate::codec::Reader::new(data);
        let area = MemoryArea::read(r).and_then(|area| r.finish().map(|()| area));
        self.at(area.map_err(|_| Nrc::WRONG_LENGTH)?)?.fill(0xFF);
        Ok(())
    }

    #[allow(clippy::too_many_lines)] // one arm for each report
    fn report(&self, query: &DtcQuery) -> Result<DtcReport, Nrc> {
        let all = StatusMask::all();
        let status = |dtc: &Dtc| dtc.status.unwrap_or_default();
        let matching = |mask: StatusMask, severity: Option<u8>| {
            let severe = move |dtc: &&Dtc| {
                severity.is_none_or(|mask| dtc.severity.unwrap_or_default() & mask != 0)
            };
            let found = self
                .dtcs
                .iter()
                .filter(move |dtc| status(dtc).intersects(mask));
            found.filter(severe).copied().collect::<Vec<_>>()
        };
        // As lists without severities.
        let plain = |dtcs: Vec<Dtc>| {
            let dtcs = dtcs
                .iter()
                .map(|dtc| Dtc::new(dtc.code).with_status(status(dtc)));
            dtcs.collect::<Vec<_>>()
        };
        let severe = |dtcs: Vec<Dtc>| {
            let dtcs = dtcs.iter().map(|dtc| {
                let severity = dtc.severity.unwrap_or_default();
                let plain = Dtc::new(dtc.code)
                    .with_status(status(dtc))
                    .with_severity(severity);
                match query {
                    DtcQuery::WwhObd { .. } => plain,
                    _ => plain.with_functional_unit(dtc.functional_unit.unwrap_or_default()),
                }
            });
            dtcs.collect::<Vec<_>>()
        };
        let count = |dtcs: Vec<Dtc>| DtcReport::Count {
            report: query.report(),
            available: all,
            format: 1,
            count: u16::try_from(dtcs.len()).unwrap_or(u16::MAX),
        };
        let find = |code: DtcCode| {
            let found = self.dtcs.iter().find(|dtc| dtc.code == code);
            found.ok_or(Nrc::OUT_OF_RANGE)
        };
        let details = |code: DtcCode, records: Vec<u8>| {
            Ok(DtcReport::Details {
                report: query.report(),
                memory: None,
                code,
                status: status(find(code)?),
                records,
            })
        };
        let dtcs = match query {
            DtcQuery::CountByStatus(mask) => return Ok(count(matching(*mask, None))),
            DtcQuery::CountBySeverity { severity, status } => {
                return Ok(count(matching(*status, Some(*severity))));
            }
            DtcQuery::Snapshot { code, record } => {
                let mut records = Vec::new();
                for (_, number, values) in self
                    .snapshots
                    .iter()
                    .filter(|(c, n, _)| c == code && matches(*record, *n))
                {
                    let count = u8::try_from(values.len()).map_err(|_| Nrc::GENERAL_REJECT)?;
                    records.extend([*number, count]);
                    for (id, value) in values {
                        records.extend(id.to_be_bytes());
                        records.extend_from_slice(value);
                    }
                }
                return details(*code, records);
            }
            DtcQuery::ExtendedData { code, record } => {
                let mut records = Vec::new();
                for (_, number, data) in self
                    .extended
                    .iter()
                    .filter(|(c, n, _)| c == code && matches(*record, *n))
                {
                    records.push(*number);
                    records.extend_from_slice(data);
                }
                return details(*code, records);
            }
            DtcQuery::ByStatus(mask) => plain(matching(*mask, None)),
            DtcQuery::BySeverity { severity, status }
            | DtcQuery::WwhObd {
                severity, status, ..
            } => severe(matching(*status, Some(*severity))),
            DtcQuery::Severity(code) => severe(alloc::vec![*find(*code)?]),
            DtcQuery::Supported => plain(self.dtcs.clone()),
            DtcQuery::FirstFailed | DtcQuery::FirstConfirmed => {
                let mut dtcs = plain(matching(wanted(query), None));
                dtcs.truncate(1);
                dtcs
            }
            DtcQuery::LastFailed | DtcQuery::LastConfirmed => {
                let mut dtcs = plain(matching(wanted(query), None));
                dtcs.drain(..dtcs.len().saturating_sub(1));
                dtcs
            }
            DtcQuery::Permanent | DtcQuery::WwhObdPermanent { .. } => {
                plain(matching(StatusMask::CONFIRMED, None))
            }
            DtcQuery::Snapshots => {
                let records = self.snapshots.iter();
                records
                    .map(|(code, record, _)| Dtc::new(*code).with_record(*record))
                    .collect()
            }
            DtcQuery::FaultCounters => {
                let counters = self
                    .dtcs
                    .iter()
                    .filter_map(|dtc| Some((dtc, dtc.fault_counter?)));
                counters
                    .map(|(dtc, n)| Dtc::new(dtc.code).with_fault_counter(n))
                    .collect()
            }
            // It has only one memory.
            DtcQuery::InMemory { .. }
            | DtcQuery::SnapshotInMemory { .. }
            | DtcQuery::ExtendedDataInMemory { .. } => return Err(Nrc::OUT_OF_RANGE),
            DtcQuery::Other { .. } => return Err(Nrc::SUB_FUNCTION_NOT_SUPPORTED),
        };
        Ok(DtcReport::list(query, all, dtcs))
    }

    fn security(&mut self, level: u8, data: &[u8], now: Duration) -> Reply {
        self.not_in_default()?;
        let key = self.key.as_ref().ok_or(Nrc::SERVICE_NOT_SUPPORTED)?;
        if self.locked_until.is_some_and(|until| now < until) {
            return Err(Nrc::DELAY_NOT_EXPIRED);
        }
        self.locked_until = None;
        if level == 0 {
            return Err(Nrc::SUB_FUNCTION_NOT_SUPPORTED);
        }
        if level % 2 == 1 {
            let unlocked = self.unlocked == Some(level);
            self.asked = (!unlocked).then_some(level);
            let seed = if unlocked {
                alloc::vec![0; self.seed.len()]
            } else {
                self.seed.clone()
            };
            return Ok(Response::SecurityAccess { level, seed });
        }
        if self.asked.take() != Some(level - 1) {
            return Err(Nrc::REQUEST_SEQUENCE_ERROR);
        }
        if key(level - 1, &self.seed) != data {
            self.attempts += 1;
            if self.attempts < MAX_ATTEMPTS {
                return Err(Nrc::INVALID_KEY);
            }
            self.attempts = 0;
            self.locked_until = Some(now + LOCKED);
            return Err(Nrc::TOO_MANY_ATTEMPTS);
        }
        self.attempts = 0;
        self.unlocked = Some(level - 1);
        Ok(Response::SecurityAccess {
            level,
            seed: Vec::new(),
        })
    }

    fn authentication(
        &mut self,
        request: AuthenticationRequest,
    ) -> Result<AuthenticationResponse, Nrc> {
        // What came of a step.
        const DEAUTHENTICATED: u8 = 0x10;
        const PROVE_OWNERSHIP: u8 = 0x11;
        const COMPLETE: u8 = 0x12;
        const ACCEPTED: u8 = 0x00;
        const WITH_CERTIFICATES: u8 = 0x02;

        let verify = self.verify.as_ref().ok_or(Nrc::SERVICE_NOT_SUPPORTED)?;
        let new_challenge = || {
            if self.seed.is_empty() {
                alloc::vec![0x5A; 16]
            } else {
                self.seed.clone()
            }
        };
        let task = request.task();
        let mut response = AuthenticationResponse::new(task, ACCEPTED);
        match request {
            AuthenticationRequest::Deauthenticate => {
                self.authenticated = false;
                self.challenge = None;
                response.result = DEAUTHENTICATED;
            }
            AuthenticationRequest::VerifyCertificate { certificate, .. } => {
                if certificate.is_empty() {
                    return Err(Nrc::CERTIFICATE_INVALID);
                }
                response.result = PROVE_OWNERSHIP;
                response.challenge = new_challenge();
                self.certificate = certificate;
                self.challenge = Some(response.challenge.clone());
            }
            AuthenticationRequest::RequestChallenge { algorithm, .. } => {
                response.algorithm = algorithm;
                response.challenge = new_challenge();
                self.certificate.clear();
                self.challenge = Some(response.challenge.clone());
            }
            AuthenticationRequest::ProveOwnership { proof, .. } => {
                let challenge = self.challenge.take().ok_or(Nrc::REQUEST_SEQUENCE_ERROR)?;
                if self.certificate.is_empty() {
                    return Err(Nrc::REQUEST_SEQUENCE_ERROR);
                }
                if !verify(&self.certificate, &challenge, &proof) {
                    return Err(Nrc::OWNERSHIP_VERIFICATION_FAILED);
                }
                self.authenticated = true;
                response.result = COMPLETE;
            }
            AuthenticationRequest::AnswerChallenge(proof) => {
                let challenge = self.challenge.take().ok_or(Nrc::REQUEST_SEQUENCE_ERROR)?;
                if !self.certificate.is_empty() {
                    return Err(Nrc::REQUEST_SEQUENCE_ERROR);
                }
                if !verify(&[], &challenge, &proof.proof) {
                    return Err(Nrc::OWNERSHIP_VERIFICATION_FAILED);
                }
                self.authenticated = true;
                response.result = COMPLETE;
                response.algorithm = proof.algorithm;
            }
            AuthenticationRequest::Configuration => response.result = WITH_CERTIFICATES,
            // It has no certificate itself, and needs none for other things.
            AuthenticationRequest::VerifyCertificateBoth { .. }
            | AuthenticationRequest::TransmitCertificate { .. }
            | AuthenticationRequest::AnswerChallengeBoth(_) => {
                return Err(Nrc::SUB_FUNCTION_NOT_SUPPORTED);
            }
        }
        Ok(response)
    }

    fn set_periodic(
        &mut self,
        rate: PeriodicRate,
        ids: &[u8],
        secured: bool,
        now: Duration,
    ) -> Reply {
        self.not_in_default()?;
        if rate.name().is_none() {
            return Err(Nrc::OUT_OF_RANGE);
        }
        if rate == PeriodicRate::STOP {
            self.periodic
                .retain(|id, _| !ids.is_empty() && !ids.contains(id));
            return Ok(Response::ReadPeriodic);
        }
        for id in ids {
            let id = 0xF200 | u16::from(*id);
            self.check_access(id, secured)?;
            self.read(id, true).ok_or(Nrc::OUT_OF_RANGE)?;
        }
        self.periodic
            .extend(ids.iter().map(|id| (*id, (rate, now))));
        Ok(Response::ReadPeriodic)
    }

    fn define(&mut self, definition: Definition, secured: bool) -> Reply {
        let (kind, id) = match &definition {
            Definition::Data { id, parts } => {
                for part in parts {
                    // Defining must not get around what protects the data.
                    self.check_access(part.id, secured)?;
                    let length = self.read(part.id, false).ok_or(Nrc::OUT_OF_RANGE)?.len();
                    let end = usize::from(part.position) + usize::from(part.size);
                    if part.position == 0 || end > length + 1 {
                        return Err(Nrc::OUT_OF_RANGE);
                    }
                }
                (1, Some(*id))
            }
            Definition::Memory { id, areas } => {
                for area in areas {
                    self.at(*area)?;
                }
                (2, Some(*id))
            }
            Definition::Clear { id } => {
                match id {
                    Some(id) => drop(self.definitions.remove(id)),
                    None => self.definitions.clear(),
                }
                let gone = |id: &u8| !self.definitions.contains_key(&(0xF200 | u16::from(*id)));
                let data = &self.data;
                self.periodic
                    .retain(|p, _| data.contains_key(&(0xF200 | u16::from(*p))) || !gone(p));
                return Ok(Response::DefineData { kind: 3, id: *id });
            }
        };
        if let Some(id) = id {
            if !(0xF200..=0xF3FF).contains(&id) || self.data.contains_key(&id) {
                return Err(Nrc::OUT_OF_RANGE);
            }
            self.definitions.entry(id).or_default().push(definition);
        }
        Ok(Response::DefineData { kind, id })
    }

    fn begin(&mut self, target: Target, data: Vec<u8>, size: u64) -> Result<(), Nrc> {
        if self.transfer.is_some() {
            return Err(Nrc::CONDITIONS_NOT_CORRECT);
        }
        self.transfer = Some(Transfer {
            target,
            data,
            size: usize::try_from(size).map_err(|_| Nrc::OUT_OF_RANGE)?,
            position: 0,
            counter: 1,
            last: None,
        });
        Ok(())
    }

    fn transfer(&mut self, counter: u8, block: &[u8]) -> Reply {
        let room = self.max_block_len - 2;
        let transfer = self.transfer.as_mut().ok_or(Nrc::REQUEST_SEQUENCE_ERROR)?;
        if counter != transfer.counter {
            // The client didn't get the answer, so it asks again.
            let last = transfer
                .last
                .clone()
                .filter(|_| counter == transfer.counter.wrapping_sub(1));
            return last.ok_or(Nrc::WRONG_BLOCK_COUNTER);
        }
        let data = if let Target::Client = transfer.target {
            let rest = &transfer.data[transfer.position..];
            if rest.is_empty() {
                return Err(Nrc::REQUEST_SEQUENCE_ERROR);
            }
            let data = rest[..rest.len().min(room)].to_vec();
            transfer.position += data.len();
            data
        } else {
            if block.len() > room || block.is_empty() {
                return Err(Nrc::WRONG_LENGTH);
            }
            if transfer.data.len() + block.len() > transfer.size {
                return Err(Nrc::TRANSFER_SUSPENDED);
            }
            transfer.data.extend_from_slice(block);
            Vec::new()
        };
        transfer.counter = counter.wrapping_add(1);
        let response = Response::TransferData { counter, data };
        transfer.last = Some(response.clone());
        Ok(response)
    }

    fn finish_transfer(&mut self) -> Reply {
        let transfer = self.transfer.as_ref().ok_or(Nrc::REQUEST_SEQUENCE_ERROR)?;
        let done = match transfer.target {
            Target::Client => transfer.position == transfer.data.len(),
            _ => transfer.data.len() == transfer.size,
        };
        if !done {
            return Err(Nrc::REQUEST_SEQUENCE_ERROR);
        }
        if let Some(Transfer { target, data, .. }) = self.transfer.take() {
            match target {
                Target::Memory(address) => {
                    self.at(MemoryArea::new(address, data.len() as u64))?
                        .copy_from_slice(&data);
                }
                Target::File(path) => {
                    self.partial.remove(&path);
                    self.files.insert(path, data);
                }
                Target::Client => {}
            }
        }
        Ok(Response::TransferExit(Vec::new()))
    }

    fn file_transfer(&mut self, request: FileRequest) -> Reply {
        self.not_in_default()?;
        let mut response = FileResponse::new(request.mode(), self.max_block_len as u64);
        let upload = |file: &FileUpload| {
            if file.format != 0 {
                Err(Nrc::OUT_OF_RANGE)
            } else {
                Ok(file.size)
            }
        };
        match request {
            FileRequest::Add(file) if self.files.contains_key(&file.path) => {
                return Err(Nrc::OUT_OF_RANGE);
            }
            FileRequest::Add(file) | FileRequest::Replace(file) => {
                let size = upload(&file)?;
                self.begin(Target::File(file.path), Vec::new(), size)?;
            }
            FileRequest::Resume(file) => {
                let size = upload(&file)?;
                let data = self
                    .partial
                    .get(&file.path)
                    .cloned()
                    .ok_or(Nrc::OUT_OF_RANGE)?;
                response.position = data.len() as u64;
                self.begin(Target::File(file.path), data, size)?;
            }
            FileRequest::Delete { path } => {
                self.files.remove(&path).ok_or(Nrc::OUT_OF_RANGE)?;
            }
            FileRequest::Read { path, format } => {
                no_format(format)?;
                let data = self.files.get(&path).cloned().ok_or(Nrc::OUT_OF_RANGE)?;
                response.size = data.len() as u64;
                response.compressed_size = response.size;
                self.begin(Target::Client, data, response.size)?;
            }
            FileRequest::ReadDirectory { path } => {
                let inside = self.files.keys().filter(|name| name.starts_with(&path));
                let list = inside.fold(String::new(), |list, name| list + name + "\n");
                if list.is_empty() {
                    return Err(Nrc::OUT_OF_RANGE);
                }
                response.size = list.len() as u64;
                self.begin(Target::Client, list.into_bytes(), response.size)?;
            }
        }
        Ok(Response::FileTransfer(response))
    }

    fn control_events(&mut self, request: &EventRequest) -> Result<EventResponse, Nrc> {
        match &request.event {
            Event::Stop => self.events_on = false,
            Event::Start if self.events.is_empty() => return Err(Nrc::REQUEST_SEQUENCE_ERROR),
            Event::Start => self.events_on = true,
            Event::Clear => {
                self.events_on = false;
                self.events.clear();
            }
            Event::Report => {}
            Event::OnDtcStatus(_) | Event::OnChange(_) => {
                if request.window != WINDOW_INFINITE {
                    return Err(Nrc::OUT_OF_RANGE);
                }
                // Only what reads, as nobody checks it when the event happens.
                let service = request.response.first().map(|byte| Service(*byte));
                if !matches!(service, Some(Service::READ_DATA | Service::READ_DTCS)) {
                    return Err(Nrc::OUT_OF_RANGE);
                }
                self.events.retain(|event| event.event != request.event);
                self.events.push(request.clone());
            }
            Event::OnComparison(_) => return Err(Nrc::OUT_OF_RANGE),
            Event::Other { .. } => return Err(Nrc::SUB_FUNCTION_NOT_SUPPORTED),
        }
        let count = match request.event {
            Event::Report => u8::try_from(self.events.len()).unwrap_or(u8::MAX),
            _ => 0,
        };
        let mut response = EventResponse::new(request, count).map_err(|_| Nrc::GENERAL_REJECT)?;
        if request.event == Event::Report {
            for event in &self.events {
                response.record.push(event.kind());
                event
                    .put(&mut response.record)
                    .map_err(|_| Nrc::GENERAL_REJECT)?;
            }
        }
        Ok(response)
    }
}

/// It can neither decompress nor decrypt.
const fn no_format(format: u8) -> Result<(), Nrc> {
    if format == 0 {
        Ok(())
    } else {
        Err(Nrc::OUT_OF_RANGE)
    }
}

/// Whether a record was asked for, where `0xFF` asks for all.
const fn matches(asked: u8, record: u8) -> bool {
    asked == 0xFF || asked == record
}

/// The status that the first and last of these have.
const fn wanted(query: &DtcQuery) -> StatusMask {
    match query {
        DtcQuery::FirstFailed | DtcQuery::LastFailed => StatusMask::FAILED_SINCE_CLEAR,
        _ => StatusMask::CONFIRMED,
    }
}

const fn period(rate: PeriodicRate) -> Duration {
    match rate {
        PeriodicRate::SLOW => Duration::from_secs(1),
        PeriodicRate::MEDIUM => Duration::from_millis(200),
        _ => Duration::from_millis(50),
    }
}

/// Whether a message couldn't be read as its sub-function doesn't exist.
fn unknown_sub_function(message: &[u8]) -> bool {
    let [service, sub, ..] = message else {
        return false;
    };
    let sub = sub & 0x7F;
    match Service(*service) {
        Service::AUTHENTICATION => sub > 8,
        Service::DEFINE_DATA | Service::LINK_CONTROL => !(1..=3).contains(&sub),
        Service::TESTER_PRESENT => sub != 0,
        _ => false,
    }
}

#[cfg(feature = "std")]
pub use running::RunningServer;

#[cfg(feature = "std")]
mod running {
    use alloc::string::ToString as _;
    use alloc::sync::Arc;
    use core::sync::atomic::{AtomicBool, Ordering};
    use core::time::Duration;
    use std::sync::{Mutex, MutexGuard, PoisonError};
    use std::thread::{self, JoinHandle};
    use std::time::Instant;

    use canbus_core::{Error, ErrorKind};

    use super::Server;
    use crate::error::{Result, UdsError};
    use crate::transport::Transport;

    /// How long the thread waits for a request before it looks whether there is something to
    /// send, or whether to stop.
    const POLL: Duration = Duration::from_millis(10);

    /// A [`Server`] that a thread runs, until this is dropped.
    #[derive(Debug)]
    pub struct RunningServer {
        server: Arc<Mutex<Server>>,
        stop: Arc<AtomicBool>,
        thread: Option<JoinHandle<()>>,
    }

    impl RunningServer {
        /// The server, to look at it or change it. It doesn't answer while this is held.
        pub fn lock(&self) -> MutexGuard<'_, Server> {
            self.server.lock().unwrap_or_else(PoisonError::into_inner)
        }
    }

    impl Drop for RunningServer {
        fn drop(&mut self) {
            self.stop.store(true, Ordering::Relaxed);
            if let Some(thread) = self.thread.take() {
                // If one of the program's functions panicked, that was already reported.
                let _ = thread.join();
            }
        }
    }

    impl Server {
        /// Answers requests from a transport, in a thread.
        ///
        /// # Errors
        ///
        /// [`UdsError::Transport`] if there can be no thread.
        pub fn start(self, transport: impl Transport + Send + 'static) -> Result<RunningServer> {
            self.run(transport, None::<crate::Connection>)
        }

        /// Also answers the requests to all control units, that come from a second transport:
        /// a [`Connection`](crate::Connection) of the same endpoint, that receives from
        /// [`FUNCTIONAL`](crate::FUNCTIONAL).
        ///
        /// # Errors
        ///
        /// Those of [`Server::start`].
        pub fn start_with_functional(
            self,
            transport: impl Transport + Send + 'static,
            functional: impl Transport + Send + 'static,
        ) -> Result<RunningServer> {
            self.run(transport, Some(functional))
        }

        fn run(
            self,
            mut transport: impl Transport + Send + 'static,
            mut functional: Option<impl Transport + Send + 'static>,
        ) -> Result<RunningServer> {
            let server = Arc::new(Mutex::new(self));
            let stop = Arc::new(AtomicBool::new(false));
            let thread = thread::Builder::new()
                .name("canbus-uds-server".to_string())
                .spawn({
                    let (server, stop) = (Arc::clone(&server), Arc::clone(&stop));
                    move || {
                        let start = Instant::now();
                        let lock = || server.lock().unwrap_or_else(PoisonError::into_inner);
                        while !stop.load(Ordering::Relaxed) {
                            let next = {
                                let mut server = lock();
                                let message = server.poll_transmit(start.elapsed());
                                message.ok_or_else(|| server.next_wakeup())
                            };
                            let wait = match next {
                                Ok(message) => {
                                    // The client notices that an answer is missing.
                                    if is_closed(&transport.send(&message)) {
                                        return;
                                    }
                                    continue;
                                }
                                Err(next) => {
                                    let next = next.map(|t| t.saturating_sub(start.elapsed()));
                                    next.map_or(POLL, |t| t.min(POLL))
                                }
                            };
                            if let Some(functional) = &mut functional {
                                if let Ok(Some(request)) = functional.recv(Some(Duration::ZERO)) {
                                    lock().on_request(&request, true, start.elapsed());
                                    continue;
                                }
                            }
                            let received = transport.recv(Some(wait));
                            if is_closed(&received) {
                                return;
                            }
                            // An incomplete request has no answer.
                            if let Ok(Some(request)) = received {
                                lock().on_request(&request, false, start.elapsed());
                            }
                        }
                    }
                });
            let thread = thread.map_err(|e| {
                Error::new(ErrorKind::Initialization, "can't start a thread").with_source(e)
            })?;
            Ok(RunningServer {
                server,
                stop,
                thread: Some(thread),
            })
        }
    }

    fn is_closed<T>(result: &Result<T>) -> bool {
        matches!(result, Err(UdsError::Transport(e)) if e.kind() == ErrorKind::Closed)
    }
}
