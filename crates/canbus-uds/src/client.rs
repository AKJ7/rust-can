//! [`Client`]: a tester that asks one control unit.

use alloc::collections::VecDeque;
use alloc::format;
use alloc::string::ToString as _;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::time::Duration;
use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use canbus_core::{Error, ErrorKind};

use crate::auth::{AuthenticationRequest, AuthenticationResponse};
use crate::dtc::{Dtc, DtcCode, DtcQuery, DtcReport, StatusMask};
use crate::error::{Result, UdsError};
use crate::event::{EventRequest, EventResponse};
use crate::exchange::{Exchange, Step, Timing};
use crate::file::{FileRequest, FileResponse, FileUpload};
use crate::memory::MemoryArea;
use crate::message::{DataPart, Definition, LinkControl, Request, Response, SessionTiming};
use crate::service::{
    CommunicationControl, CommunicationType, IoControl, PeriodicRate, Reset, RoutineControl,
    Service, Session,
};
use crate::transport::Transport;

/// How many messages that nobody asked for are kept.
const QUEUE_SIZE: usize = 1024;
/// How long [`Client::listen`] keeps others from sending.
const LISTEN: Duration = Duration::from_millis(20);
/// The longest message of ISO-TP without its extension of 2016.
const MAX_MESSAGE: usize = 4095;

/// Asks a control unit, blocking.
///
/// - **Answers:** each method waits as long as [`Timing`] says, and longer if the control unit
///   asks for it. A refusal is an error, [`UdsError::Negative`].
/// - **Several threads** can use it at once. One request runs at a time, as the standard
///   demands.
/// - **Nothing is repeated** by itself but what the control unit was too busy for.
///
/// ```
/// use std::time::Duration;
/// use canbus::{BusConfig, id};
/// use canbus_isotp::{Address, Config, IsoTp};
/// use canbus_uds::{Client, DataItem, Server, Session};
///
/// let (request, response) = (id::standard(0x7E0)?, id::standard(0x7E8)?);
/// let open = || canbus::open(BusConfig::virtual_("uds-example"));
///
/// // A simulated control unit
/// let bus = IsoTp::new(open()?, Address::normal(response, request), Config::default())?;
/// let server = Server::new().with_data(0xF190, DataItem::new(*b"WVWZZZ1JZXW000001"));
/// let ecu = server.start(bus)?;
///
/// let bus = IsoTp::new(open()?, Address::normal(request, response), Config::default())?;
/// let client = Client::new(bus);
/// client.session(Session::EXTENDED)?;
/// client.keep_alive(Duration::from_secs(2))?;
/// assert_eq!(client.read_data(0xF190)?, b"WVWZZZ1JZXW000001");
/// # Ok::<(), canbus::Error>(())
/// ```
#[derive(Debug)]
pub struct Client<T: Transport> {
    inner: Arc<Mutex<Inner<T>>>,
    keep_alive: Mutex<Option<KeepAlive>>,
    max_block_len: usize,
}

#[derive(Debug)]
struct Inner<T> {
    transport: T,
    timing: Timing,
    /// What the session asks for.
    session: Option<SessionTiming>,
    /// What the time of an [`Exchange`] counts from.
    start: Instant,
    /// Messages that no request was about.
    unasked: VecDeque<Vec<u8>>,
    last_sent: Instant,
    /// How often to send `TesterPresent` when nothing else is.
    interval: Option<Duration>,
}

#[derive(Debug)]
struct KeepAlive {
    /// The thread ends when this is dropped.
    stop: Option<Sender<()>>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for KeepAlive {
    fn drop(&mut self) {
        drop(self.stop.take());
        if let Some(thread) = self.thread.take() {
            // It doesn't panic.
            let _ = thread.join();
        }
    }
}

impl<T: Transport> Inner<T> {
    fn now(&self) -> Duration {
        self.start.elapsed()
    }

    fn keep(&mut self, message: Vec<u8>) {
        // A refusal of the TesterPresent in the background is of no use to anybody.
        if message.first() == Some(&0x7F) && message.get(1) == Some(&Service::TESTER_PRESENT.0) {
            return;
        }
        if self.unasked.len() == QUEUE_SIZE {
            self.unasked.pop_front();
        }
        self.unasked.push_back(message);
    }

    /// Takes what has already arrived, so that it isn't mistaken for an answer.
    fn drain(&mut self) -> Result<()> {
        // Not for ever, if a control unit never stops sending.
        for _ in 0..QUEUE_SIZE {
            match self.transport.recv(Some(Duration::ZERO)) {
                Ok(Some(message)) => self.keep(message),
                Ok(None) => break,
                // A message that didn't arrive completely, and wasn't asked for.
                Err(UdsError::Transport(e))
                    if matches!(e.kind(), ErrorKind::Timeout | ErrorKind::Operation) => {}
                // One that couldn't be read.
                Err(UdsError::Malformed(_)) => {}
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }

    fn exchange(&mut self, request: &[u8]) -> Result<Option<Vec<u8>>> {
        self.drain()?;
        let timing = match self.session {
            Some(session) => self.timing.in_session(session),
            None => self.timing,
        };
        let mut exchange = Exchange::new(request, timing, self.now());
        loop {
            let now = self.now();
            match exchange.poll(now) {
                Step::Send => {
                    self.transport.send(request)?;
                    self.last_sent = Instant::now();
                    exchange.sent(self.now());
                }
                Step::Wait(until) => {
                    let wait = until.saturating_sub(now);
                    if let Some(message) = self.transport.recv(Some(wait))? {
                        if !exchange.on_message(&message, self.now()) {
                            self.keep(message);
                        }
                    }
                }
                Step::Done(result) => return result,
            }
        }
    }

    /// Sends `TesterPresent` if it is time, and returns when to look again.
    fn stay(&mut self) -> Option<Duration> {
        let interval = self.interval?;
        let due = interval.saturating_sub(self.last_sent.elapsed());
        if !due.is_zero() {
            return Some(due);
        }
        // If the bus fails, the next request says so.
        let _ = self.transport.send(&[Service::TESTER_PRESENT.0, 0x80]);
        self.last_sent = Instant::now();
        Some(interval)
    }
}

impl<T: Transport> Client<T> {
    /// Uses a transport for one control unit.
    pub fn new(transport: T) -> Self {
        let now = Instant::now();
        Self {
            inner: Arc::new(Mutex::new(Inner {
                transport,
                timing: Timing::default(),
                session: None,
                start: now,
                unasked: VecDeque::new(),
                last_sent: now,
                interval: None,
            })),
            keep_alive: Mutex::new(None),
            max_block_len: MAX_MESSAGE,
        }
    }

    /// With other times to wait.
    #[must_use]
    pub fn with_timing(self, timing: Timing) -> Self {
        self.lock().timing = timing;
        self
    }

    /// With a limit for messages that carry the data of memory and files: 4095 bytes by
    /// default. The control unit has its own limit too.
    #[must_use]
    pub const fn with_max_block_len(mut self, max_block_len: usize) -> Self {
        self.max_block_len = max_block_len;
        self
    }

    fn lock(&self) -> MutexGuard<'_, Inner<T>> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    // Requests of any kind

    /// Sends an encoded request and returns the answer as it is. `None` means that no
    /// positive response was asked for, and that there was no refusal.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Negative`] if the control unit refuses.
    /// - [`UdsError::Timeout`] if it doesn't answer.
    /// - [`UdsError::Transport`] if sending or receiving fails.
    pub fn request_raw(&self, request: &[u8]) -> Result<Option<Vec<u8>>> {
        self.lock().exchange(request)
    }

    /// Sends a request and returns the answer.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request_raw`], [`UdsError::Invalid`] if the request can't be sent
    /// like this, and [`UdsError::Malformed`] if the answer is not as it should be.
    pub fn request(&self, request: &Request) -> Result<Response> {
        let answer = self.request_raw(&request.encode()?)?;
        Response::decode(&answer.ok_or(UdsError::Timeout)?)
    }

    /// Sends a request that asks for no positive response, and waits
    /// [a moment](Timing::refusal) for a refusal.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`], but no answer is what is expected.
    pub fn request_without_response(&self, request: &Request) -> Result<()> {
        self.request_raw(&request.encode_without_response()?)
            .map(drop)
    }

    /// Receives a message that no request was about: periodic data, events, and answers that
    /// came too late. Waits at most `timeout`; `Ok(None)` means that it ran out.
    ///
    /// Those that come during a request are kept, up to 1024.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if receiving fails, and [`UdsError::Malformed`] if the message
    /// is not as it should be.
    pub fn listen(&self, timeout: Duration) -> Result<Option<Response>> {
        let start = Instant::now();
        loop {
            let mut inner = self.lock();
            inner.stay();
            if let Some(message) = inner.unasked.pop_front() {
                return Response::decode(&message).map(Some);
            }
            let left = timeout.saturating_sub(start.elapsed());
            if let Some(message) = inner.transport.recv(Some(left.min(LISTEN)))? {
                inner.keep(message);
            } else if left.is_zero() {
                return Ok(None);
            }
            drop(inner);
            // Lets other threads have it.
            thread::yield_now();
        }
    }

    // Sessions

    /// Changes the session. Its times are kept from then on, if they are longer than those of
    /// [`Timing`].
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn session(&self, session: Session) -> Result<Option<SessionTiming>> {
        match self.request(&Request::SessionControl(session))? {
            Response::SessionControl { timing, .. } => {
                self.lock().session = timing;
                Ok(timing)
            }
            other => Err(unexpected(&other)),
        }
    }

    /// Restarts the control unit. It is in the default session afterwards.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn reset(&self, reset: Reset) -> Result<()> {
        self.request(&Request::EcuReset(reset))?;
        self.lock().session = None;
        Ok(())
    }

    /// Tells the control unit that somebody is here, once.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn tester_present(&self) -> Result<()> {
        self.request(&Request::TesterPresent).map(drop)
    }

    /// Sends `TesterPresent` from a thread whenever nothing else was sent for this long, so
    /// that the control unit stays in the session. It gives up after 5 s, so 2 s is usual.
    /// The control unit doesn't answer it.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Invalid`] if the interval is zero.
    /// - [`UdsError::Transport`] if there can be no thread.
    pub fn keep_alive(&self, interval: Duration) -> Result<()>
    where
        T: Send + 'static,
    {
        if interval.is_zero() {
            return Err(UdsError::invalid("the interval has to be longer than zero"));
        }
        self.stop_keep_alive();
        self.lock().interval = Some(interval);
        let (stop, stopped) = mpsc::channel();
        let inner = Arc::clone(&self.inner);
        let thread = thread::Builder::new()
            .name("canbus-uds".to_string())
            .spawn(move || {
                let mut wait = interval;
                while stopped.recv_timeout(wait) == Err(RecvTimeoutError::Timeout) {
                    let mut inner = inner.lock().unwrap_or_else(PoisonError::into_inner);
                    wait = inner.stay().unwrap_or(interval);
                }
            })
            .map_err(|e| {
                Error::new(ErrorKind::Initialization, "can't start a thread").with_source(e)
            })?;
        let mut slot = self
            .keep_alive
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        *slot = Some(KeepAlive {
            stop: Some(stop),
            thread: Some(thread),
        });
        Ok(())
    }

    /// Ends [`Client::keep_alive`].
    pub fn stop_keep_alive(&self) {
        self.lock().interval = None;
        let mut slot = self
            .keep_alive
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        *slot = None;
    }

    // Data

    /// Reads the data of an identifier.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn read_data(&self, id: u16) -> Result<Vec<u8>> {
        match self.request(&Request::ReadData(alloc::vec![id]))? {
            Response::ReadData(data) => Ok(data.single(id)?.to_vec()),
            other => Err(unexpected(&other)),
        }
    }

    /// Reads several at once. The answer doesn't say how long each is, so `length` has to, but
    /// for the last.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`] and
    /// [`DataRecords::split`](crate::DataRecords::split).
    pub fn read_several(
        &self,
        ids: &[u16],
        length: impl Fn(u16) -> Option<usize>,
    ) -> Result<Vec<(u16, Vec<u8>)>> {
        match self.request(&Request::ReadData(ids.to_vec()))? {
            Response::ReadData(data) => data.split(ids, length),
            other => Err(unexpected(&other)),
        }
    }

    /// Writes the data of an identifier.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn write_data(&self, id: u16, data: impl Into<Vec<u8>>) -> Result<()> {
        let data = data.into();
        self.request(&Request::WriteData { id, data }).map(drop)
    }

    /// Asks how to understand some data. See [`scaling`](crate::scaling).
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn read_scaling(&self, id: u16) -> Result<Vec<u8>> {
        match self.request(&Request::ReadScaling(id))? {
            Response::ReadScaling { scaling, .. } => Ok(scaling),
            other => Err(unexpected(&other)),
        }
    }

    /// Defines an identifier from parts of other data.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn define_data(&self, id: u16, parts: impl Into<Vec<DataPart>>) -> Result<()> {
        let parts = parts.into();
        self.define(Definition::Data { id, parts })
    }

    /// Defines an identifier from parts of the memory.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn define_memory(&self, id: u16, areas: impl Into<Vec<MemoryArea>>) -> Result<()> {
        let areas = areas.into();
        self.define(Definition::Memory { id, areas })
    }

    /// Forgets the definition of an identifier, or of all.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn clear_definition(&self, id: Option<u16>) -> Result<()> {
        self.define(Definition::Clear { id })
    }

    fn define(&self, definition: Definition) -> Result<()> {
        self.request(&Request::DefineData(definition)).map(drop)
    }

    /// Asks for data again and again, by the last bytes of the identifiers `0xF200` to
    /// `0xF2FF`. [`Client::listen`] receives it, if it is sent like a response. Some control
    /// units send it in frames with another identifier, which a transport doesn't see.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn read_periodic(&self, rate: PeriodicRate, ids: impl Into<Vec<u8>>) -> Result<()> {
        let ids = ids.into();
        self.request(&Request::ReadPeriodic { rate, ids }).map(drop)
    }

    /// Ends [`Client::read_periodic`], for all if there are no identifiers.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn stop_periodic(&self, ids: impl Into<Vec<u8>>) -> Result<()> {
        self.read_periodic(PeriodicRate::STOP, ids)
    }

    // Fault codes

    /// The fault codes that have one of these bits in their status.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn read_dtcs(&self, status: StatusMask) -> Result<Vec<Dtc>> {
        match self.query_dtcs(DtcQuery::ByStatus(status))? {
            DtcReport::List { dtcs, .. } => Ok(dtcs),
            _ => Err(UdsError::malformed("the report has no fault codes")),
        }
    }

    /// Any report about fault codes.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn query_dtcs(&self, query: DtcQuery) -> Result<DtcReport> {
        match self.request(&Request::ReadDtcs(query))? {
            Response::ReadDtcs(report) => Ok(report),
            other => Err(unexpected(&other)),
        }
    }

    /// Forgets fault codes: one, a group of them, or [`DtcCode::ALL`].
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn clear_dtcs(&self, group: DtcCode) -> Result<()> {
        let request = Request::ClearDtcs {
            group,
            memory: None,
        };
        self.request(&request).map(drop)
    }

    /// Whether the control unit notices faults.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn control_dtc_setting(&self, on: bool) -> Result<()> {
        let request = Request::ControlDtcSetting {
            setting: if on { 1 } else { 2 },
            data: Vec::new(),
        };
        self.request(&request).map(drop)
    }

    // Access

    /// Unlocks a level: asks for its seed, and sends the key that `key` makes of it. The
    /// manufacturer knows how. Does nothing if it is unlocked already.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`], [`UdsError::Invalid`] if the level is even, as those are
    /// for keys, and those of `key`.
    pub fn security_access(
        &self,
        level: u8,
        key: impl FnOnce(&[u8]) -> Result<Vec<u8>>,
    ) -> Result<()> {
        if level % 2 == 0 {
            return Err(UdsError::invalid("the level of a seed is odd"));
        }
        let seed = match self.request(&Request::SecurityAccess {
            level,
            data: Vec::new(),
        })? {
            Response::SecurityAccess { seed, .. } => seed,
            other => return Err(unexpected(&other)),
        };
        if seed.iter().all(|byte| *byte == 0) {
            return Ok(());
        }
        let request = Request::SecurityAccess {
            level: level + 1,
            data: key(&seed)?,
        };
        self.request(&request).map(drop)
    }

    /// One step of an authentication.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn authentication(&self, step: AuthenticationRequest) -> Result<AuthenticationResponse> {
        match self.request(&Request::Authentication(step))? {
            Response::Authentication(response) => Ok(response),
            other => Err(unexpected(&other)),
        }
    }

    /// Shows a certificate, and proves with `sign`, which signs the control unit's challenge,
    /// that it is the client's own. Without a session key.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`] and of `sign`.
    pub fn authenticate(
        &self,
        certificate: impl Into<Vec<u8>>,
        sign: impl FnOnce(&[u8]) -> Result<Vec<u8>>,
    ) -> Result<AuthenticationResponse> {
        let response = self.authentication(AuthenticationRequest::VerifyCertificate {
            configuration: 0,
            certificate: certificate.into(),
            challenge: Vec::new(),
        })?;
        self.authentication(AuthenticationRequest::ProveOwnership {
            proof: sign(&response.challenge)?,
            ephemeral_key: Vec::new(),
        })
    }

    // Control

    /// Which messages the control unit may receive and send.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn control_communication(
        &self,
        control: CommunicationControl,
        kind: CommunicationType,
    ) -> Result<()> {
        let request = Request::CommunicationControl {
            control,
            kind,
            node: None,
        };
        self.request(&request).map(drop)
    }

    /// Controls an input or output, and returns its state. `data` is the state it should have
    /// and which parts are meant, if the control needs that.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn control_io(
        &self,
        id: u16,
        control: IoControl,
        data: impl Into<Vec<u8>>,
    ) -> Result<Vec<u8>> {
        let data = data.into();
        match self.request(&Request::IoControl { id, control, data })? {
            Response::IoControl { data, .. } => Ok(data),
            other => Err(unexpected(&other)),
        }
    }

    /// Starts a routine, and returns what it says.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn start_routine(&self, id: u16, data: impl Into<Vec<u8>>) -> Result<Vec<u8>> {
        self.control_routine(RoutineControl::START, id, data)
    }

    /// Stops a routine, and returns what it says.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn stop_routine(&self, id: u16) -> Result<Vec<u8>> {
        self.control_routine(RoutineControl::STOP, id, [])
    }

    /// The results of a routine.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn routine_results(&self, id: u16) -> Result<Vec<u8>> {
        self.control_routine(RoutineControl::RESULTS, id, [])
    }

    /// Does something with a routine, with parameters.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn control_routine(
        &self,
        control: RoutineControl,
        id: u16,
        data: impl Into<Vec<u8>>,
    ) -> Result<Vec<u8>> {
        let data = data.into();
        match self.request(&Request::RoutineControl { control, id, data })? {
            Response::RoutineControl { data, .. } => Ok(data),
            other => Err(unexpected(&other)),
        }
    }

    /// Sets up, starts or stops events. [`Client::listen`] receives them.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn control_events(&self, event: EventRequest) -> Result<EventResponse> {
        match self.request(&Request::ResponseOnEvent(event))? {
            Response::ResponseOnEvent(response) => Ok(response),
            other => Err(unexpected(&other)),
        }
    }

    /// Asks whether another bitrate is possible. Then
    /// [`Client::request_without_response`] with [`LinkControl::Transition`] changes to it,
    /// after which the bus has to be opened again.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn verify_bitrate(&self, bitrate: u32) -> Result<()> {
        let request = Request::LinkControl(LinkControl::Verify(bitrate));
        self.request(&request).map(drop)
    }

    // Memory

    /// Reads memory, in one message.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn read_memory(&self, area: MemoryArea) -> Result<Vec<u8>> {
        match self.request(&Request::ReadMemory(area))? {
            Response::ReadMemory(data) => Ok(data),
            other => Err(unexpected(&other)),
        }
    }

    /// Writes memory, in one message.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn write_memory(&self, area: MemoryArea, data: impl Into<Vec<u8>>) -> Result<()> {
        let data = data.into();
        self.request(&Request::WriteMemory { area, data }).map(drop)
    }

    /// Announces data for the memory. Returns how long the messages of
    /// [`Client::transfer_data`] may be, with their first two bytes.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn request_download(&self, area: MemoryArea, format: u8) -> Result<u64> {
        match self.request(&Request::RequestDownload { format, area })? {
            Response::RequestDownload { max_block_len } => Ok(max_block_len),
            other => Err(unexpected(&other)),
        }
    }

    /// Asks for the data of the memory. Returns how long the answers of
    /// [`Client::transfer_data`] are at most, with their first two bytes.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn request_upload(&self, area: MemoryArea, format: u8) -> Result<u64> {
        match self.request(&Request::RequestUpload { format, area })? {
            Response::RequestUpload { max_block_len } => Ok(max_block_len),
            other => Err(unexpected(&other)),
        }
    }

    /// Sends a block of data, or asks for one. The counter starts at 1 and goes on with 0
    /// after 255.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn transfer_data(&self, counter: u8, data: impl Into<Vec<u8>>) -> Result<Vec<u8>> {
        let data = data.into();
        match self.request(&Request::TransferData { counter, data })? {
            Response::TransferData { data, .. } => Ok(data),
            other => Err(unexpected(&other)),
        }
    }

    /// Ends the transfer. `data` is what the manufacturer wants with it, such as a checksum.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn transfer_exit(&self, data: impl Into<Vec<u8>>) -> Result<Vec<u8>> {
        match self.request(&Request::TransferExit(data.into()))? {
            Response::TransferExit(data) => Ok(data),
            other => Err(unexpected(&other)),
        }
    }

    /// Writes data to the memory: announces it, sends it in blocks, and ends the transfer.
    /// `progress` learns how many bytes were taken.
    ///
    /// If this fails, the memory is incomplete. Nothing is repeated.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn download(
        &self,
        area: MemoryArea,
        format: u8,
        data: &[u8],
        progress: impl FnMut(u64),
    ) -> Result<()> {
        let length = self.request_download(area, format)?;
        self.send_blocks(length, data, 0, progress)?;
        self.transfer_exit([]).map(drop)
    }

    /// Reads data from the memory in blocks. With a format other than 0, it is compressed or
    /// encrypted, and shorter or longer than the area; it ends then with a block that is not
    /// full.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn upload(
        &self,
        area: MemoryArea,
        format: u8,
        progress: impl FnMut(u64),
    ) -> Result<Vec<u8>> {
        let length = self.request_upload(area, format)?;
        let size = (format == 0).then_some(area.size);
        let data = self.receive_blocks(length, size, progress)?;
        self.transfer_exit([])?;
        Ok(data)
    }

    /// Sends data in blocks, each up to `max_block_len` long with its first two bytes. Repeats
    /// a block that had no answer up to `retries` times.
    pub(crate) fn send_blocks(
        &self,
        max_block_len: u64,
        data: &[u8],
        retries: u32,
        mut progress: impl FnMut(u64),
    ) -> Result<()> {
        let size = self.block_size(max_block_len)?;
        let (mut counter, mut done) = (1_u8, 0);
        for block in data.chunks(size) {
            let mut left = retries;
            loop {
                match self.transfer_data(counter, block) {
                    // The control unit knows a block that it already has by its counter.
                    Err(UdsError::Timeout) if left > 0 => left -= 1,
                    result => break result.map(drop)?,
                }
            }
            counter = counter.wrapping_add(1);
            done += block.len() as u64;
            progress(done);
        }
        Ok(())
    }

    fn receive_blocks(
        &self,
        max_block_len: u64,
        size: Option<u64>,
        mut progress: impl FnMut(u64),
    ) -> Result<Vec<u8>> {
        // The control unit decides how long its blocks are.
        let full = max_block_len.saturating_sub(2);
        let mut data = Vec::new();
        let mut counter = 1_u8;
        while size.is_none_or(|size| (data.len() as u64) < size) {
            let block = self.transfer_data(counter, [])?;
            data.extend_from_slice(&block);
            if size.is_some_and(|size| data.len() as u64 > size) {
                return Err(UdsError::malformed("more data came than was asked for"));
            }
            progress(data.len() as u64);
            match size {
                Some(_) if block.is_empty() => {
                    return Err(UdsError::malformed("the data ended too early"));
                }
                None if (block.len() as u64) < full || block.is_empty() => break,
                _ => {}
            }
            counter = counter.wrapping_add(1);
        }
        Ok(data)
    }

    fn block_size(&self, max_block_len: u64) -> Result<usize> {
        let length = usize::try_from(max_block_len).unwrap_or(usize::MAX);
        let length = length.min(self.max_block_len);
        if length < 3 {
            let what = format!("blocks of {length} bytes have no room for data");
            return Err(UdsError::malformed(what));
        }
        Ok(length - 2)
    }

    // Files

    /// Asks to do something with a file. The data follows with [`Client::transfer_data`].
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn request_file(&self, request: FileRequest) -> Result<FileResponse> {
        match self.request(&Request::FileTransfer(request))? {
            Response::FileTransfer(response) => Ok(response),
            other => Err(unexpected(&other)),
        }
    }

    /// Writes a file, or replaces it if `replace` is set.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn write_file(
        &self,
        path: &str,
        data: &[u8],
        replace: bool,
        progress: impl FnMut(u64),
    ) -> Result<()> {
        let file = FileUpload::new(path, data.len() as u64);
        let request = if replace {
            FileRequest::Replace(file)
        } else {
            FileRequest::Add(file)
        };
        let length = self.request_file(request)?.max_block_len;
        self.send_blocks(length, data, 0, progress)?;
        self.transfer_exit([]).map(drop)
    }

    /// Goes on with a file whose transfer was interrupted, where the control unit says.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn resume_file(&self, path: &str, data: &[u8], progress: impl FnMut(u64)) -> Result<()> {
        let request = FileRequest::Resume(FileUpload::new(path, data.len() as u64));
        let response = self.request_file(request)?;
        let position = usize::try_from(response.position).unwrap_or(usize::MAX);
        let rest = data
            .get(position..)
            .ok_or_else(|| UdsError::malformed("the file is to go on after its end"))?;
        self.send_blocks(response.max_block_len, rest, 0, progress)?;
        self.transfer_exit([]).map(drop)
    }

    /// Reads a file.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn read_file(&self, path: &str, progress: impl FnMut(u64)) -> Result<Vec<u8>> {
        let path = path.to_string();
        self.receive_file(FileRequest::Read { path, format: 0 }, progress)
    }

    /// Lists a directory. How the list looks, the manufacturer knows.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn read_directory(&self, path: &str) -> Result<Vec<u8>> {
        let path = path.to_string();
        self.receive_file(FileRequest::ReadDirectory { path }, |_| {})
    }

    fn receive_file(&self, request: FileRequest, progress: impl FnMut(u64)) -> Result<Vec<u8>> {
        let response = self.request_file(request)?;
        let size = if response.mode == 4 {
            response.compressed_size
        } else {
            response.size
        };
        let data = self.receive_blocks(response.max_block_len, Some(size), progress)?;
        self.transfer_exit([])?;
        Ok(data)
    }

    /// Deletes a file.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`].
    pub fn delete_file(&self, path: &str) -> Result<()> {
        let path = path.to_string();
        self.request_file(FileRequest::Delete { path }).map(drop)
    }
}

fn unexpected(response: &Response) -> UdsError {
    UdsError::malformed(format!("an answer to {} came instead", response.service()))
}
