//! [`Connection`]: a tester's connection to a gateway or node.

use std::collections::VecDeque;
use std::net::{SocketAddr, TcpStream, ToSocketAddrs};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use canbus_core::{Error, ErrorKind};
use canbus_uds::Transport;

use crate::codes::{ActivationCode, ActivationType, DiagnosticNackCode, NackCode, Version};
use crate::error::{DoipError, Result};
use crate::link::Link;
use crate::message::{Assembler, Message};

/// How many messages each target keeps.
const QUEUE_SIZE: usize = 1024;

/// How to connect.
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct Config {
    /// The tester's address: 0x0E00 by default. External testers have 0x0E00 to 0x0FFF.
    pub source: u16,
    /// The version of the protocol: that of 2012 by default. A vehicle says in its
    /// [`Vehicle`](crate::Vehicle) which one it speaks.
    pub version: Version,
    /// What the tester wants to do.
    pub activation: ActivationType,
    /// The manufacturer's own data for the activation.
    pub oem: Option<[u8; 4]>,
    /// How long to wait for a connection, and for the answers of the gateway itself: 2 s by
    /// default.
    pub timeout: Duration,
    /// The longest message that is taken: 16 MB by default.
    pub max_len: usize,
    /// How to encrypt the connection, and which name the certificate has to be for.
    #[cfg(feature = "tls")]
    pub tls: Option<(
        Arc<rustls::ClientConfig>,
        rustls::pki_types::ServerName<'static>,
    )>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            source: 0x0E00,
            version: Version::V2012,
            activation: ActivationType::DEFAULT,
            oem: None,
            timeout: Duration::from_secs(2),
            max_len: 16 << 20,
            #[cfg(feature = "tls")]
            tls: None,
        }
    }
}

impl Config {
    /// With [`Config::source`].
    #[must_use]
    pub const fn with_source(mut self, source: u16) -> Self {
        self.source = source;
        self
    }

    /// With [`Config::version`].
    #[must_use]
    pub const fn with_version(mut self, version: Version) -> Self {
        self.version = version;
        self
    }

    /// With [`Config::activation`] and [`Config::oem`].
    #[must_use]
    pub const fn with_activation(mut self, kind: ActivationType, oem: Option<[u8; 4]>) -> Self {
        self.activation = kind;
        self.oem = oem;
        self
    }

    /// With [`Config::timeout`].
    #[must_use]
    pub const fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// With [`Config::max_len`].
    #[must_use]
    pub const fn with_max_len(mut self, max_len: usize) -> Self {
        self.max_len = max_len;
        self
    }

    /// Encrypts the connection. The port is [`TLS_PORT`](crate::TLS_PORT) then, as a rule.
    ///
    /// The certificates of vehicles come from their manufacturers, so the roots of `config` are
    /// theirs, not those of the web. A certificate of the tester's own is part of it too.
    #[cfg(feature = "tls")]
    #[must_use]
    pub fn with_tls(
        mut self,
        config: Arc<rustls::ClientConfig>,
        name: rustls::pki_types::ServerName<'static>,
    ) -> Self {
        self.tls = Some((config, name));
        self
    }
}

/// A connection to a gateway or node, over which any number of control units can be asked.
///
/// A thread receives, answers the questions whether the tester is still there, and hands each
/// message to the [`Target`] that it comes from. The connection ends when this and all targets
/// are dropped.
///
/// ```
/// use canbus_doip::{Announcement, Config, Connection, Gateway};
/// use canbus_uds::{Client, DataItem, Server};
///
/// // A simulated vehicle
/// let engine = Server::new().with_data(0xF190, DataItem::new(*b"WVWZZZ1JZXW000001"));
/// let vehicle = Gateway::new(Announcement::new("WVWZZZ1JZXW000001", 0x1000))
///     .with_server(0x1001, engine)
///     .start("127.0.0.1:0")?;
///
/// let connection = Connection::open(vehicle.address(), Config::default())?;
/// let engine = Client::new(connection.target(0x1001)?);
/// assert_eq!(engine.read_data(0xF190)?, b"WVWZZZ1JZXW000001");
/// # Ok::<(), canbus_core::Error>(())
/// ```
#[derive(Debug)]
pub struct Connection {
    thread: Arc<Thread>,
    entity: u16,
}

/// Runs the connection, until the last owner is gone.
#[derive(Debug)]
struct Thread {
    shared: Arc<Shared>,
    handle: Option<JoinHandle<()>>,
}

#[derive(Debug)]
struct Shared {
    link: Link,
    config: Config,
    /// One diagnostic message waits for its acknowledgement at a time.
    sending: Mutex<()>,
    state: Mutex<State>,
    changed: Condvar,
}

#[derive(Debug, Default)]
struct State {
    slots: Vec<Slot>,
    next_key: u64,
    activation: Option<(u16, ActivationCode)>,
    /// Acknowledgements, with the control unit's address.
    ack: Option<(u16, Option<DiagnosticNackCode>)>,
    nack: Option<NackCode>,
    /// Why the connection ended.
    closed: Option<String>,
}

#[derive(Debug)]
struct Slot {
    key: u64,
    /// Whose messages it gets, or those of all.
    source: Option<u16>,
    received: VecDeque<(u16, Vec<u8>)>,
}

impl Connection {
    /// Connects, and activates routing.
    ///
    /// # Errors
    ///
    /// - [`DoipError::Transport`] if there is no connection.
    /// - [`DoipError::NotActivated`] if the vehicle doesn't want this tester.
    /// - [`DoipError::Timeout`] if it doesn't answer.
    pub fn open(address: impl ToSocketAddrs, config: Config) -> Result<Self> {
        let link = connect(address, &config)?;
        let shared = Arc::new(Shared {
            link,
            config,
            sending: Mutex::default(),
            state: Mutex::default(),
            changed: Condvar::new(),
        });
        let handle = thread::Builder::new()
            .name("canbus-doip".into())
            .spawn({
                let shared = Arc::clone(&shared);
                move || shared.run()
            })
            .map_err(|e| DoipError::io("can't start a thread", e))?;
        let thread = Arc::new(Thread {
            handle: Some(handle),
            shared,
        });
        let entity = thread.shared.activate()?;
        Ok(Self { thread, entity })
    }

    /// The address of the gateway or node itself.
    pub const fn entity(&self) -> u16 {
        self.entity
    }

    /// Whether it is still open.
    pub fn is_open(&self) -> bool {
        self.thread.shared.lock().closed.is_none()
    }

    /// A control unit, for a [`Client`](canbus_uds::Client).
    ///
    /// # Errors
    ///
    /// [`DoipError::Transport`] if there already is a target with this address.
    pub fn target(&self, address: u16) -> Result<Target> {
        let key = self.thread.shared.add_slot(Some(address))?;
        Ok(Target {
            thread: Arc::clone(&self.thread),
            key,
            address,
        })
    }

    /// Sends a request to a functional address, which several control units have, and collects
    /// what arrives until `wait` has passed. Each answer comes with the address of its
    /// control unit. "Response pending" is among them too.
    ///
    /// Answers also go to the [`Target`]s of these control units, if there are any.
    ///
    /// # Errors
    ///
    /// Those of sending.
    pub fn request_all(
        &self,
        address: u16,
        request: &[u8],
        wait: Duration,
    ) -> Result<Vec<(u16, Vec<u8>)>> {
        let shared = &self.thread.shared;
        let key = shared.add_slot(None)?;
        let result = shared.send(address, request, true).map(|()| {
            let deadline = Instant::now() + wait;
            let mut answers = Vec::new();
            while let Ok(Some(answer)) = shared.recv(key, Some(deadline)) {
                answers.push(answer);
            }
            answers
        });
        shared.remove_slot(key);
        result
    }
}

fn connect(address: impl ToSocketAddrs, config: &Config) -> Result<Link> {
    let failed = |e| DoipError::io("can't connect", e);
    let addresses: Vec<SocketAddr> = address.to_socket_addrs().map_err(failed)?.collect();
    let mut last = std::io::Error::new(std::io::ErrorKind::NotFound, "there is no address");
    for address in addresses {
        match TcpStream::connect_timeout(&address, config.timeout) {
            Ok(stream) => {
                let link = Link::new(stream).map_err(failed)?;
                #[cfg(feature = "tls")]
                if let Some((tls, name)) = &config.tls {
                    let tls = rustls::ClientConnection::new(Arc::clone(tls), name.clone());
                    let tls = tls.map_err(|e| failed(std::io::Error::other(e)))?;
                    return link
                        .with_tls(tls.into(), config.timeout)
                        .map_err(|e| DoipError::io("the TLS handshake failed", e));
                }
                return Ok(link);
            }
            Err(e) => last = e,
        }
    }
    Err(failed(last))
}

impl Drop for Thread {
    fn drop(&mut self) {
        self.shared.link.shut_down();
        if let Some(handle) = self.handle.take() {
            // It doesn't panic, and if it did, it would have ended too.
            let _ = handle.join();
        }
    }
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn put(&self, message: &Message) -> Result<()> {
        self.link
            .write(&message.encode(self.config.version))
            .map_err(|e| DoipError::io("sending failed", e))
    }

    fn activate(&self) -> Result<u16> {
        self.put(&Message::ActivationRequest {
            source: self.config.source,
            kind: self.config.activation,
            oem: self.config.oem,
        })?;
        let what = "the answer to the routing activation";
        let (entity, code) = self.wait(what, |state| state.activation.take())?;
        if code != ActivationCode::ACTIVATED {
            return Err(DoipError::NotActivated(code));
        }
        Ok(entity)
    }

    /// Waits for something that the other side has to answer in time.
    fn wait<T>(
        &self,
        what: &'static str,
        mut take: impl FnMut(&mut State) -> Option<T>,
    ) -> Result<T> {
        let deadline = Instant::now() + self.config.timeout;
        let mut state = self.lock();
        loop {
            if let Some(found) = take(&mut state) {
                return Ok(found);
            }
            if let Some(code) = state.nack.take() {
                return Err(DoipError::Nack(code));
            }
            if let Some(why) = &state.closed {
                return Err(DoipError::closed(why));
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(DoipError::Timeout(what));
            }
            state = self
                .changed
                .wait_timeout(state, left)
                .unwrap_or_else(PoisonError::into_inner)
                .0;
        }
    }

    /// Sends a diagnostic message, and waits until the gateway has taken it.
    fn send(&self, target: u16, data: &[u8], functional: bool) -> Result<()> {
        if data.is_empty() {
            let what = "a diagnostic message can't be empty";
            return Err(Error::new(ErrorKind::InvalidInput, what).into_doip());
        }
        let _sending = self.sending.lock().unwrap_or_else(PoisonError::into_inner);
        {
            let mut state = self.lock();
            if let Some(why) = &state.closed {
                return Err(DoipError::closed(why));
            }
            (state.ack, state.nack) = (None, None);
        }
        self.put(&Message::Diagnostic {
            source: self.config.source,
            target,
            data: data.to_vec(),
        })?;
        let code = self.wait("the acknowledgement of a message", |state| {
            // One that is late belongs to a message before. A gateway may acknowledge a
            // functional request with an address of its own.
            let (_, code) = state
                .ack
                .take_if(|(source, _)| functional || *source == target)?;
            Some(code)
        })?;
        match code {
            None => Ok(()),
            Some(code) => Err(DoipError::Diagnostic { target, code }),
        }
    }

    fn add_slot(&self, source: Option<u16>) -> Result<u64> {
        let mut state = self.lock();
        if source.is_some() && state.slots.iter().any(|slot| slot.source == source) {
            let what = "there already is a target with this address";
            return Err(Error::new(ErrorKind::InvalidInput, what).into_doip());
        }
        let key = state.next_key;
        state.next_key += 1;
        state.slots.push(Slot {
            key,
            source,
            received: VecDeque::new(),
        });
        Ok(key)
    }

    fn remove_slot(&self, key: u64) {
        self.lock().slots.retain(|slot| slot.key != key);
    }

    fn recv(&self, key: u64, deadline: Option<Instant>) -> Result<Option<(u16, Vec<u8>)>> {
        let mut state = self.lock();
        loop {
            let slot = state.slots.iter_mut().find(|slot| slot.key == key);
            if let Some(message) = slot.and_then(|slot| slot.received.pop_front()) {
                return Ok(Some(message));
            }
            if let Some(why) = &state.closed {
                return Err(DoipError::closed(why));
            }
            state = match deadline {
                None => self
                    .changed
                    .wait(state)
                    .unwrap_or_else(PoisonError::into_inner),
                Some(deadline) => {
                    let left = deadline.saturating_duration_since(Instant::now());
                    if left.is_zero() {
                        return Ok(None);
                    }
                    self.changed
                        .wait_timeout(state, left)
                        .unwrap_or_else(PoisonError::into_inner)
                        .0
                }
            };
        }
    }

    /// The thread: receives until the connection ends.
    fn run(&self) {
        let mut assembler = Assembler::new(self.config.max_len);
        let mut bytes = Vec::new();
        let why = 'read: loop {
            bytes.clear();
            match self.link.read(&mut bytes) {
                Ok(0) => break "the other side closed the connection".to_owned(),
                Ok(_) => assembler.push(&bytes),
                Err(e) => break format!("the connection was lost: {e}"),
            }
            loop {
                match assembler.next_message() {
                    Ok(None) => break,
                    Ok(Some((_, message))) => self.received(message),
                    Err(code) => {
                        // It may be gone already.
                        let _ = self.put(&Message::Nack(code));
                        if matches!(code, NackCode::INCORRECT_PATTERN | NackCode::TOO_LARGE) {
                            break 'read format!("the other side sent nonsense: {code}");
                        }
                    }
                }
            }
        };
        self.link.shut_down();
        self.lock().closed = Some(why);
        self.changed.notify_all();
    }

    fn received(&self, message: Message) {
        let mut state = self.lock();
        match message {
            Message::Diagnostic {
                source,
                target,
                data,
            } if target == self.config.source => {
                let mine = |slot: &&mut Slot| slot.source.is_none_or(|s| s == source);
                for slot in state.slots.iter_mut().filter(mine) {
                    if slot.received.len() == QUEUE_SIZE {
                        slot.received.pop_front();
                    }
                    slot.received.push_back((source, data.clone()));
                }
            }
            Message::DiagnosticAck { source, .. } => state.ack = Some((source, None)),
            Message::DiagnosticNack { source, code, .. } => state.ack = Some((source, Some(code))),
            Message::ActivationResponse { entity, code, .. } => {
                state.activation = Some((entity, code));
            }
            Message::Nack(code) => state.nack = Some(code),
            Message::AliveRequest => {
                drop(state);
                // If it fails, reading does too.
                let _ = self.put(&Message::AliveResponse(self.config.source));
                return;
            }
            _ => return,
        }
        drop(state);
        self.changed.notify_all();
    }
}

/// An [`Error`] as one of this crate.
trait IntoDoip {
    fn into_doip(self) -> DoipError;
}

impl IntoDoip for Error {
    fn into_doip(self) -> DoipError {
        DoipError::Transport(self)
    }
}

/// A control unit behind a [`Connection`]. It carries the messages of a
/// [`Client`](canbus_uds::Client), and keeps the connection open.
#[derive(Debug)]
pub struct Target {
    thread: Arc<Thread>,
    key: u64,
    address: u16,
}

impl Target {
    /// Its address.
    pub const fn address(&self) -> u16 {
        self.address
    }
}

impl Transport for Target {
    /// Sends a message, and waits until the gateway has acknowledged it.
    fn send(&mut self, message: &[u8]) -> canbus_uds::Result<()> {
        Ok(self.thread.shared.send(self.address, message, false)?)
    }

    fn recv(&mut self, timeout: Option<Duration>) -> canbus_uds::Result<Option<Vec<u8>>> {
        // A time too far away for an `Instant` is as good as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let received = self.thread.shared.recv(self.key, deadline)?;
        Ok(received.map(|(_, data)| data))
    }
}

impl Drop for Target {
    fn drop(&mut self) {
        self.thread.shared.remove_slot(self.key);
    }
}
