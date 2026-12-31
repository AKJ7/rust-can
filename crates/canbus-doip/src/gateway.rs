//! [`Gateway`]: the vehicle's side.

use std::collections::HashMap;
use std::fmt;
use std::io;
use std::net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream, ToSocketAddrs, UdpSocket};
use std::ops::RangeInclusive;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, Weak};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use canbus_core::{Error, ErrorKind};
use canbus_uds::{RunningServer, Server, Transport, UdsError};

use crate::codes::{
    ActivationCode, ActivationType, DiagnosticNackCode, NackCode, NodeType, PowerMode, Version,
};
use crate::error::{DoipError, Result};
use crate::link::Link;
use crate::message::{Announcement, Assembler, EntityStatus, Message};

/// How often threads look whether to stop.
const POLL: Duration = Duration::from_millis(20);
/// How long a control unit on a bus is waited for before the next request is looked for.
const BUS_POLL: Duration = Duration::from_millis(5);
/// What a tester has to answer "are you there?" in.
const ALIVE_TIMEOUT: Duration = Duration::from_millis(500);
/// How many times a port is looked for that is free for both TCP and UDP.
const PORT_ATTEMPTS: usize = 50;

/// A gateway: it takes the connections of testers, and passes their messages on to control
/// units, which are simulated or on a CAN bus.
///
/// A simulated one is a [`Server`]. A real one is any [`Transport`], such as an `IsoTp`, or a
/// [`Connection`](canbus_uds::Connection) of an [`Endpoint`](canbus_uds::Endpoint) if there are
/// several on a bus. [`Connection`](crate::Connection) has an example.
///
/// Anybody on the network can connect. A gateway to a real vehicle shouldn't listen on more
/// than the address that the tester needs.
#[must_use = "nothing happens before `start`"]
pub struct Gateway {
    announcement: Announcement,
    units: Vec<(u16, Unit)>,
    functional: Vec<(u16, Option<Box<dyn Transport + Send>>)>,
    settings: Settings,
}

enum Unit {
    Simulated(Box<Server>),
    Real(Box<dyn Transport + Send>),
}

struct Settings {
    version: Version,
    testers: RangeInclusive<u16>,
    activations: Vec<ActivationType>,
    max_sockets: u8,
    max_len: usize,
    power_mode: PowerMode,
    /// How long a connection may do nothing before and after its activation.
    initial_timeout: Duration,
    timeout: Duration,
    #[cfg(feature = "tls")]
    tls: Option<Arc<rustls::ServerConfig>>,
}

impl fmt::Debug for Gateway {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let units: Vec<u16> = self.units.iter().map(|(address, _)| *address).collect();
        f.debug_struct("Gateway")
            .field("announcement", &self.announcement)
            .field("units", &units)
            .finish_non_exhaustive()
    }
}

impl Gateway {
    /// A gateway that says this about itself, without control units.
    pub fn new(announcement: Announcement) -> Self {
        Self {
            announcement,
            units: Vec::new(),
            functional: Vec::new(),
            settings: Settings {
                version: Version::V2012,
                testers: 0x0E00..=0x0FFF,
                activations: vec![ActivationType::DEFAULT, ActivationType::WWH_OBD],
                max_sockets: 8,
                max_len: 1 << 20,
                power_mode: PowerMode::READY,
                initial_timeout: Duration::from_secs(2),
                timeout: Duration::from_secs(300),
                #[cfg(feature = "tls")]
                tls: None,
            },
        }
    }

    /// With a simulated control unit at this address, which may be the gateway's own.
    pub fn with_server(mut self, address: u16, server: Server) -> Self {
        self.units
            .push((address, Unit::Simulated(Box::new(server))));
        self
    }

    /// With a real control unit at this address.
    pub fn with_transport(
        mut self,
        address: u16,
        transport: impl Transport + Send + 'static,
    ) -> Self {
        self.units.push((address, Unit::Real(Box::new(transport))));
        self
    }

    /// With an address for requests to all control units. The simulated ones get them. Real
    /// ones do if `bus` is given: what sends to the functional identifier of their bus. Their
    /// answers come through their own transports.
    pub fn with_functional(mut self, address: u16, bus: Option<Box<dyn Transport + Send>>) -> Self {
        self.functional.push((address, bus));
        self
    }

    /// With this version of the protocol, instead of that of 2012. It understands the others
    /// too, and answers in this one.
    pub const fn with_version(mut self, version: Version) -> Self {
        self.settings.version = version;
        self
    }

    /// Takes testers with these addresses: 0x0E00 to 0x0FFF by default.
    pub const fn with_testers(mut self, testers: RangeInclusive<u16>) -> Self {
        self.settings.testers = testers;
        self
    }

    /// Allows these types of routing activation: the default and WWH-OBD by default.
    pub fn with_activations(mut self, types: impl Into<Vec<ActivationType>>) -> Self {
        self.settings.activations = types.into();
        self
    }

    /// Takes this many testers at once: 8 by default.
    pub const fn with_max_sockets(mut self, max_sockets: u8) -> Self {
        self.settings.max_sockets = max_sockets;
        self
    }

    /// Takes diagnostic messages of up to this many bytes: 1 MB by default.
    pub const fn with_max_len(mut self, max_len: usize) -> Self {
        self.settings.max_len = max_len;
        self
    }

    /// Says this when asked whether the vehicle is ready: [`PowerMode::READY`] by default.
    pub const fn with_power_mode(mut self, mode: PowerMode) -> Self {
        self.settings.power_mode = mode;
        self
    }

    /// Closes a connection that does nothing for this long before and after its activation:
    /// 2 s and 5 minutes by default, as in the standard.
    pub const fn with_timeouts(mut self, initial: Duration, general: Duration) -> Self {
        self.settings.initial_timeout = initial;
        self.settings.timeout = general;
        self
    }

    /// Only takes connections with TLS.
    #[cfg(feature = "tls")]
    pub fn with_tls(mut self, config: Arc<rustls::ServerConfig>) -> Self {
        self.settings.tls = Some(config);
        self
    }

    /// Listens at this address, by TCP and UDP. If its port is 0, a free one is taken.
    ///
    /// # Errors
    ///
    /// [`DoipError::Transport`] if the port is taken, there can be no thread, or two control
    /// units have the same address.
    pub fn start(self, address: impl ToSocketAddrs) -> Result<RunningGateway> {
        let failed = |e| DoipError::io("can't listen for testers", e);
        let mut addresses: Vec<u16> = self.units.iter().map(|(a, _)| *a).collect();
        addresses.extend(self.functional.iter().map(|(a, _)| *a));
        addresses.sort_unstable();
        if addresses.windows(2).any(|pair| pair[0] == pair[1]) {
            let what = "two control units have the same address";
            let error = Error::new(ErrorKind::InvalidInput, what);
            return Err(DoipError::Transport(error));
        }
        let (listener, udp) = bind(address).map_err(failed)?;
        let address = listener.local_addr().map_err(failed)?;
        listener.set_nonblocking(true).map_err(failed)?;
        udp.set_read_timeout(Some(POLL)).map_err(failed)?;

        let mut running = RunningGateway {
            shared: Arc::new(Shared {
                address,
                announcement: self.announcement,
                settings: self.settings,
                stop: AtomicBool::new(false),
                routes: Mutex::default(),
                testers: Mutex::default(),
            }),
            servers: HashMap::new(),
            threads: Vec::new(),
        };
        let mut routes = Routes::default();
        for (address, unit) in self.units {
            routes
                .units
                .insert(address, running.start_unit(address, unit)?);
        }
        for (address, bus) in self.functional {
            let bus = bus.map(|bus| Arc::new(Mutex::new(bus)));
            routes.functional.insert(address, bus);
        }
        *running.shared.routes() = routes;
        running.spawn("canbus-doip-udp", move |shared| shared.serve_udp(&udp))?;
        running.spawn("canbus-doip-tcp", move |shared| {
            shared.accept(&listener);
        })?;
        Ok(running)
    }
}

/// The same port for TCP and UDP.
fn bind(address: impl ToSocketAddrs) -> io::Result<(TcpListener, UdpSocket)> {
    let addresses: Vec<SocketAddr> = address.to_socket_addrs()?.collect();
    let mut attempts = 0;
    loop {
        let listener = TcpListener::bind(&*addresses)?;
        match UdpSocket::bind(listener.local_addr()?) {
            Ok(udp) => return Ok((listener, udp)),
            Err(e) => {
                attempts += 1;
                if attempts == PORT_ATTEMPTS || addresses.iter().all(|a| a.port() != 0) {
                    return Err(e);
                }
            }
        }
    }
}

/// A [`Gateway`] that runs until this is dropped.
#[derive(Debug)]
pub struct RunningGateway {
    shared: Arc<Shared>,
    servers: HashMap<u16, RunningServer>,
    threads: Vec<JoinHandle<()>>,
}

impl RunningGateway {
    /// Where it listens.
    pub fn address(&self) -> SocketAddr {
        self.shared.address
    }

    /// A simulated control unit, to look at it or change it. It doesn't answer while this is
    /// held.
    pub fn server(&self, address: u16) -> Option<MutexGuard<'_, Server>> {
        self.servers.get(&address).map(RunningServer::lock)
    }

    /// How many testers are connected and activated.
    pub fn testers(&self) -> usize {
        self.shared.testers().active.len()
    }

    /// Tells everybody on the network that this vehicle is there, as a vehicle does three
    /// times when it is connected.
    ///
    /// # Errors
    ///
    /// [`DoipError::Transport`] if it can't be sent.
    pub fn announce(&self) -> Result<()> {
        let failed = |e| DoipError::io("can't announce the vehicle", e);
        let socket = UdpSocket::bind((self.shared.address.ip(), 0)).map_err(failed)?;
        socket.set_broadcast(true).map_err(failed)?;
        let message = Message::Announcement(self.shared.announcement);
        let message = message.encode(self.shared.settings.version);
        socket
            .send_to(&message, (Ipv4Addr::BROADCAST, crate::PORT))
            .map_err(failed)?;
        Ok(())
    }

    fn spawn(&mut self, name: &str, run: impl FnOnce(Arc<Shared>) + Send + 'static) -> Result<()> {
        let shared = Arc::clone(&self.shared);
        let thread = thread::Builder::new()
            .name(name.into())
            .spawn(move || run(shared))
            .map_err(|e| DoipError::io("can't start a thread", e))?;
        self.threads.push(thread);
        Ok(())
    }

    /// Runs a control unit, and returns what takes requests to it.
    fn start_unit(&mut self, address: u16, unit: Unit) -> Result<Route> {
        let (requests, for_unit) = mpsc::channel();
        let asker = Arc::<Mutex<Option<Asker>>>::default();
        let mut tester = Inbox {
            address,
            incoming: for_unit,
            asker: Arc::clone(&asker),
        };
        let mut route = Route {
            requests,
            functional: None,
            asker,
        };
        match unit {
            Unit::Simulated(server) => {
                let (functional, for_unit) = mpsc::channel();
                route.functional = Some(functional);
                let functional = Inbox {
                    address,
                    incoming: for_unit,
                    asker: Arc::clone(&route.asker),
                };
                let server = server.start_with_functional(tester, functional);
                let server = server.map_err(|e| DoipError::Transport(e.into()))?;
                self.servers.insert(address, server);
            }
            Unit::Real(mut unit) => self.spawn("canbus-doip-unit", move |shared| {
                while !shared.stop.load(Ordering::Relaxed) {
                    while let Ok(request) = tester.incoming.try_recv() {
                        if let Err(e) = unit.send(&request) {
                            // It was acknowledged already. The tester gets no answer.
                            log::warn!("can't pass a request on to 0x{address:04X}: {e}");
                        }
                    }
                    match unit.recv(Some(BUS_POLL)) {
                        Ok(Some(answer)) => {
                            // The tester may have gone.
                            let _ = tester.send(&answer);
                        }
                        Ok(None) => {}
                        Err(UdsError::Transport(e)) if e.kind() == ErrorKind::Closed => return,
                        Err(e) => log::warn!("an answer of 0x{address:04X} was lost: {e}"),
                    }
                }
            })?,
        }
        Ok(route)
    }
}

impl Drop for RunningGateway {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        for thread in self.threads.drain(..) {
            // If one of the program's functions panicked, that was already reported.
            let _ = thread.join();
        }
    }
}

/// Which connection the answers of a control unit go to, and the tester's address.
type Asker = (Weak<Peer>, u16);

/// How requests get to a control unit.
#[derive(Debug)]
struct Route {
    requests: Sender<Vec<u8>>,
    /// The same for those that all control units get.
    functional: Option<Sender<Vec<u8>>>,
    asker: Arc<Mutex<Option<Asker>>>,
}

#[derive(Default)]
struct Routes {
    units: HashMap<u16, Route>,
    #[allow(clippy::type_complexity)]
    functional: HashMap<u16, Option<Arc<Mutex<Box<dyn Transport + Send>>>>>,
}

/// The testers, as a control unit sees them. Answers go to whoever asked last.
struct Inbox {
    address: u16,
    incoming: Receiver<Vec<u8>>,
    asker: Arc<Mutex<Option<Asker>>>,
}

impl Transport for Inbox {
    fn send(&mut self, message: &[u8]) -> canbus_uds::Result<()> {
        let asker = self
            .asker
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        if let Some((Some(peer), tester)) = asker.map(|(peer, tester)| (peer.upgrade(), tester)) {
            peer.put(&Message::Diagnostic {
                source: self.address,
                target: tester,
                data: message.to_vec(),
            });
        }
        Ok(())
    }

    fn recv(&mut self, timeout: Option<Duration>) -> canbus_uds::Result<Option<Vec<u8>>> {
        let received = match timeout {
            Some(timeout) => self.incoming.recv_timeout(timeout),
            None => self.incoming.recv().map_err(RecvTimeoutError::from),
        };
        match received {
            Ok(request) => Ok(Some(request)),
            Err(RecvTimeoutError::Timeout) => Ok(None),
            Err(RecvTimeoutError::Disconnected) => {
                Err(Error::new(ErrorKind::Closed, "the gateway has stopped").into())
            }
        }
    }
}

struct Shared {
    address: SocketAddr,
    announcement: Announcement,
    settings: Settings,
    stop: AtomicBool,
    routes: Mutex<Routes>,
    testers: Mutex<Testers>,
}

#[derive(Default)]
struct Testers {
    /// All connections, for closing them.
    open: Vec<Arc<Peer>>,
    /// Those that were activated, by the tester's address.
    active: HashMap<u16, Arc<Peer>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("address", &self.address)
            .field("announcement", &self.announcement)
            .finish_non_exhaustive()
    }
}

/// A connection of a tester.
#[derive(Debug)]
struct Peer {
    link: Link,
    version: Version,
    /// Whether it answered since it was asked.
    alive: AtomicBool,
}

impl Peer {
    /// Sends a message. If that fails, reading does too, and ends the connection.
    fn put(&self, message: &Message) {
        if let Err(e) = self.link.write(&message.encode(self.version)) {
            log::debug!("can't send to a tester: {e}");
            self.link.shut_down();
        }
    }
}

impl Shared {
    fn routes(&self) -> MutexGuard<'_, Routes> {
        self.routes.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn testers(&self) -> MutexGuard<'_, Testers> {
        self.testers.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn stopped(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    fn serve_udp(&self, socket: &UdpSocket) {
        let mut datagram = [0; 2048];
        while !self.stopped() {
            // Most often, the time ran out. Windows also reports that an answer from before
            // didn't arrive.
            let Ok((n, from)) = socket.recv_from(&mut datagram) else {
                continue;
            };
            let answer = match Message::decode(&datagram[..n]) {
                Ok((_, Message::IdentificationRequest(which))) => {
                    if !self.announcement.answers(&which) {
                        continue;
                    }
                    Message::Announcement(self.announcement)
                }
                Ok((_, Message::StatusRequest)) => {
                    let open = u8::try_from(self.testers().active.len()).unwrap_or(u8::MAX);
                    let max = self.settings.max_sockets;
                    Message::Status(EntityStatus {
                        max_data_size: u32::try_from(self.settings.max_len).ok(),
                        ..EntityStatus::new(NodeType::GATEWAY, max, open)
                    })
                }
                Ok((_, Message::PowerModeRequest)) => Message::PowerMode(self.settings.power_mode),
                // Two gateways must not refuse each other's messages for ever.
                Ok((_, Message::Nack(_) | Message::Announcement(_))) => continue,
                Ok(_) => Message::Nack(NackCode::UNKNOWN_TYPE),
                Err(code) => Message::Nack(code),
            };
            let answer = answer.encode(self.settings.version);
            if let Err(e) = socket.send_to(&answer, from) {
                log::debug!("can't answer {from}: {e}");
            }
        }
    }

    fn accept(self: Arc<Self>, listener: &TcpListener) {
        let mut threads: Vec<JoinHandle<()>> = Vec::new();
        while !self.stopped() {
            let stream = match listener.accept() {
                Ok((stream, _)) => stream,
                Err(e) => {
                    if e.kind() != io::ErrorKind::WouldBlock {
                        log::warn!("can't accept a tester: {e}");
                    }
                    thread::sleep(POLL);
                    continue;
                }
            };
            threads.retain(|thread| !thread.is_finished());
            // One more than allowed, to tell it why.
            if threads.len() > usize::from(self.settings.max_sockets) {
                continue;
            }
            let shared = Arc::clone(&self);
            let thread = thread::Builder::new()
                .name("canbus-doip-tester".into())
                .spawn(move || shared.serve(stream));
            match thread {
                Ok(thread) => threads.push(thread),
                Err(e) => log::warn!("can't start a thread for a tester: {e}"),
            }
        }
        for peer in &self.testers().open {
            peer.link.shut_down();
        }
        for thread in threads {
            let _ = thread.join();
        }
    }

    fn open(&self, stream: TcpStream) -> io::Result<Link> {
        // Some systems hand on the listener's mode.
        stream.set_nonblocking(false)?;
        let link = Link::new(stream)?;
        #[cfg(feature = "tls")]
        if let Some(config) = &self.settings.tls {
            let tls = rustls::ServerConnection::new(Arc::clone(config));
            let tls = tls.map_err(io::Error::other)?;
            return link.with_tls(tls.into(), self.settings.initial_timeout);
        }
        Ok(link)
    }

    /// Runs a connection until it ends.
    fn serve(&self, stream: TcpStream) {
        let link = match self.open(stream) {
            Ok(link) => link,
            Err(e) => {
                log::info!("a tester couldn't connect: {e}");
                return;
            }
        };
        let peer = Arc::new(Peer {
            link,
            version: self.settings.version,
            alive: AtomicBool::new(false),
        });
        self.testers().open.push(Arc::clone(&peer));
        // Otherwise it might have been missed when all were closed.
        if !self.stopped() {
            self.talk(&peer);
        }
        peer.link.shut_down();
        let mut testers = self.testers();
        testers.open.retain(|p| !Arc::ptr_eq(p, &peer));
        testers.active.retain(|_, p| !Arc::ptr_eq(p, &peer));
    }

    fn talk(&self, peer: &Arc<Peer>) {
        let _ = peer
            .link
            .set_read_timeout(Some(self.settings.initial_timeout));
        // A little longer than allowed, so that it can be refused without ending the connection.
        let limit = self.settings.max_len.saturating_mul(2).saturating_add(64);
        let mut assembler = Assembler::new(limit);
        let (mut bytes, mut tester) = (Vec::new(), None);
        loop {
            bytes.clear();
            match peer.link.read(&mut bytes) {
                Ok(1..) => assembler.push(&bytes),
                // It ended, or did nothing for too long.
                _ => return,
            }
            loop {
                match assembler.next_message() {
                    Ok(None) => break,
                    Ok(Some((_, message))) => {
                        if !self.received(peer, &mut tester, message) {
                            return;
                        }
                    }
                    Err(code) => {
                        peer.put(&Message::Nack(code));
                        if code != NackCode::UNKNOWN_TYPE {
                            return;
                        }
                    }
                }
            }
        }
    }

    /// Handles a message. `false` ends the connection.
    fn received(&self, peer: &Arc<Peer>, tester: &mut Option<u16>, message: Message) -> bool {
        match message {
            Message::ActivationRequest { source, kind, .. } => {
                let code = self.activate(peer, *tester, source, kind);
                peer.put(&Message::ActivationResponse {
                    tester: source,
                    entity: self.announcement.address,
                    code,
                    oem: None,
                });
                if code != ActivationCode::ACTIVATED {
                    return false;
                }
                *tester = Some(source);
                let _ = peer.link.set_read_timeout(Some(self.settings.timeout));
            }
            Message::AliveResponse(_) => peer.alive.store(true, Ordering::Relaxed),
            Message::Diagnostic {
                source,
                target,
                data,
            } => {
                let nack = |code| Message::DiagnosticNack {
                    source: target,
                    target: source,
                    code,
                };
                if *tester != Some(source) {
                    peer.put(&nack(DiagnosticNackCode::INVALID_SOURCE));
                    return false;
                }
                if data.len() > self.settings.max_len {
                    peer.put(&nack(DiagnosticNackCode::TOO_LARGE));
                } else if !self.pass_on(peer, source, target, data) {
                    peer.put(&nack(DiagnosticNackCode::UNKNOWN_TARGET));
                }
            }
            Message::Nack(code) => log::debug!("a tester refused a message: {code}"),
            _ => peer.put(&Message::Nack(NackCode::UNKNOWN_TYPE)),
        }
        true
    }

    /// Acknowledges a request and gives it to those it is for. `false` if there is nobody.
    fn pass_on(&self, peer: &Arc<Peer>, tester: u16, target: u16, data: Vec<u8>) -> bool {
        let ask = |route: &Route| {
            let mut asker = route.asker.lock().unwrap_or_else(PoisonError::into_inner);
            *asker = Some((Arc::downgrade(peer), tester));
        };
        let routes = self.routes();
        if !routes.units.contains_key(&target) && !routes.functional.contains_key(&target) {
            return false;
        }
        // Before anybody can answer.
        peer.put(&Message::DiagnosticAck {
            source: target,
            target: tester,
        });
        if let Some(route) = routes.units.get(&target) {
            ask(route);
            // Its thread only ends when the bus was closed.
            let _ = route.requests.send(data);
            return true;
        }
        for route in routes.units.values() {
            ask(route);
            if let Some(functional) = &route.functional {
                let _ = functional.send(data.clone());
            }
        }
        let bus = routes.functional.get(&target).cloned().flatten();
        drop(routes);
        if let Some(bus) = bus {
            let mut bus = bus.lock().unwrap_or_else(PoisonError::into_inner);
            if let Err(e) = bus.send(&data) {
                log::warn!("can't pass a request on to all control units: {e}");
            }
        }
        true
    }

    fn activate(
        &self,
        peer: &Arc<Peer>,
        tester: Option<u16>,
        source: u16,
        kind: ActivationType,
    ) -> ActivationCode {
        if !self.settings.testers.contains(&source) {
            return ActivationCode::UNKNOWN_SOURCE;
        }
        if tester.is_some_and(|tester| tester != source) {
            return ActivationCode::SOURCE_DIFFERS;
        }
        if !self.settings.activations.contains(&kind) {
            return ActivationCode::UNSUPPORTED_TYPE;
        }
        let other = self.testers().active.get(&source).cloned();
        if let Some(other) = other.filter(|other| !Arc::ptr_eq(other, peer)) {
            if is_alive(&other) {
                return ActivationCode::SOURCE_IN_USE;
            }
            // Its cable was pulled, say, and the tester is back.
            other.link.shut_down();
            self.testers().active.remove(&source);
        }
        let mut testers = self.testers();
        if testers.active.len() >= usize::from(self.settings.max_sockets)
            && !testers.active.contains_key(&source)
        {
            return ActivationCode::ALL_SOCKETS_ACTIVE;
        }
        testers.active.insert(source, Arc::clone(peer));
        ActivationCode::ACTIVATED
    }
}

fn is_alive(peer: &Peer) -> bool {
    peer.alive.store(false, Ordering::Relaxed);
    peer.put(&Message::AliveRequest);
    let deadline = Instant::now() + ALIVE_TIMEOUT;
    while Instant::now() < deadline {
        if peer.alive.load(Ordering::Relaxed) {
            return true;
        }
        thread::sleep(BUS_POLL);
    }
    false
}
