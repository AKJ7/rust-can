//! Finding vehicles, and asking them what they are, over UDP.

use std::io;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, SocketAddrV6, UdpSocket};
use std::thread;
use std::time::{Duration, Instant};

use crate::PORT;
use crate::codes::{PowerMode, Version};
use crate::error::{DoipError, Result};
use crate::message::{Announcement, EntityStatus, Identification, Message};

/// The IPv6 group of all nodes on a network.
const ALL_NODES: Ipv6Addr = Ipv6Addr::new(0xFF02, 0, 0, 0, 0, 0, 0, 1);

/// A vehicle that answered or announced itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Vehicle {
    /// Where to connect to: its address, with the port that it was asked at.
    pub host: SocketAddr,
    /// The version of the protocol that it speaks, for
    /// [`Config::with_version`](crate::Config::with_version).
    pub version: Version,
    /// What it says about itself.
    pub announcement: Announcement,
}

/// How to look for vehicles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "nothing is sent before `run`"]
pub struct Discovery {
    which: Identification,
    timeout: Duration,
    /// The computer's own address on the network to ask.
    local: Option<IpAddr>,
    /// Whom to ask, instead of everybody.
    target: Option<SocketAddr>,
}

impl Default for Discovery {
    fn default() -> Self {
        Self {
            which: Identification::All,
            timeout: Duration::from_secs(2),
            local: None,
            target: None,
        }
    }
}

/// Asks all vehicles on all networks of this computer who they are, and waits 2 s for their
/// answers. [`Discovery`] has options.
///
/// # Errors
///
/// [`DoipError::Transport`] if there is no network that can be asked.
pub fn discover() -> Result<Vec<Vehicle>> {
    Discovery::default().run()
}

impl Discovery {
    /// Asks only some vehicles.
    pub const fn only(mut self, which: Identification) -> Self {
        self.which = which;
        self
    }

    /// How long to wait for answers.
    pub const fn timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// Asks on one network, that where this computer has the given address. Without it, all
    /// networks are asked, as vehicles have link-local addresses that don't say which it is.
    pub const fn on(mut self, local: IpAddr) -> Self {
        self.local = Some(local);
        self
    }

    /// Asks this address instead of everybody. It may be that of a vehicle or a broadcast.
    pub const fn at(mut self, target: SocketAddr) -> Self {
        self.target = Some(target);
        self
    }

    /// Asks, and waits for the answers until the time has passed.
    ///
    /// # Errors
    ///
    /// [`DoipError::Transport`] if nobody could be asked.
    pub fn run(self) -> Result<Vec<Vehicle>> {
        let failed = |e| DoipError::io("can't look for vehicles", e);
        let request = Message::IdentificationRequest(self.which).encode(Version::ANY);
        let deadline = Instant::now() + self.timeout;
        let mut sockets = Vec::new();
        let mut last = io::Error::new(io::ErrorKind::NotFound, "there is no network");
        for (local, target) in self.networks().map_err(failed)? {
            match ask(local, target, &request) {
                Ok(socket) => sockets.push(socket),
                Err(e) => {
                    log::debug!("can't look for vehicles from {local}: {e}");
                    last = e;
                }
            }
        }
        if sockets.is_empty() {
            return Err(failed(last));
        }
        let mut vehicles: Vec<Vehicle> = Vec::new();
        thread::scope(|scope| {
            let threads: Vec<_> = sockets
                .iter()
                .map(|socket| scope.spawn(|| collect(socket, deadline, PORT)))
                .collect();
            for vehicle in threads.into_iter().filter_map(|t| t.join().ok()).flatten() {
                if !vehicles.contains(&vehicle) {
                    vehicles.push(vehicle);
                }
            }
        });
        Ok(vehicles)
    }

    /// From where to send, and whereto.
    fn networks(&self) -> io::Result<Vec<(SocketAddr, SocketAddr)>> {
        if let Some(target) = self.target {
            let any: IpAddr = if target.is_ipv4() {
                Ipv4Addr::UNSPECIFIED.into()
            } else {
                Ipv6Addr::UNSPECIFIED.into()
            };
            let local = self.local.unwrap_or(any);
            return Ok(vec![(SocketAddr::new(local, 0), target)]);
        }
        let mut networks = Vec::new();
        for card in if_addrs::get_if_addrs()? {
            let ip = card.ip();
            // The loopback interface has no broadcasts.
            if card.is_loopback() || self.local.is_some_and(|local| local != ip) {
                continue;
            }
            match ip {
                IpAddr::V4(_) => networks.push((
                    SocketAddr::new(ip, 0),
                    SocketAddr::new(Ipv4Addr::BROADCAST.into(), PORT),
                )),
                IpAddr::V6(ip) if ip.is_unicast_link_local() => {
                    let scope = card.index.unwrap_or(0);
                    networks.push((
                        SocketAddrV6::new(ip, 0, 0, scope).into(),
                        SocketAddrV6::new(ALL_NODES, PORT, 0, scope).into(),
                    ));
                }
                IpAddr::V6(_) => {}
            }
        }
        Ok(networks)
    }
}

fn ask(local: SocketAddr, target: SocketAddr, request: &[u8]) -> io::Result<UdpSocket> {
    let socket = UdpSocket::bind(local)?;
    if target.is_ipv4() {
        socket.set_broadcast(true)?;
    }
    socket.send_to(request, target)?;
    Ok(socket)
}

/// The vehicles that announce themselves until the deadline. `port` is where they accept
/// connections if they answer from elsewhere.
fn collect(socket: &UdpSocket, deadline: Instant, port: u16) -> Vec<Vehicle> {
    let mut vehicles = Vec::new();
    while let Ok(Some((mut host, version, message))) = receive(socket, deadline) {
        if let Message::Announcement(announcement) = message {
            if host.port() == 0 {
                host.set_port(port);
            }
            vehicles.push(Vehicle {
                host,
                version,
                announcement,
            });
        }
    }
    vehicles
}

/// The next message, or `None` at the deadline.
fn receive(
    socket: &UdpSocket,
    deadline: Instant,
) -> io::Result<Option<(SocketAddr, Version, Message)>> {
    let mut datagram = [0; 2048];
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Ok(None);
        }
        socket.set_read_timeout(Some(left))?;
        match socket.recv_from(&mut datagram) {
            // Anything may arrive here.
            Ok((n, from)) => {
                if let Ok((version, message)) = Message::decode(&datagram[..n]) {
                    return Ok(Some((from, version, message)));
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::Interrupted
                        // What Windows says if nobody listens at an address asked before.
                        | io::ErrorKind::ConnectionReset
                ) => {}
            Err(e) => return Err(e),
        }
    }
}

/// Waits for vehicles that announce themselves, as they do when they are connected. Nothing is
/// sent. Only one program can listen at a time.
///
/// # Errors
///
/// [`DoipError::Transport`] if another program listens already.
pub fn listen(timeout: Duration) -> Result<Vec<Vehicle>> {
    let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, PORT))
        .map_err(|e| DoipError::io("can't listen for vehicles", e))?;
    Ok(collect(&socket, Instant::now() + timeout, PORT))
}

fn request<T>(
    address: SocketAddr,
    timeout: Duration,
    request: &Message,
    what: &'static str,
    answer: impl Fn(Message) -> Option<T>,
) -> Result<T> {
    let failed = |e| DoipError::io("can't ask the vehicle", e);
    let local: IpAddr = if address.is_ipv4() {
        Ipv4Addr::UNSPECIFIED.into()
    } else {
        Ipv6Addr::UNSPECIFIED.into()
    };
    let request = request.encode(Version::V2012);
    let socket = ask(SocketAddr::new(local, 0), address, &request).map_err(failed)?;
    let deadline = Instant::now() + timeout;
    while let Some((_, _, message)) = receive(&socket, deadline).map_err(failed)? {
        if let Message::Nack(code) = message {
            return Err(DoipError::Nack(code));
        }
        if let Some(found) = answer(message) {
            return Ok(found);
        }
    }
    Err(DoipError::Timeout(what))
}

/// Asks a gateway or node how many testers are connected to it.
///
/// # Errors
///
/// [`DoipError::Timeout`] if it doesn't answer, and [`DoipError::Nack`] if it can't say.
pub fn entity_status(address: SocketAddr, timeout: Duration) -> Result<EntityStatus> {
    let what = "the status";
    request(
        address,
        timeout,
        &Message::StatusRequest,
        what,
        |m| match m {
            Message::Status(status) => Some(status),
            _ => None,
        },
    )
}

/// Asks a gateway or node whether the vehicle is ready for diagnostics.
///
/// # Errors
///
/// Those of [`entity_status`].
pub fn power_mode(address: SocketAddr, timeout: Duration) -> Result<PowerMode> {
    let what = "the power mode";
    request(
        address,
        timeout,
        &Message::PowerModeRequest,
        what,
        |m| match m {
            Message::PowerMode(mode) => Some(mode),
            _ => None,
        },
    )
}
