//! [`Transport`]: what carries the packets, which is CAN, UDP or TCP.

use std::io::{self, Read as _, Write as _};
use std::net::{SocketAddr, TcpListener, TcpStream, ToSocketAddrs, UdpSocket};
use std::time::{Duration, Instant};

use canbus_core::frame::{FD_MAX_LEN, dlc_to_len, len_to_dlc};
use canbus_core::{
    Bus, Capabilities, DataFrame, Direction, Error, ErrorKind, FdFrame, Filter, Frame, Id,
    Timestamp,
};

use crate::error::{Result, XcpError};

/// The port that slaves use, if nothing else is said.
pub const PORT: u16 = 5555;
/// Length and counter, before each packet on Ethernet.
const HEADER: usize = 4;

/// Carries packets to a slave and back.
pub trait Transport {
    /// Sends a packet.
    ///
    /// # Errors
    ///
    /// If it can't be sent.
    fn send(&mut self, packet: &[u8]) -> Result<()>;

    /// Receives the next packet, and when it came, waiting at most `timeout`. `Ok(None)` means
    /// that it ran out.
    ///
    /// # Errors
    ///
    /// If receiving fails.
    fn recv(&mut self, timeout: Duration) -> Result<Option<(Timestamp, Vec<u8>)>>;

    /// The longest packet that it can carry.
    fn max_len(&self) -> usize;

    /// The identifier that measurements come with, if it is a CAN bus.
    fn daq_id(&self) -> Option<Id> {
        None
    }

    /// How many packets of the other side got lost, as far as counters tell.
    fn lost(&self) -> u64 {
        0
    }
}

impl<T: Transport + ?Sized> Transport for Box<T> {
    fn send(&mut self, packet: &[u8]) -> Result<()> {
        (**self).send(packet)
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(Timestamp, Vec<u8>)>> {
        (**self).recv(timeout)
    }

    fn max_len(&self) -> usize {
        (**self).max_len()
    }

    fn daq_id(&self) -> Option<Id> {
        (**self).daq_id()
    }

    fn lost(&self) -> u64 {
        (**self).lost()
    }
}

/// The identifiers of a slave on CAN, and what its frames are like.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct CanConfig {
    /// Where the master sends.
    pub master: Id,
    /// Where the slave sends.
    pub slave: Id,
    /// Other identifiers that the slave sends measurements with.
    pub daq: Vec<Id>,
    /// Whether frames are CAN FD, of up to 64 bytes.
    pub fd: bool,
    /// Whether CAN FD frames change to the higher bitrate.
    pub brs: bool,
    /// Fills frames up to at least 8 bytes, which some slaves demand.
    pub pad: bool,
}

impl CanConfig {
    /// Classic CAN, without padding.
    pub const fn new(master: Id, slave: Id) -> Self {
        Self {
            master,
            slave,
            daq: Vec::new(),
            fd: false,
            brs: false,
            pad: false,
        }
    }

    /// With CAN FD, and the higher bitrate if `brs`.
    #[must_use]
    pub const fn with_fd(mut self, brs: bool) -> Self {
        self.fd = true;
        self.brs = brs;
        self
    }

    /// With [`CanConfig::pad`].
    #[must_use]
    pub const fn with_padding(mut self) -> Self {
        self.pad = true;
        self
    }

    /// With another identifier for measurements.
    #[must_use]
    pub fn with_daq(mut self, id: Id) -> Self {
        self.daq.push(id);
        self
    }

    /// As the slave sees it.
    #[must_use]
    pub const fn reversed(mut self) -> Self {
        (self.master, self.slave) = (self.slave, self.master);
        self
    }
}

/// XCP or CCP on CAN.
#[derive(Debug)]
pub struct Can<B: Bus = Box<dyn Bus>> {
    bus: B,
    config: CanConfig,
}

fn exact(id: Id) -> Filter {
    match id {
        Id::Standard(id) => Filter::standard(id.as_raw().into(), 0x7FF),
        Id::Extended(id) => Filter::extended(id.as_raw(), 0x1FFF_FFFF),
    }
}

impl<B: Bus> Can<B> {
    /// Uses a bus, and replaces its filters.
    ///
    /// # Errors
    ///
    /// [`XcpError::Invalid`] for CAN FD on a classic bus, and [`XcpError::Transport`] if the bus
    /// rejects the filters.
    pub fn new(bus: B, config: CanConfig) -> Result<Self> {
        if config.fd && !bus.info().capabilities.contains(Capabilities::FD) {
            return Err(XcpError::invalid("the bus wasn't opened for CAN FD"));
        }
        let ids = std::iter::once(config.slave).chain(config.daq.iter().copied());
        let filters: Vec<Filter> = ids.map(exact).collect();
        bus.set_filters(&filters)?;
        Ok(Self { bus, config })
    }

    /// The bus.
    pub const fn bus(&self) -> &B {
        &self.bus
    }
}

impl<B: Bus> Transport for Can<B> {
    fn send(&mut self, packet: &[u8]) -> Result<()> {
        let mut data = packet.to_vec();
        if self.config.pad && data.len() < 8 {
            data.resize(8, 0);
        }
        let invalid = |e: canbus_core::FrameError| XcpError::Transport(e.into());
        let frame: Frame = if self.config.fd {
            // Only some lengths are possible.
            let mut len = data.len();
            while len <= FD_MAX_LEN && len_to_dlc(len).and_then(dlc_to_len) != Some(len) {
                len += 1;
            }
            data.resize(len, 0);
            let frame = FdFrame::new(self.config.master, &data).map_err(invalid)?;
            frame.with_brs(self.config.brs).into()
        } else {
            DataFrame::new(self.config.master, &data)
                .map_err(invalid)?
                .into()
        };
        Ok(self.bus.send(&frame, Some(Duration::from_secs(1)))?)
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(Timestamp, Vec<u8>)>> {
        let start = Instant::now();
        loop {
            let left = timeout.saturating_sub(start.elapsed());
            let Some(message) = self.bus.recv(Some(left))? else {
                return Ok(None);
            };
            let id = message.frame.id();
            let data = message.frame.data();
            let mine = |id| id == self.config.slave || self.config.daq.contains(&id);
            if message.direction == Direction::Rx && !data.is_empty() && id.is_some_and(mine) {
                return Ok(Some((message.timestamp, data.to_vec())));
            }
            // Others may send without a pause.
            if left.is_zero() {
                return Ok(None);
            }
        }
    }

    fn max_len(&self) -> usize {
        if self.config.fd { FD_MAX_LEN } else { 8 }
    }

    fn daq_id(&self) -> Option<Id> {
        Some(
            self.config
                .daq
                .first()
                .copied()
                .unwrap_or(self.config.slave),
        )
    }
}

/// Packets with their headers, in a stream or in datagrams.
#[derive(Debug, Default)]
struct Framing {
    received: Vec<u8>,
    position: usize,
    counter: u16,
    expected: Option<u16>,
    lost: u64,
}

impl Framing {
    fn encode(&mut self, packet: &[u8]) -> Result<Vec<u8>> {
        let len = u16::try_from(packet.len())
            .map_err(|_| XcpError::invalid("a packet has at most 65535 bytes"))?;
        let mut out = Vec::with_capacity(HEADER + packet.len());
        out.extend(len.to_le_bytes());
        out.extend(self.counter.to_le_bytes());
        out.extend(packet);
        self.counter = self.counter.wrapping_add(1);
        Ok(out)
    }

    fn next(&mut self) -> Option<Vec<u8>> {
        loop {
            let rest = &self.received[self.position..];
            let Some(&[l0, l1, c0, c1]) = rest.first_chunk::<HEADER>() else {
                break;
            };
            let len = usize::from(u16::from_le_bytes([l0, l1]));
            let Some(packet) = rest.get(HEADER..HEADER + len).map(<[u8]>::to_vec) else {
                break;
            };
            self.position += HEADER + len;
            let counter = u16::from_le_bytes([c0, c1]);
            if let Some(expected) = self.expected {
                let gap = counter.wrapping_sub(expected);
                // One from before arrived late.
                if gap < 0x8000 {
                    self.lost += u64::from(gap);
                }
            }
            self.expected = Some(counter.wrapping_add(1));
            if !packet.is_empty() {
                return Some(packet);
            }
        }
        self.received.drain(..self.position);
        self.position = 0;
        None
    }
}

fn is_timeout(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}

/// The shortest time that a socket can wait: 0 would be for ever.
fn at_least(timeout: Duration) -> Duration {
    timeout.max(Duration::from_millis(1))
}

/// XCP on UDP.
#[derive(Debug)]
pub struct Udp {
    socket: UdpSocket,
    framing: Framing,
    /// Whom to answer, for a slave.
    peer: Option<SocketAddr>,
    is_slave: bool,
}

impl Udp {
    /// For a slave at this address.
    ///
    /// # Errors
    ///
    /// [`XcpError::Transport`] if there is no way to it.
    pub fn connect(address: impl ToSocketAddrs) -> Result<Self> {
        let failed = |e| XcpError::io("can't reach the slave", e);
        let mut last = io::Error::new(io::ErrorKind::NotFound, "there is no address");
        for address in address.to_socket_addrs().map_err(failed)? {
            let local = if address.is_ipv4() {
                "0.0.0.0:0"
            } else {
                "[::]:0"
            };
            let socket = UdpSocket::bind(local);
            match socket.and_then(|socket| socket.connect(address).map(|()| socket)) {
                Ok(socket) => {
                    return Ok(Self {
                        socket,
                        framing: Framing::default(),
                        peer: Some(address),
                        is_slave: false,
                    });
                }
                Err(e) => last = e,
            }
        }
        Err(failed(last))
    }

    /// For a simulated slave that listens at this address. It answers whoever sent last.
    ///
    /// # Errors
    ///
    /// [`XcpError::Transport`] if the port is taken.
    pub fn listen(address: impl ToSocketAddrs) -> Result<Self> {
        let socket = UdpSocket::bind(address).map_err(|e| XcpError::io("can't listen", e))?;
        Ok(Self {
            socket,
            framing: Framing::default(),
            peer: None,
            is_slave: true,
        })
    }

    /// The computer's own address of it.
    ///
    /// # Errors
    ///
    /// [`XcpError::Transport`] if the system doesn't tell.
    pub fn local_addr(&self) -> Result<SocketAddr> {
        let address = self.socket.local_addr();
        address.map_err(|e| XcpError::io("there is no address", e))
    }
}

impl Transport for Udp {
    fn send(&mut self, packet: &[u8]) -> Result<()> {
        let bytes = self.framing.encode(packet)?;
        let result = match self.peer {
            Some(peer) if self.is_slave => self.socket.send_to(&bytes, peer),
            Some(_) => self.socket.send(&bytes),
            None => return Ok(()),
        };
        result.map(drop).map_err(|e| XcpError::io("can't send", e))
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(Timestamp, Vec<u8>)>> {
        let start = Instant::now();
        let mut datagram = vec![0; 65536];
        loop {
            if let Some(packet) = self.framing.next() {
                return Ok(Some((Timestamp::now(), packet)));
            }
            // What is left of a datagram doesn't go on in the next one.
            self.framing.received.clear();
            let left = timeout.saturating_sub(start.elapsed());
            let failed = |e| XcpError::io("can't receive", e);
            self.socket
                .set_read_timeout(Some(at_least(left)))
                .map_err(failed)?;
            match self.socket.recv_from(&mut datagram) {
                Ok((n, from)) => {
                    if self.is_slave && self.peer.replace(from) != Some(from) {
                        self.framing.expected = None;
                    }
                    self.framing.received.extend_from_slice(&datagram[..n]);
                }
                Err(e) if is_timeout(&e) || (self.is_slave && is_refused(&e)) => {
                    if left.is_zero() {
                        return Ok(None);
                    }
                }
                Err(e) => return Err(failed(e)),
            }
        }
    }

    fn max_len(&self) -> usize {
        // What fits into a frame of Ethernet, as others may not put it together again.
        1500 - 28 - HEADER
    }

    fn lost(&self) -> u64 {
        self.framing.lost
    }
}

/// The other side is gone, which is no reason for a slave to stop.
fn is_refused(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::ConnectionRefused | io::ErrorKind::ConnectionReset
    )
}

/// XCP on TCP.
#[derive(Debug)]
pub struct Tcp {
    stream: Option<TcpStream>,
    /// For a slave, which waits for the next master when one goes.
    listener: Option<TcpListener>,
    framing: Framing,
}

impl Tcp {
    /// Connects to a slave.
    ///
    /// # Errors
    ///
    /// [`XcpError::Transport`] if it doesn't answer.
    pub fn connect(address: impl ToSocketAddrs) -> Result<Self> {
        let failed = |e| XcpError::io("can't connect to the slave", e);
        let mut last = io::Error::new(io::ErrorKind::NotFound, "there is no address");
        for address in address.to_socket_addrs().map_err(failed)? {
            match TcpStream::connect_timeout(&address, Duration::from_secs(5)) {
                Ok(stream) => {
                    prepare(&stream).map_err(failed)?;
                    return Ok(Self {
                        stream: Some(stream),
                        listener: None,
                        framing: Framing::default(),
                    });
                }
                Err(e) => last = e,
            }
        }
        Err(failed(last))
    }

    /// For a simulated slave that listens at this address. It has one master at a time.
    ///
    /// # Errors
    ///
    /// [`XcpError::Transport`] if the port is taken.
    pub fn listen(address: impl ToSocketAddrs) -> Result<Self> {
        let listener = TcpListener::bind(address)
            .and_then(|listener| listener.set_nonblocking(true).map(|()| listener))
            .map_err(|e| XcpError::io("can't listen", e))?;
        Ok(Self {
            stream: None,
            listener: Some(listener),
            framing: Framing::default(),
        })
    }

    /// The computer's own address of it.
    ///
    /// # Errors
    ///
    /// [`XcpError::Transport`] if the system doesn't tell.
    pub fn local_addr(&self) -> Result<SocketAddr> {
        let address = match (&self.listener, &self.stream) {
            (Some(listener), _) => listener.local_addr(),
            (None, Some(stream)) => stream.local_addr(),
            (None, None) => return Err(closed()),
        };
        address.map_err(|e| XcpError::io("there is no address", e))
    }
}

fn prepare(stream: &TcpStream) -> io::Result<()> {
    stream.set_nonblocking(false)?;
    stream.set_nodelay(true)?;
    stream.set_write_timeout(Some(Duration::from_secs(5)))
}

fn closed() -> XcpError {
    Error::new(ErrorKind::Closed, "the slave closed the connection").into()
}

impl Transport for Tcp {
    fn send(&mut self, packet: &[u8]) -> Result<()> {
        let bytes = self.framing.encode(packet)?;
        match &mut self.stream {
            Some(stream) => match stream.write_all(&bytes) {
                Ok(()) => Ok(()),
                Err(_) if self.listener.is_some() => {
                    self.stream = None;
                    Ok(())
                }
                Err(e) => Err(XcpError::io("can't send", e)),
            },
            None if self.listener.is_some() => Ok(()),
            None => Err(closed()),
        }
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<(Timestamp, Vec<u8>)>> {
        let start = Instant::now();
        let mut bytes = [0; 16 * 1024];
        loop {
            if let Some(packet) = self.framing.next() {
                return Ok(Some((Timestamp::now(), packet)));
            }
            let left = timeout.saturating_sub(start.elapsed());
            let Some(stream) = &mut self.stream else {
                let Some(listener) = &self.listener else {
                    return Err(closed());
                };
                if let Ok((stream, _)) = listener.accept() {
                    prepare(&stream).map_err(|e| XcpError::io("can't accept a master", e))?;
                    (self.stream, self.framing) = (Some(stream), Framing::default());
                    continue;
                }
                if left.is_zero() {
                    return Ok(None);
                }
                std::thread::sleep(left.min(Duration::from_millis(5)));
                continue;
            };
            let failed = |e| XcpError::io("can't receive", e);
            stream
                .set_read_timeout(Some(at_least(left)))
                .map_err(failed)?;
            match stream.read(&mut bytes) {
                Ok(0) => {
                    self.stream = None;
                }
                Ok(n) => self.framing.received.extend_from_slice(&bytes[..n]),
                Err(e) if is_timeout(&e) => {
                    if left.is_zero() {
                        return Ok(None);
                    }
                }
                Err(_) if self.listener.is_some() => self.stream = None,
                Err(e) => return Err(failed(e)),
            }
        }
    }

    fn max_len(&self) -> usize {
        usize::from(u16::MAX)
    }

    fn lost(&self) -> u64 {
        self.framing.lost
    }
}

#[cfg(test)]
mod tests {
    use super::Framing;

    #[test]
    fn packets_in_pieces() {
        let mut from = Framing::default();
        let mut bytes = Vec::new();
        for packet in [&[1, 2, 3][..], &[4], &[5; 300]] {
            bytes.extend(from.encode(packet).unwrap());
        }
        let mut to = Framing::default();
        let mut packets = Vec::new();
        for byte in bytes {
            to.received.push(byte);
            packets.extend(to.next());
        }
        assert_eq!(packets, [vec![1, 2, 3], vec![4], vec![5; 300]]);
        assert_eq!(to.lost, 0);
    }

    #[test]
    fn gaps_in_the_counter() {
        let mut framing = Framing::default();
        for counter in [0xFFFE_u16, 0xFFFF, 2, 3, 1, 2] {
            framing.received.extend([1, 0]);
            framing.received.extend(counter.to_le_bytes());
            framing.received.push(9);
            framing.next().unwrap();
        }
        // 0 and 1 are missing at first. What comes late isn't counted again.
        assert_eq!(framing.lost, 2);
    }
}
