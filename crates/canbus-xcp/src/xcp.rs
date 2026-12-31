//! [`Xcp`]: a connection to a slave.

use std::collections::VecDeque;
use std::fmt;
use std::time::{Duration, Instant};

use canbus_core::Timestamp;

use crate::codes::{ChecksumType, Command, ErrorCode, EventCode, Resources};
use crate::error::{Result, XcpError};
use crate::transport::Transport;

/// The first byte of what a slave sends. All others are measurements.
pub(crate) const RESPONSE: u8 = 0xFF;
pub(crate) const ERROR: u8 = 0xFE;
pub(crate) const EVENT: u8 = 0xFD;
pub(crate) const SERVICE: u8 = 0xFC;

/// How many packets of a measurement are kept while nobody takes them.
const MAX_WAITING: usize = 1 << 20;
/// How many events are kept.
const MAX_EVENTS: usize = 1000;

/// Computes a key from a seed, for these resources. `None` if it can't.
pub(crate) type KeyFn = Box<dyn FnMut(Resources, &[u8]) -> Option<Vec<u8>> + Send>;

/// How long to wait, and how often to try.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Config {
    /// For an answer. Commands that erase have more time.
    pub timeout: Duration,
    /// How often a command is repeated when no answer comes.
    pub retries: u32,
    /// How often it is repeated, every 10 ms, while the slave is busy.
    pub busy_retries: u32,
    /// The mode to connect in: 0 is normal, and 1 what the manufacturer has defined.
    pub mode: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            timeout: Duration::from_secs(1),
            retries: 2,
            busy_retries: 100,
            mode: 0,
        }
    }
}

impl Config {
    /// With another [`Config::timeout`].
    #[must_use]
    pub const fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// With another number of [`Config::retries`].
    #[must_use]
    pub const fn with_retries(mut self, retries: u32) -> Self {
        self.retries = retries;
        self
    }

    /// With another [`Config::mode`].
    #[must_use]
    pub const fn with_mode(mut self, mode: u8) -> Self {
        self.mode = mode;
        self
    }
}

/// What a slave says about itself when connecting.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct SlaveInfo {
    /// What it can do.
    pub resources: Resources,
    /// Whether numbers have their high byte first.
    pub big_endian: bool,
    /// How many bytes an address has: 1, 2 or 4.
    pub granularity: usize,
    /// The longest command and answer.
    pub max_cto: usize,
    /// The longest packet of a measurement.
    pub max_dto: usize,
    /// Whether it answers a read with several packets.
    pub slave_block_mode: bool,
    /// How many packets of a write it takes before it answers.
    pub max_block: usize,
    /// How long it needs between them.
    pub min_gap: Duration,
    /// The version of the protocol.
    pub protocol_version: u8,
    /// The version of the transport.
    pub transport_version: u8,
}

/// Something that a slave reported by itself.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Event {
    /// When it was received.
    pub timestamp: Timestamp,
    /// What happened.
    pub code: EventCode,
    /// More about it.
    pub data: Vec<u8>,
}

/// A checksum of the slave's memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Checksum {
    /// How it was computed.
    pub kind: ChecksumType,
    /// The result.
    pub value: u32,
}

/// Which side a page is chosen for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PageUser {
    /// The slave's own program.
    Slave,
    /// What is read and written here.
    Xcp,
    /// Both. When reading, that is the slave.
    Both,
}

impl PageUser {
    const fn mode(self) -> u8 {
        match self {
            Self::Slave => 1,
            Self::Xcp => 2,
            Self::Both => 3,
        }
    }
}

/// How a block of data is written.
pub(crate) struct WriteMode {
    pub first: Command,
    pub next: Command,
    pub max_cto: usize,
    pub max_block: usize,
    pub min_gap: Duration,
}

/// A connection to a slave, as its master.
///
/// Everything happens in the calling thread. Events and measurements that arrive while it waits
/// for an answer are kept.
///
/// When it is dropped, it tells the slave that the session is over, but doesn't wait for the
/// answer. [`Xcp::disconnect`] does.
#[allow(clippy::struct_excessive_bools)]
pub struct Xcp<T: Transport> {
    pub(crate) transport: T,
    config: Config,
    pub(crate) info: SlaveInfo,
    key: Option<KeyFn>,
    /// Where the slave reads and writes next.
    pointer: Option<(u32, u8)>,
    /// An answer may still come that nobody waits for.
    out_of_step: bool,
    events: VecDeque<Event>,
    pub(crate) stim_timeout: bool,
    pub(crate) measuring: bool,
    pub(crate) packets: VecDeque<(Timestamp, Vec<u8>)>,
    pub(crate) dropped: u64,
    connected: bool,
}

impl<T: Transport> fmt::Debug for Xcp<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Xcp")
            .field("info", &self.info)
            .field("measuring", &self.measuring)
            .finish_non_exhaustive()
    }
}

impl<T: Transport> Xcp<T> {
    /// Connects to the slave.
    ///
    /// # Errors
    ///
    /// [`XcpError::Timeout`] if it doesn't answer.
    pub fn connect(transport: T) -> Result<Self> {
        Self::connect_with(transport, Config::default())
    }

    /// Connects to the slave.
    ///
    /// # Errors
    ///
    /// [`XcpError::Timeout`] if it doesn't answer.
    pub fn connect_with(transport: T, config: Config) -> Result<Self> {
        let mode = config.mode;
        let mut xcp = Self {
            transport,
            config,
            info: SlaveInfo {
                resources: Resources::empty(),
                big_endian: false,
                granularity: 1,
                max_cto: 8,
                max_dto: 8,
                slave_block_mode: false,
                max_block: 1,
                min_gap: Duration::ZERO,
                protocol_version: 0,
                transport_version: 0,
            },
            key: None,
            pointer: None,
            out_of_step: false,
            events: VecDeque::new(),
            stim_timeout: false,
            measuring: false,
            packets: VecDeque::new(),
            dropped: 0,
            connected: false,
        };
        xcp.read_info(mode)?;
        Ok(xcp)
    }

    fn read_info(&mut self, mode: u8) -> Result<()> {
        let answer = self.command(&[Command::CONNECT.0, mode])?;
        self.connected = true;
        let &[resources, basic, max_cto, d0, d1, protocol, transport] = array(&answer)?;
        let limit = self.transport.max_len();
        let info = &mut self.info;
        info.resources = Resources::from_bits_retain(resources);
        info.big_endian = basic & 1 != 0;
        info.granularity = match basic >> 1 & 3 {
            0 => 1,
            1 => 2,
            2 => 4,
            _ => return Err(XcpError::malformed("the slave has an unknown granularity")),
        };
        info.slave_block_mode = basic & 0x40 != 0;
        info.max_cto = usize::from(max_cto).min(limit);
        if info.max_cto < 8 {
            return Err(XcpError::malformed("the slave's packets are too short"));
        }
        info.protocol_version = protocol;
        info.transport_version = transport;
        self.info.max_dto = usize::from(self.word([d0, d1])).min(limit);
        if basic & 0x80 != 0 {
            let answer = self.optional(&[Command::GET_COMM_MODE_INFO.0])?;
            if let Some(&[_, optional, _, max_block, min_gap]) =
                answer.as_deref().and_then(<[u8]>::first_chunk)
            {
                if optional & 1 != 0 {
                    self.info.max_block = usize::from(max_block).max(1);
                    self.info.min_gap = Duration::from_micros(100) * u32::from(min_gap);
                }
            }
        }
        Ok(())
    }

    /// Sets the function that computes keys. It gets one of the [`Resources`] and the seed, and
    /// is called when the slave refuses a command because something is locked.
    pub fn set_key(
        &mut self,
        key: impl FnMut(Resources, &[u8]) -> Option<Vec<u8>> + Send + 'static,
    ) {
        self.key = Some(Box::new(key));
    }

    /// What the slave said about itself.
    pub const fn info(&self) -> &SlaveInfo {
        &self.info
    }

    /// The transport.
    pub const fn transport(&self) -> &T {
        &self.transport
    }

    /// Takes the oldest event that the slave has reported. They are only received while
    /// something else is waited for.
    pub fn next_event(&mut self) -> Option<Event> {
        self.events.pop_front()
    }

    /// Ends the session.
    ///
    /// # Errors
    ///
    /// If the slave refuses or doesn't answer.
    pub fn disconnect(mut self) -> Result<()> {
        self.connected = false;
        self.command(&[Command::DISCONNECT.0]).map(drop)
    }

    // Commands

    pub(crate) const fn word(&self, bytes: [u8; 2]) -> u16 {
        if self.info.big_endian {
            u16::from_be_bytes(bytes)
        } else {
            u16::from_le_bytes(bytes)
        }
    }

    pub(crate) const fn long(&self, bytes: [u8; 4]) -> u32 {
        if self.info.big_endian {
            u32::from_be_bytes(bytes)
        } else {
            u32::from_le_bytes(bytes)
        }
    }

    pub(crate) const fn word_bytes(&self, value: u16) -> [u8; 2] {
        if self.info.big_endian {
            value.to_be_bytes()
        } else {
            value.to_le_bytes()
        }
    }

    pub(crate) const fn long_bytes(&self, value: u32) -> [u8; 4] {
        if self.info.big_endian {
            value.to_be_bytes()
        } else {
            value.to_le_bytes()
        }
    }

    /// Sends any command, for example one of the manufacturer, and returns the answer without
    /// its first byte. It is repeated like all others if the slave is busy, or silent.
    ///
    /// # Errors
    ///
    /// [`XcpError::Refused`] if the slave refuses it, [`XcpError::Locked`] if it needs a key, and
    /// [`XcpError::Timeout`] if it doesn't answer.
    pub fn command(&mut self, packet: &[u8]) -> Result<Vec<u8>> {
        self.command_within(packet, self.config.timeout)
    }

    pub(crate) fn command_within(&mut self, packet: &[u8], timeout: Duration) -> Result<Vec<u8>> {
        self.exchange(&[packet.to_vec()], None, Duration::ZERO, timeout)
    }

    /// Sends a command that slaves don't need to know.
    pub(crate) fn optional(&mut self, packet: &[u8]) -> Result<Option<Vec<u8>>> {
        match self.command(packet) {
            Ok(answer) => Ok(Some(answer)),
            Err(XcpError::Refused { .. }) => Ok(None),
            Err(e) => Err(e),
        }
    }

    /// Sends packets that have one answer, or several with `wanted` bytes in all.
    fn exchange(
        &mut self,
        packets: &[Vec<u8>],
        wanted: Option<usize>,
        gap: Duration,
        timeout: Duration,
    ) -> Result<Vec<u8>> {
        let command = Command(packets[0][0]);
        let pointer = self.pointer.filter(|_| uses_pointer(command));
        let (mut silent, mut busy, mut unlocked) = (0, 0, false);
        loop {
            if self.out_of_step && command != Command::CONNECT {
                self.synchronise()?;
                if let Some((address, extension)) = pointer {
                    self.set_pointer(address, extension)?;
                }
            }
            let code = match self.exchange_once(packets, wanted, gap, timeout) {
                Ok(Ok(answer)) => return Ok(answer),
                Ok(Err(code)) => code,
                Err(XcpError::Timeout) if silent < self.config.retries => {
                    silent += 1;
                    continue;
                }
                Err(e) => return Err(e),
            };
            if code == ErrorCode::BUSY && busy < self.config.busy_retries {
                busy += 1;
                std::thread::sleep(Duration::from_millis(10));
            } else if code == ErrorCode::ACCESS_LOCKED
                && !matches!(command, Command::GET_SEED | Command::UNLOCK)
            {
                if unlocked || !self.unlock_all()? {
                    return Err(XcpError::Locked(self.locked()?));
                }
                unlocked = true;
            } else {
                return Err(XcpError::Refused { command, code });
            }
            // The slave has moved it, or a part of a block has been written.
            if let Some((address, extension)) = pointer {
                self.set_pointer(address, extension)?;
            }
        }
    }

    fn exchange_once(
        &mut self,
        packets: &[Vec<u8>],
        wanted: Option<usize>,
        gap: Duration,
        timeout: Duration,
    ) -> Result<Result<Vec<u8>, ErrorCode>> {
        for (i, packet) in packets.iter().enumerate() {
            if i > 0 && !gap.is_zero() {
                std::thread::sleep(gap);
            }
            self.transport.send(packet)?;
        }
        let mut answer = self.answer(timeout)?;
        let Some(wanted) = wanted else {
            return Ok(answer);
        };
        // Data start at a multiple of the granularity.
        let start = self.info.granularity - 1;
        let mut data = Vec::with_capacity(wanted);
        loop {
            match answer {
                Ok(part) if part.len() > start => data.extend_from_slice(&part[start..]),
                Ok(_) => return Err(XcpError::malformed("the slave's answer has no data")),
                Err(code) => return Ok(Err(code)),
            }
            if data.len() >= wanted {
                data.truncate(wanted);
                return Ok(Ok(data));
            }
            answer = self.answer(timeout)?;
        }
    }

    /// Waits for an answer, and keeps everything else.
    fn answer(&mut self, timeout: Duration) -> Result<Result<Vec<u8>, ErrorCode>> {
        let mut start = Instant::now();
        loop {
            let left = timeout.saturating_sub(start.elapsed());
            let Some((timestamp, packet)) = self.transport.recv(left)? else {
                self.out_of_step = true;
                return Err(XcpError::Timeout);
            };
            match packet[..] {
                [RESPONSE, ref data @ ..] => return Ok(Ok(data.to_vec())),
                [ERROR, code, ..] => return Ok(Err(ErrorCode(code))),
                [ERROR] => return Ok(Err(ErrorCode::GENERIC)),
                [EVENT, code, ..] if EventCode(code) == EventCode::COMMAND_PENDING => {
                    start = Instant::now();
                }
                _ => self.keep(timestamp, packet),
            }
            // Measurements may come without a pause.
            if start.elapsed() > timeout {
                self.out_of_step = true;
                return Err(XcpError::Timeout);
            }
        }
    }

    /// Keeps a packet that isn't an answer.
    pub(crate) fn keep(&mut self, timestamp: Timestamp, packet: Vec<u8>) {
        match packet[..] {
            [] | [RESPONSE | ERROR, ..] => log::debug!("an answer of the slave came too late"),
            [EVENT, ref rest @ ..] => {
                let (code, data) = rest.split_first().unwrap_or((&0, &[]));
                let code = EventCode(*code);
                log::debug!("the slave reports: {code}");
                self.stim_timeout |= code == EventCode::STIM_TIMEOUT;
                if self.events.len() == MAX_EVENTS {
                    self.events.pop_front();
                }
                let data = data.to_vec();
                self.events.push_back(Event {
                    timestamp,
                    code,
                    data,
                });
            }
            [SERVICE, ref rest @ ..] => {
                // 1 is a text, and 0 asks for a reset, which nobody does by itself.
                if let [1, text @ ..] = rest {
                    log::info!("the slave says: {}", String::from_utf8_lossy(text));
                }
            }
            _ if !self.measuring => {}
            _ if self.packets.len() >= MAX_WAITING => self.dropped += 1,
            _ => self.packets.push_back((timestamp, packet)),
        }
    }

    /// Skips late answers, until the slave confirms that it waits for a command.
    fn synchronise(&mut self) -> Result<()> {
        for _ in 0..=self.config.retries {
            self.transport.send(&[Command::SYNCH.0])?;
            loop {
                match self.answer(self.config.timeout) {
                    // Some slaves say that they don't know it, which is an answer as well.
                    Ok(Err(ErrorCode::COMMAND_SYNCH | ErrorCode::UNKNOWN)) => {
                        self.out_of_step = false;
                        return Ok(());
                    }
                    Ok(_) => {}
                    Err(XcpError::Timeout) => break,
                    Err(e) => return Err(e),
                }
            }
        }
        Err(XcpError::Timeout)
    }

    // Session

    /// What needs a key at the moment.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn locked(&mut self) -> Result<Resources> {
        let answer = self.command(&[Command::GET_STATUS.0])?;
        let &[_, locked] = array(&answer)?;
        Ok(Resources::from_bits_retain(locked))
    }

    /// Unlocks everything that is locked. Returns whether that was possible.
    fn unlock_all(&mut self) -> Result<bool> {
        let Some(mut key) = self.key.take() else {
            return Ok(false);
        };
        let result = self.unlock_each(&mut key);
        self.key = Some(key);
        result
    }

    fn unlock_each(&mut self, key: &mut KeyFn) -> Result<bool> {
        for resource in self.locked()?.iter() {
            let seed = self.seed(resource)?;
            // A key for another resource may have unlocked it.
            if seed.is_empty() {
                continue;
            }
            match key(resource, &seed) {
                Some(key) => self.send_key(resource, &key)?,
                None => return Ok(false),
            }
        }
        Ok(true)
    }

    /// Unlocks one of the [`Resources`] with a key that this function computes.
    ///
    /// # Errors
    ///
    /// [`XcpError::Locked`] if the slave doesn't accept the key. It then ends the session.
    pub fn unlock(
        &mut self,
        resource: Resources,
        key: impl FnOnce(&[u8]) -> Vec<u8>,
    ) -> Result<()> {
        let seed = self.seed(resource)?;
        if seed.is_empty() {
            return Ok(());
        }
        self.send_key(resource, &key(&seed))
    }

    fn seed(&mut self, resource: Resources) -> Result<Vec<u8>> {
        let mut seed = Vec::new();
        let mut part = self.command(&[Command::GET_SEED.0, 0, resource.bits()])?;
        loop {
            let Some((&left, data)) = part.split_first() else {
                return Err(XcpError::malformed("the slave's seed is empty"));
            };
            let left = usize::from(left);
            let n = left.min(data.len()).min(self.info.max_cto - 2);
            seed.extend_from_slice(&data[..n]);
            if n == left {
                return Ok(seed);
            }
            if n == 0 {
                return Err(XcpError::malformed("a part of the slave's seed is missing"));
            }
            part = self.command(&[Command::GET_SEED.0, 1, resource.bits()])?;
        }
    }

    fn send_key(&mut self, resource: Resources, key: &[u8]) -> Result<()> {
        if key.is_empty() || key.len() > 255 {
            return Err(XcpError::invalid("a key has 1 to 255 bytes"));
        }
        let mut left = key.len();
        let mut locked = Resources::all();
        for part in key.chunks(self.info.max_cto - 2) {
            let mut packet = vec![Command::UNLOCK.0, low(left)];
            packet.extend_from_slice(part);
            left -= part.len();
            let answer = match self.command(&packet) {
                Err(XcpError::Refused {
                    code: ErrorCode::ACCESS_LOCKED,
                    ..
                }) => return Err(XcpError::Locked(resource)),
                answer => answer?,
            };
            locked = Resources::from_bits_retain(array::<1>(&answer)?[0]);
        }
        if locked.intersects(resource) {
            return Err(XcpError::Locked(resource));
        }
        Ok(())
    }

    /// Asks the slave what it is. Kind 0 is a text, 1 the name of its A2L file without folder and
    /// ending, 2 the name with them, 3 an address in the web, and 4 the A2L file itself. It is
    /// empty if the slave has none.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn id(&mut self, kind: u8) -> Result<Vec<u8>> {
        let answer = self.command(&[Command::GET_ID.0, kind])?;
        let &[mode, _, _, l0, l1, l2, l3] = array(&answer)?;
        let len = usize::try_from(self.long([l0, l1, l2, l3])).unwrap_or(usize::MAX);
        if mode & 1 != 0 {
            let data = answer.get(7..).unwrap_or_default();
            return Ok(data[..len.min(data.len())].to_vec());
        }
        // The slave has set its pointer to it.
        self.pointer = None;
        self.read_here(len)
    }

    // Memory

    fn elements(&self, bytes: usize) -> usize {
        bytes.div_ceil(self.info.granularity)
    }

    pub(crate) fn set_pointer(&mut self, address: u32, extension: u8) -> Result<()> {
        let [a, b, c, d] = self.long_bytes(address);
        self.pointer = None;
        self.command(&[Command::SET_MTA.0, 0, 0, extension, a, b, c, d])?;
        self.pointer = Some((address, extension));
        Ok(())
    }

    fn advance(&mut self, elements: usize) {
        if let Some((address, _)) = &mut self.pointer {
            let elements = u32::try_from(elements).unwrap_or(u32::MAX);
            *address = address.wrapping_add(elements);
        }
    }

    /// Reads memory.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn read(&mut self, address: u32, len: usize) -> Result<Vec<u8>> {
        self.read_at(address, 0, len)
    }

    /// Reads memory, with an address extension.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn read_at(&mut self, address: u32, extension: u8, len: usize) -> Result<Vec<u8>> {
        let granularity = self.info.granularity;
        let elements = self.elements(len);
        if len == 0 {
            return Ok(Vec::new());
        }
        if elements <= (self.info.max_cto - granularity) / granularity {
            let [a, b, c, d] = self.long_bytes(address);
            let short = Command::SHORT_UPLOAD.0;
            let packet = vec![short, low(elements), 0, extension, a, b, c, d];
            let wanted = Some(elements * granularity);
            match self.exchange(&[packet], wanted, Duration::ZERO, self.config.timeout) {
                // It isn't required.
                Err(XcpError::Refused {
                    code: ErrorCode::UNKNOWN,
                    ..
                }) => {}
                result => {
                    let mut data = result?;
                    self.pointer = None;
                    data.truncate(len);
                    return Ok(data);
                }
            }
        }
        self.set_pointer(address, extension)?;
        self.read_here(len)
    }

    pub(crate) fn read_here(&mut self, len: usize) -> Result<Vec<u8>> {
        let granularity = self.info.granularity;
        let most = if self.info.slave_block_mode {
            255
        } else {
            ((self.info.max_cto - granularity) / granularity).min(255)
        };
        let mut left = self.elements(len);
        // Not all of it yet, as the length may be wrong.
        let mut data = Vec::new();
        while left > 0 {
            let n = left.min(most);
            let packet = vec![Command::UPLOAD.0, low(n)];
            let wanted = Some(n * granularity);
            let timeout = self.config.timeout;
            data.extend(self.exchange(&[packet], wanted, Duration::ZERO, timeout)?);
            self.advance(n);
            left -= n;
        }
        data.truncate(len);
        Ok(data)
    }

    /// Writes memory.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn write(&mut self, address: u32, data: &[u8]) -> Result<()> {
        self.write_at(address, 0, data)
    }

    /// Writes memory, with an address extension. If each address has several bytes, and `data`
    /// ends in the middle, the rest is read first and stays as it is.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn write_at(&mut self, address: u32, extension: u8, data: &[u8]) -> Result<()> {
        if data.is_empty() {
            return Ok(());
        }
        let granularity = self.info.granularity;
        let mut data = data.to_vec();
        let extra = data.len() % granularity;
        if extra != 0 {
            let last = u32::try_from(data.len() / granularity)
                .ok()
                .and_then(|n| address.checked_add(n))
                .ok_or_else(|| XcpError::invalid("the data end after the last address"))?;
            let old = self.read_at(last, extension, granularity)?;
            data.extend_from_slice(&old[extra..]);
        }
        self.set_pointer(address, extension)?;
        let mode = WriteMode {
            first: Command::DOWNLOAD,
            next: Command::DOWNLOAD_NEXT,
            max_cto: self.info.max_cto,
            max_block: self.info.max_block,
            min_gap: self.info.min_gap,
        };
        self.write_here(&data, &mode, |_| {})
    }

    /// Writes whole elements at the pointer.
    pub(crate) fn write_here(
        &mut self,
        data: &[u8],
        mode: &WriteMode,
        mut progress: impl FnMut(usize),
    ) -> Result<()> {
        let granularity = self.info.granularity;
        // Data start at a multiple of the granularity.
        let header = granularity.max(2);
        let each = (mode.max_cto - header) / granularity;
        let block = (each * mode.max_block).min(255);
        let mut done = 0;
        for block in data.chunks(block * granularity) {
            let elements = block.len() / granularity;
            let packets: Vec<Vec<u8>> = block
                .chunks(each * granularity)
                .enumerate()
                .map(|(i, part)| {
                    let command = if i == 0 { mode.first } else { mode.next };
                    let mut packet = vec![command.0, low(elements - i * each)];
                    packet.resize(header, 0);
                    packet.extend_from_slice(part);
                    packet
                })
                .collect();
            self.exchange(&packets, None, mode.min_gap, self.config.timeout)?;
            self.advance(elements);
            done += block.len();
            progress(done);
        }
        Ok(())
    }

    /// Lets the slave compute a checksum of its memory.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`]. Slaves may refuse to do it for too much at once.
    pub fn checksum(&mut self, address: u32, len: usize) -> Result<Checksum> {
        let elements = u32::try_from(self.elements(len))
            .map_err(|_| XcpError::invalid("this is more than the slave can have"))?;
        self.set_pointer(address, 0)?;
        let [a, b, c, d] = self.long_bytes(elements);
        let answer = self.command_within(
            &[Command::BUILD_CHECKSUM.0, 0, 0, 0, a, b, c, d],
            self.config.timeout * 10,
        )?;
        self.pointer = None;
        let &[kind, _, _, a, b, c, d] = array(&answer)?;
        Ok(Checksum {
            kind: ChecksumType(kind),
            value: self.long([a, b, c, d]),
        })
    }

    /// Whether the slave's memory has these data, by its checksum. `None` if only the
    /// manufacturer knows how to compute that.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::checksum`].
    pub fn verify(&mut self, address: u32, data: &[u8]) -> Result<Option<bool>> {
        let checksum = self.checksum(address, data.len())?;
        let expected = checksum.kind.compute(data, self.info.big_endian);
        Ok(expected.map(|value| value == checksum.value))
    }

    // Pages

    /// Which page of a segment is active.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn page(&mut self, segment: u8, user: PageUser) -> Result<u8> {
        let mode = if user == PageUser::Xcp { 2 } else { 1 };
        let answer = self.command(&[Command::GET_CAL_PAGE.0, mode, segment])?;
        let &[_, _, page] = array(&answer)?;
        Ok(page)
    }

    /// Changes to another page of a segment.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn set_page(&mut self, segment: u8, page: u8, user: PageUser) -> Result<()> {
        self.command(&[Command::SET_CAL_PAGE.0, user.mode(), segment, page])
            .map(drop)
    }

    /// Changes to a page of all segments.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn set_all_pages(&mut self, page: u8, user: PageUser) -> Result<()> {
        self.command(&[Command::SET_CAL_PAGE.0, 0x80 | user.mode(), 0, page])
            .map(drop)
    }

    /// Copies a page of a segment to another one.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn copy_page(&mut self, segment: u8, from: u8, to: u8) -> Result<()> {
        self.command(&[Command::COPY_CAL_PAGE.0, segment, from, segment, to])
            .map(drop)
    }

    /// How many segments have pages.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn segments(&mut self) -> Result<u8> {
        let answer = self.command(&[Command::GET_PAG_PROCESSOR_INFO.0])?;
        Ok(array::<1>(&answer)?[0])
    }

    pub(crate) fn forget_pointer(&mut self) {
        self.pointer = None;
    }

    /// After the slave was told to restart. It doesn't have to answer.
    pub(crate) fn end_session(&mut self) -> Result<()> {
        self.connected = false;
        match self.answer(self.config.timeout.min(Duration::from_millis(500))) {
            Ok(Err(code)) => Err(XcpError::Refused {
                command: Command::PROGRAM_RESET,
                code,
            }),
            Ok(Ok(_)) | Err(XcpError::Timeout) => Ok(()),
            // A connection may end with the restart.
            Err(XcpError::Transport(e)) if e.kind() == canbus_core::ErrorKind::Closed => Ok(()),
            Err(e) => Err(e),
        }
    }

    pub(crate) const fn timeout(&self) -> Duration {
        self.config.timeout
    }
}

impl<T: Transport> Drop for Xcp<T> {
    fn drop(&mut self) {
        if self.connected {
            let _ = self.transport.send(&[Command::DISCONNECT.0]);
        }
    }
}

/// Commands that move the pointer, which must be set again to repeat them.
const fn uses_pointer(command: Command) -> bool {
    matches!(
        command,
        Command::UPLOAD
            | Command::DOWNLOAD
            | Command::BUILD_CHECKSUM
            | Command::PROGRAM_CLEAR
            | Command::PROGRAM
    )
}

/// The start of an answer.
pub(crate) fn array<const N: usize>(answer: &[u8]) -> Result<&[u8; N]> {
    answer
        .first_chunk()
        .ok_or_else(|| XcpError::malformed("the slave's answer is too short"))
}

/// A number that is known to fit.
#[allow(clippy::cast_possible_truncation)]
pub(crate) const fn low(n: usize) -> u8 {
    n as u8
}
