//! CCP 2.1, the protocol before XCP: [`Ccp`] is the master, and [`Slave`] a simulated control
//! unit.
//!
//! It only runs on CAN, always with frames of 8 bytes. The slave doesn't say in which order the
//! bytes of its numbers are, so that has to be known, for example from its A2L file.
//!
//! ```no_run
//! use canbus_xcp::ccp::{Ccp, Config};
//! use canbus_xcp::{Can, CanConfig, Signal};
//! use std::time::Duration;
//!
//! # fn run(bus: Box<dyn canbus_core::Bus>) -> Result<(), Box<dyn std::error::Error>> {
//! let ids = CanConfig::new(canbus_core::id::standard(0x600)?, canbus_core::id::standard(0x601)?);
//! let mut ecu = Ccp::connect(Can::new(bus, ids)?, Config::new(0x0001).with_big_endian())?;
//! ecu.write(0x2000, &[1, 2, 3])?;
//! let mut daq = ecu.measure(&[Signal::new("speed", 0x1000, 2)], 1)?;
//! let tables = daq.record(Duration::from_secs(10))?;
//! # Ok(())
//! # }
//! ```

mod slave;

use std::collections::VecDeque;
use std::fmt;
use std::time::{Duration, Instant};

use bitflags::bitflags;
use canbus_core::{Id, Timestamp};

use crate::codes::numbers;
use crate::daq::{Clock, List, Recorder, Room, Sample, Signal, Table, by_event, pack};
use crate::error::{Result, XcpError};
use crate::transport::Transport;
use crate::xcp::low;

pub use slave::{RunningSlave, Slave};

numbers! {
    /// A command of CCP.
    Command, "command", {
        0x01 CONNECT "CONNECT",
        0x02 SET_MTA "SET_MTA",
        0x03 DNLOAD "DNLOAD",
        0x04 UPLOAD "UPLOAD",
        0x05 TEST "TEST",
        0x06 START_STOP "START_STOP",
        0x07 DISCONNECT "DISCONNECT",
        0x08 START_STOP_ALL "START_STOP_ALL",
        0x09 GET_ACTIVE_CAL_PAGE "GET_ACTIVE_CAL_PAGE",
        0x0C SET_S_STATUS "SET_S_STATUS",
        0x0D GET_S_STATUS "GET_S_STATUS",
        0x0E BUILD_CHKSUM "BUILD_CHKSUM",
        0x0F SHORT_UP "SHORT_UP",
        0x10 CLEAR_MEMORY "CLEAR_MEMORY",
        0x11 SELECT_CAL_PAGE "SELECT_CAL_PAGE",
        0x12 GET_SEED "GET_SEED",
        0x13 UNLOCK "UNLOCK",
        0x14 GET_DAQ_SIZE "GET_DAQ_SIZE",
        0x15 SET_DAQ_PTR "SET_DAQ_PTR",
        0x16 WRITE_DAQ "WRITE_DAQ",
        0x17 EXCHANGE_ID "EXCHANGE_ID",
        0x18 PROGRAM "PROGRAM",
        0x19 MOVE "MOVE",
        0x1B GET_CCP_VERSION "GET_CCP_VERSION",
        0x20 DIAG_SERVICE "DIAG_SERVICE",
        0x21 ACTION_SERVICE "ACTION_SERVICE",
        0x22 PROGRAM_6 "PROGRAM_6",
        0x23 DNLOAD_6 "DNLOAD_6",
    }
}

numbers! {
    /// How a slave answers a command of CCP.
    ReturnCode, "error", {
        0x00 ACKNOWLEDGE "done",
        0x01 DAQ_OVERLOAD "too much is measured",
        0x10 BUSY "busy",
        0x11 DAQ_BUSY "busy with measuring",
        0x12 INTERNAL_TIMEOUT "timeout inside the slave",
        0x18 KEY_REQUEST "a key is needed",
        0x19 STATUS_REQUEST "the session status is needed",
        0x20 COLD_START_REQUEST "a cold start is needed",
        0x21 CAL_INIT_REQUEST "the calibration must be initialised",
        0x22 DAQ_INIT_REQUEST "the measurement lists must be initialised",
        0x23 CODE_UPDATE_REQUEST "the program must be updated",
        0x30 UNKNOWN "unknown command",
        0x31 SYNTAX "invalid syntax",
        0x32 OUT_OF_RANGE "out of range",
        0x33 ACCESS_DENIED "access denied",
        0x34 OVERLOAD "overload",
        0x35 ACCESS_LOCKED "locked, a key is needed",
        0x36 NOT_AVAILABLE "not available",
    }
}

bitflags! {
    /// What a slave can do, and what a key is needed for.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    pub struct Resources: u8 {
        /// Calibration.
        const CALIBRATION = 0x01;
        /// Measurement.
        const DAQ = 0x02;
        /// Programming.
        const PROGRAMMING = 0x40;
    }
}

/// The first byte of what a slave sends. All others are measurements.
const RETURN: u8 = 0xFF;
const EVENT: u8 = 0xFE;
/// Data in a measurement's packet.
const PACKET: usize = 7;
/// How many packets of a measurement are kept while nobody takes them.
const MAX_WAITING: usize = 1 << 20;

type KeyFn = Box<dyn FnMut(Resources, &[u8]) -> Option<Vec<u8>> + Send>;

/// Which slave, and how long to wait.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Config {
    /// The station address of the slave.
    pub station: u16,
    /// Whether numbers have their high byte first.
    pub big_endian: bool,
    /// How long to wait for an answer.
    pub timeout: Duration,
    /// How often a command is repeated when no answer comes.
    pub retries: u32,
    /// How often it is repeated, every 10 ms, while the slave is busy.
    pub busy_retries: u32,
}

impl Config {
    /// For a slave with this station address, with the low byte of numbers first.
    pub const fn new(station: u16) -> Self {
        Self {
            station,
            big_endian: false,
            timeout: Duration::from_secs(1),
            retries: 2,
            busy_retries: 100,
        }
    }

    /// With the high byte of numbers first.
    #[must_use]
    pub const fn with_big_endian(mut self) -> Self {
        self.big_endian = true;
        self
    }

    /// With another [`Config::timeout`].
    #[must_use]
    pub const fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }
}

/// What a slave says it is.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Identity {
    /// Its name. What it means depends on the slave.
    pub id: Vec<u8>,
    /// What it can do.
    pub resources: Resources,
    /// What needs a key.
    pub locked: Resources,
}

/// A connection to a slave, as its master.
///
/// Everything happens in the calling thread. When it is dropped, it tells the slave that the
/// session is over, but doesn't wait for the answer. [`Ccp::disconnect`] does.
pub struct Ccp<T: Transport> {
    transport: T,
    config: Config,
    key: Option<KeyFn>,
    counter: u8,
    pointer: Option<(u32, u8)>,
    events: VecDeque<ReturnCode>,
    measuring: bool,
    packets: VecDeque<(Timestamp, Vec<u8>)>,
    dropped: u64,
    connected: bool,
}

impl<T: Transport> fmt::Debug for Ccp<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Ccp")
            .field("config", &self.config)
            .field("measuring", &self.measuring)
            .finish_non_exhaustive()
    }
}

impl<T: Transport> Ccp<T> {
    /// Connects to a slave.
    ///
    /// # Errors
    ///
    /// [`XcpError::Timeout`] if it doesn't answer.
    pub fn connect(transport: T, config: Config) -> Result<Self> {
        // This one is always with the low byte first.
        let [a, b] = config.station.to_le_bytes();
        let mut ccp = Self {
            transport,
            config,
            key: None,
            counter: 0,
            pointer: None,
            events: VecDeque::new(),
            measuring: false,
            packets: VecDeque::new(),
            dropped: 0,
            connected: false,
        };
        ccp.command(Command::CONNECT, &[a, b])?;
        ccp.connected = true;
        Ok(ccp)
    }

    /// Sets the function that computes keys. It gets one of the [`Resources`] and the seed, and
    /// is called when the slave refuses a command because something is locked.
    pub fn set_key(
        &mut self,
        key: impl FnMut(Resources, &[u8]) -> Option<Vec<u8>> + Send + 'static,
    ) {
        self.key = Some(Box::new(key));
    }

    /// The transport.
    pub const fn transport(&self) -> &T {
        &self.transport
    }

    /// Takes the oldest event that the slave has reported. They are only received while
    /// something else is waited for.
    pub fn next_event(&mut self) -> Option<ReturnCode> {
        self.events.pop_front()
    }

    /// Ends the session.
    ///
    /// # Errors
    ///
    /// If the slave refuses or doesn't answer.
    pub fn disconnect(mut self) -> Result<()> {
        self.connected = false;
        let [a, b] = self.config.station.to_le_bytes();
        self.command(Command::DISCONNECT, &[1, 0, a, b]).map(drop)
    }

    const fn long(&self, bytes: [u8; 4]) -> u32 {
        if self.config.big_endian {
            u32::from_be_bytes(bytes)
        } else {
            u32::from_le_bytes(bytes)
        }
    }

    const fn long_bytes(&self, value: u32) -> [u8; 4] {
        if self.config.big_endian {
            value.to_be_bytes()
        } else {
            value.to_le_bytes()
        }
    }

    /// Sends any command with up to 6 bytes of parameters, and returns the 5 bytes of the answer.
    /// It is repeated if the slave is busy, or silent.
    ///
    /// # Errors
    ///
    /// [`XcpError::Ccp`] if the slave refuses it, [`XcpError::Timeout`] if it doesn't answer, and
    /// [`XcpError::Invalid`] if there are too many parameters.
    pub fn command(&mut self, command: Command, parameters: &[u8]) -> Result<[u8; 5]> {
        self.command_within(command, parameters, self.config.timeout)
    }

    fn command_within(
        &mut self,
        command: Command,
        parameters: &[u8],
        timeout: Duration,
    ) -> Result<[u8; 5]> {
        let moves = matches!(
            command,
            Command::UPLOAD
                | Command::DNLOAD
                | Command::DNLOAD_6
                | Command::PROGRAM
                | Command::PROGRAM_6
                | Command::CLEAR_MEMORY
                | Command::BUILD_CHKSUM
                | Command::SELECT_CAL_PAGE
        );
        let pointer = self.pointer.filter(|_| moves);
        let (mut silent, mut busy, mut unlocked) = (0, 0, false);
        loop {
            let code = match self.exchange(command, parameters, timeout) {
                Ok((ReturnCode::ACKNOWLEDGE, answer)) => return Ok(answer),
                Ok((code, _)) => code,
                Err(XcpError::Timeout) if silent < self.config.retries => {
                    silent += 1;
                    if let Some((address, extension)) = pointer {
                        self.set_pointer(address, extension)?;
                    }
                    continue;
                }
                Err(e) => return Err(e),
            };
            if matches!(code, ReturnCode::BUSY | ReturnCode::DAQ_BUSY)
                && busy < self.config.busy_retries
            {
                busy += 1;
                std::thread::sleep(Duration::from_millis(10));
            } else if matches!(code, ReturnCode::ACCESS_LOCKED | ReturnCode::KEY_REQUEST)
                && !matches!(command, Command::GET_SEED | Command::UNLOCK)
                && !unlocked
                && self.unlock_for(command)?
            {
                unlocked = true;
            } else {
                return Err(XcpError::Ccp { command, code });
            }
            if let Some((address, extension)) = pointer {
                self.set_pointer(address, extension)?;
            }
        }
    }

    fn exchange(
        &mut self,
        command: Command,
        parameters: &[u8],
        timeout: Duration,
    ) -> Result<(ReturnCode, [u8; 5])> {
        if parameters.len() > 6 {
            return Err(XcpError::invalid("a command has at most 6 bytes"));
        }
        self.counter = self.counter.wrapping_add(1);
        let mut packet = [0; 8];
        (packet[0], packet[1]) = (command.0, self.counter);
        packet[2..2 + parameters.len()].copy_from_slice(parameters);
        self.transport.send(&packet)?;
        let start = Instant::now();
        loop {
            let left = timeout.saturating_sub(start.elapsed());
            let Some((timestamp, packet)) = self.transport.recv(left)? else {
                return Err(XcpError::Timeout);
            };
            match packet[..] {
                // Others are late.
                [RETURN, code, counter, ref data @ ..] if counter == self.counter => {
                    let mut answer = [0; 5];
                    let n = data.len().min(5);
                    answer[..n].copy_from_slice(&data[..n]);
                    return Ok((ReturnCode(code), answer));
                }
                _ => self.keep(timestamp, packet),
            }
            if start.elapsed() > timeout {
                return Err(XcpError::Timeout);
            }
        }
    }

    fn keep(&mut self, timestamp: Timestamp, packet: Vec<u8>) {
        match packet[..] {
            [] | [RETURN, ..] => {}
            [EVENT, ref rest @ ..] => {
                let code = ReturnCode(rest.first().copied().unwrap_or_default());
                log::debug!("the slave reports: {code}");
                self.events.push_back(code);
                if self.events.len() > 1000 {
                    self.events.pop_front();
                }
            }
            _ if !self.measuring => {}
            _ if self.packets.len() >= MAX_WAITING => self.dropped += 1,
            _ => self.packets.push_back((timestamp, packet)),
        }
    }

    /// Unlocks what a command needs. Returns whether there is a key for it.
    fn unlock_for(&mut self, command: Command) -> Result<bool> {
        let resource = match command {
            Command::GET_DAQ_SIZE
            | Command::SET_DAQ_PTR
            | Command::WRITE_DAQ
            | Command::START_STOP
            | Command::START_STOP_ALL => Resources::DAQ,
            Command::PROGRAM | Command::PROGRAM_6 | Command::CLEAR_MEMORY => Resources::PROGRAMMING,
            _ => Resources::CALIBRATION,
        };
        let Some(mut key) = self.key.take() else {
            return Ok(false);
        };
        let result = self.unlock(resource, |seed| key(resource, seed));
        self.key = Some(key);
        result
    }

    /// Unlocks one of the [`Resources`] with a key that this function computes. Returns `false`
    /// if it returns none.
    ///
    /// # Errors
    ///
    /// [`XcpError::Ccp`] if the slave doesn't accept the key.
    pub fn unlock(
        &mut self,
        resource: Resources,
        key: impl FnOnce(&[u8]) -> Option<Vec<u8>>,
    ) -> Result<bool> {
        let [locked, seed @ ..] = self.command(Command::GET_SEED, &[resource.bits()])?;
        if locked == 0 {
            return Ok(true);
        }
        let Some(key) = key(&seed) else {
            return Ok(false);
        };
        let [unlocked, ..] = self.command(Command::UNLOCK, &key)?;
        if !Resources::from_bits_retain(unlocked).contains(resource) {
            let (command, code) = (Command::UNLOCK, ReturnCode::ACCESS_LOCKED);
            return Err(XcpError::Ccp { command, code });
        }
        Ok(true)
    }

    /// The version of the protocol that the slave speaks: 2 and 1 for CCP 2.1.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn version(&mut self) -> Result<(u8, u8)> {
        let [major, minor, ..] = self.command(Command::GET_CCP_VERSION, &[2, 1])?;
        Ok((major, minor))
    }

    /// Asks the slave what it is.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn identity(&mut self) -> Result<Identity> {
        let [len, _, resources, locked, _] = self.command(Command::EXCHANGE_ID, &[])?;
        self.pointer = None;
        Ok(Identity {
            id: self.read_here(len.into())?,
            resources: Resources::from_bits_retain(resources),
            locked: Resources::from_bits_retain(locked),
        })
    }

    fn set_pointer(&mut self, address: u32, extension: u8) -> Result<()> {
        let [a, b, c, d] = self.long_bytes(address);
        self.pointer = None;
        self.command(Command::SET_MTA, &[0, extension, a, b, c, d])?;
        self.pointer = Some((address, extension));
        Ok(())
    }

    fn advance(&mut self, bytes: usize) {
        if let Some((address, _)) = &mut self.pointer {
            *address = address.wrapping_add(low(bytes).into());
        }
    }

    /// Reads memory.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn read(&mut self, address: u32, len: usize) -> Result<Vec<u8>> {
        self.read_at(address, 0, len)
    }

    /// Reads memory, with an address extension.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn read_at(&mut self, address: u32, extension: u8, len: usize) -> Result<Vec<u8>> {
        if (1..=5).contains(&len) {
            let [a, b, c, d] = self.long_bytes(address);
            let parameters = [low(len), extension, a, b, c, d];
            match self.command(Command::SHORT_UP, &parameters) {
                // It isn't required.
                Err(XcpError::Ccp {
                    code: ReturnCode::UNKNOWN,
                    ..
                }) => {}
                answer => return Ok(answer?[..len].to_vec()),
            }
        }
        self.set_pointer(address, extension)?;
        self.read_here(len)
    }

    fn read_here(&mut self, len: usize) -> Result<Vec<u8>> {
        let mut data = Vec::new();
        while data.len() < len {
            let n = (len - data.len()).min(5);
            let answer = self.command(Command::UPLOAD, &[low(n)])?;
            data.extend_from_slice(&answer[..n]);
            self.advance(n);
        }
        Ok(data)
    }

    /// Writes memory.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn write(&mut self, address: u32, data: &[u8]) -> Result<()> {
        self.write_at(address, 0, data)
    }

    /// Writes memory, with an address extension.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn write_at(&mut self, address: u32, extension: u8, data: &[u8]) -> Result<()> {
        self.set_pointer(address, extension)?;
        self.write_here(data, Command::DNLOAD, Command::DNLOAD_6)
    }

    fn write_here(&mut self, data: &[u8], some: Command, six: Command) -> Result<()> {
        let mut data = data;
        while !data.is_empty() {
            let n = if data.len() >= 6 {
                6
            } else {
                data.len().min(5)
            };
            let (part, rest) = data.split_at(n);
            let mut whole = n == 6;
            if whole {
                match self.command(six, part) {
                    // It isn't required.
                    Err(XcpError::Ccp {
                        code: ReturnCode::UNKNOWN,
                        ..
                    }) => whole = false,
                    answer => {
                        answer?;
                        self.advance(6);
                    }
                }
            }
            if !whole {
                for part in part.chunks(5) {
                    self.command(some, &[&[low(part.len())], part].concat())?;
                    self.advance(part.len());
                }
            }
            data = rest;
        }
        Ok(())
    }

    /// Erases memory and programs it, like flash.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`]. The slave may then have no working program.
    pub fn program(&mut self, address: u32, data: &[u8], erase_timeout: Duration) -> Result<()> {
        let len = u32::try_from(data.len());
        let len = len.map_err(|_| XcpError::invalid("this is more than the slave can have"))?;
        self.set_pointer(address, 0)?;
        let len = self.long_bytes(len);
        self.command_within(Command::CLEAR_MEMORY, &len, erase_timeout)?;
        self.set_pointer(address, 0)?;
        self.write_here(data, Command::PROGRAM, Command::PROGRAM_6)
    }

    /// The slave's checksum of its memory, of 1 to 4 bytes. Only the manufacturer knows how it is
    /// computed.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn checksum(&mut self, address: u32, len: u32) -> Result<Vec<u8>> {
        self.set_pointer(address, 0)?;
        let len = self.long_bytes(len);
        let timeout = self.config.timeout * 10;
        let [n, checksum @ ..] = self.command_within(Command::BUILD_CHKSUM, &len, timeout)?;
        Ok(checksum[..usize::from(n).min(4)].to_vec())
    }

    /// Address and extension of the page that the slave calibrates with.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn page(&mut self) -> Result<(u32, u8)> {
        let [extension, a, b, c, d] = self.command(Command::GET_ACTIVE_CAL_PAGE, &[])?;
        Ok((self.long([a, b, c, d]), extension))
    }

    /// Lets the slave calibrate with the page at this address.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn set_page(&mut self, address: u32, extension: u8) -> Result<()> {
        self.set_pointer(address, extension)?;
        self.command(Command::SELECT_CAL_PAGE, &[]).map(drop)
    }

    /// Starts to measure these signals, at every `prescaler`th event. The slave sends each at its
    /// event, by itself. There is one list for each event, in the order in which they come. The
    /// slave must allow the list for the event.
    ///
    /// # Errors
    ///
    /// [`XcpError::Invalid`] if the slave has no room for them, and those of [`Ccp::command`].
    pub fn measure(&mut self, signals: &[Signal], prescaler: u16) -> Result<Daq<'_, T>> {
        let events = by_event(signals)?
            .into_iter()
            .zip(0..)
            .map(|((event, chosen), list)| (event, list, chosen))
            .collect();
        self.measure_lists(signals, events, prescaler)
    }

    /// Like [`Ccp::measure`], but with the list for each event, by its number. An A2L file has
    /// them, if the slave doesn't allow every list for every event.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::measure`].
    pub fn measure_with(
        &mut self,
        signals: &[Signal],
        prescaler: u16,
        list: impl Fn(u16) -> u8,
    ) -> Result<Daq<'_, T>> {
        let events = by_event(signals)?
            .into_iter()
            .map(|(event, chosen)| (event, list(event), chosen))
            .collect();
        self.measure_lists(signals, events, prescaler)
    }

    fn measure_lists(
        &mut self,
        signals: &[Signal],
        events: Vec<(u16, u8, Vec<usize>)>,
        prescaler: u16,
    ) -> Result<Daq<'_, T>> {
        if events.is_empty() {
            return Err(XcpError::invalid("there is nothing to measure"));
        }
        let room = Room {
            first: PACKET,
            rest: PACKET,
            max_entry: 4,
            granularity: 1,
            address_granularity: 1,
            max_entries: PACKET,
        };
        // With the highest bit for extended ones, as in A2L files.
        let id = self.transport.daq_id().map_or(0, |id| match id {
            Id::Standard(id) => u32::from(id.as_raw()),
            Id::Extended(id) => 0x8000_0000 | id.as_raw(),
        });
        let [a, b, c, d] = self.long_bytes(id);
        let mut lists: Vec<List> = Vec::new();
        for (event, number, chosen) in events {
            if event > 255 || lists.iter().any(|list| list.number == u16::from(number)) {
                return Err(XcpError::invalid("there is no list for this event"));
            }
            // Elements have 1, 2 or 4 bytes.
            let sizes = |size| match size {
                4.. => 4,
                2..=3 => 2,
                size => size,
            };
            let packets = pack(signals, &chosen, room, sizes)?;
            let [size, first, ..] =
                self.command(Command::GET_DAQ_SIZE, &[number, 0, a, b, c, d])?;
            if packets.len() > usize::from(size) {
                let text = format!("list {number} of the slave is too short for event {event}");
                return Err(XcpError::Invalid(text));
            }
            let mut list = List::new(number.into(), event, chosen, packets);
            list.first_pid = first;
            for (i, entries) in list.packets.iter().enumerate() {
                let mut position = 0;
                for entry in entries {
                    self.command(Command::SET_DAQ_PTR, &[number, low(i), low(position)])?;
                    let [a, b, c, d] = self.long_bytes(entry.address);
                    let size = low(entry.size);
                    self.command(Command::WRITE_DAQ, &[size, entry.extension, a, b, c, d])?;
                    position += entry.size;
                }
            }
            lists.push(list);
        }
        let prescaler = prescaler.max(1);
        let [a, b] = if self.config.big_endian {
            prescaler.to_be_bytes()
        } else {
            prescaler.to_le_bytes()
        };
        for list in &lists {
            let (number, last) = (low(list.number.into()), low(list.packets.len() - 1));
            let event = low(list.event.into());
            self.command(Command::START_STOP, &[2, number, last, event, a, b])?;
        }
        self.packets.clear();
        self.measuring = true;
        let daq = Daq {
            ccp: self,
            signals: signals.to_vec(),
            lists,
            clock: Clock::default(),
            lost: 0,
            running: true,
        };
        daq.ccp.command(Command::START_STOP_ALL, &[1])?;
        Ok(daq)
    }
}

impl<T: Transport> Drop for Ccp<T> {
    fn drop(&mut self) {
        if self.connected {
            let [a, b] = self.config.station.to_le_bytes();
            let counter = self.counter.wrapping_add(1);
            let packet = [Command::DISCONNECT.0, counter, 1, 0, a, b, 0, 0];
            let _ = self.transport.send(&packet);
        }
    }
}

/// A running measurement by CCP. The slave sends no times, so they are the computer's.
///
/// When it is dropped, it is stopped.
#[derive(Debug)]
pub struct Daq<'a, T: Transport> {
    ccp: &'a mut Ccp<T>,
    signals: Vec<Signal>,
    lists: Vec<List>,
    clock: Clock,
    lost: u64,
    running: bool,
}

impl<T: Transport> Daq<'_, T> {
    /// The next sample of any event, waiting at most `timeout`. `Ok(None)` means that it ran out.
    ///
    /// # Errors
    ///
    /// If receiving fails.
    pub fn next(&mut self, timeout: Duration) -> Result<Option<Sample>> {
        let start = Instant::now();
        loop {
            let left = timeout.saturating_sub(start.elapsed());
            let (timestamp, packet) = match self.ccp.packets.pop_front() {
                Some(packet) => packet,
                None => match self.ccp.transport.recv(left)? {
                    Some(packet) => packet,
                    None => return Ok(None),
                },
            };
            if packet.first().is_none_or(|&id| id >= EVENT) {
                self.ccp.keep(timestamp, packet);
            } else {
                let found = self.lists.iter_mut().find_map(|list| {
                    let number = usize::from(packet[0].checked_sub(list.first_pid)?);
                    (number < list.packets.len()).then_some((list, number))
                });
                if let Some((list, number)) = found {
                    let data = &packet[1..];
                    let raw = list.on_packet(number, None, data, &self.signals, &mut self.lost);
                    if let Some(raw) = raw {
                        return Ok(Some(Sample {
                            event: list.event,
                            timestamp,
                            time: self.clock.time(None, timestamp),
                            signals: list.signals.clone(),
                            values: raw.values,
                        }));
                    }
                }
            }
            if left.is_zero() && self.ccp.packets.is_empty() {
                return Ok(None);
            }
        }
    }

    /// Measures for this long, and returns a table for each event.
    ///
    /// # Errors
    ///
    /// If receiving fails.
    pub fn record(&mut self, duration: Duration) -> Result<Vec<Table>> {
        let start = Instant::now();
        let mut recorder = Recorder::new(&self.lists, &self.signals);
        loop {
            let left = duration.saturating_sub(start.elapsed());
            if left.is_zero() {
                return Ok(recorder.finish());
            }
            if let Some(sample) = self.next(left)? {
                recorder.push(&sample);
            }
        }
    }

    /// How many samples are left out, as a part of them is missing. A sample that is missing as a
    /// whole isn't noticed.
    pub const fn lost(&self) -> u64 {
        self.lost + self.ccp.dropped
    }

    /// The connection, to read and write while measuring. Samples that arrive meanwhile are kept.
    pub const fn ccp(&mut self) -> &mut Ccp<T> {
        self.ccp
    }

    /// Stops measuring.
    ///
    /// # Errors
    ///
    /// Those of [`Ccp::command`].
    pub fn stop(mut self) -> Result<()> {
        self.end()
    }

    fn end(&mut self) -> Result<()> {
        self.running = false;
        self.ccp.measuring = false;
        self.ccp.packets.clear();
        self.ccp.command(Command::START_STOP_ALL, &[0]).map(drop)
    }
}

impl<T: Transport> Drop for Daq<'_, T> {
    fn drop(&mut self) {
        if self.running {
            if let Err(e) = self.end() {
                log::warn!("the measurement couldn't be stopped: {e}");
            }
        }
    }
}
