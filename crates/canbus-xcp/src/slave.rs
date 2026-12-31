//! [`Slave`]: a simulated control unit for tests.

use std::collections::VecDeque;
use std::fmt;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crate::codes::{ChecksumType, Command, ErrorCode, EventCode, Resources};
use crate::measure::IdField;
use crate::transport::Transport;
use crate::xcp::{ERROR, EVENT, RESPONSE, SERVICE, low};

/// How many packets of a block it takes.
const MAX_BLOCK: usize = 8;
/// How many lists can be made.
const MAX_LISTS: usize = 16;

type SlaveKey = Box<dyn Fn(Resources, &[u8]) -> Vec<u8> + Send>;

/// A list that can't be made as needed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StaticList {
    /// How many packets it has.
    pub packets: u8,
    /// How many entries each of them has.
    pub entries: u8,
    /// Whether it can also stimulate.
    pub stimulates: bool,
}

#[derive(Debug, Clone, Default)]
struct List {
    /// Address and size in bytes of each entry.
    packets: Vec<Vec<(u32, usize)>>,
    /// Bits of the command that sets it.
    mode: u8,
    event: u16,
    prescaler: u8,
    count: u8,
    first: u8,
    selected: bool,
    running: bool,
    /// What the master sent, for each packet.
    stimuli: Vec<Option<Vec<u8>>>,
}

/// A simulated slave, without threads or transport. [`Slave::start`] runs it.
///
/// Its memory has two pages: 0 is the memory it works with, and 1 is what it was started with,
/// which can only be programmed.
#[allow(clippy::struct_excessive_bools)]
pub struct Slave {
    big_endian: bool,
    granularity: usize,
    max_cto: usize,
    max_dto: usize,
    block_mode: bool,
    id: IdField,
    timestamp_size: usize,
    name: String,
    checksum: ChecksumType,
    seed: Vec<u8>,
    key: Option<SlaveKey>,
    protected: Resources,
    static_lists: Option<Vec<StaticList>>,
    /// Names and periods.
    events: Vec<(String, Duration)>,
    /// Addresses and lengths.
    sectors: Vec<(u32, u32)>,

    memory: Vec<u8>,
    flash: Vec<u8>,
    connected: bool,
    locked: Resources,
    asked: Resources,
    seed_sent: usize,
    received_key: Vec<u8>,
    pointer: u32,
    /// A text that the next reads get instead of memory.
    text: Option<Vec<u8>>,
    own_page: u8,
    xcp_page: u8,
    /// Elements that are still to come in a block.
    block: Option<usize>,
    programming: bool,
    lists: Vec<List>,
    list_pointer: Option<(usize, usize, usize)>,
    /// When each event is next, if it runs.
    due: Vec<Option<Duration>>,
    out: VecDeque<Vec<u8>>,
    refuse: Option<(u32, ErrorCode)>,
    ignore: u32,
}

impl fmt::Debug for Slave {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Slave")
            .field("name", &self.name)
            .field("connected", &self.connected)
            .field("memory", &self.memory.len())
            .finish_non_exhaustive()
    }
}

impl Slave {
    /// A slave with this memory, which starts at address 0. It has packets of 8 bytes, low bytes
    /// first, and lists that are made as needed.
    pub fn new(memory: impl Into<Vec<u8>>) -> Self {
        let memory = memory.into();
        Self {
            big_endian: false,
            granularity: 1,
            max_cto: 8,
            max_dto: 8,
            block_mode: false,
            id: IdField::Absolute,
            timestamp_size: 4,
            name: "slave".to_owned(),
            checksum: ChecksumType::CRC_32,
            seed: Vec::new(),
            key: None,
            protected: Resources::empty(),
            static_lists: None,
            events: Vec::new(),
            sectors: Vec::new(),
            flash: memory.clone(),
            memory,
            connected: false,
            locked: Resources::empty(),
            asked: Resources::empty(),
            seed_sent: 0,
            received_key: Vec::new(),
            pointer: 0,
            text: None,
            own_page: 0,
            xcp_page: 0,
            block: None,
            programming: false,
            lists: Vec::new(),
            list_pointer: None,
            due: Vec::new(),
            out: VecDeque::new(),
            refuse: None,
            ignore: 0,
        }
    }

    /// With the high byte of numbers first.
    #[must_use]
    pub const fn with_big_endian(mut self) -> Self {
        self.big_endian = true;
        self
    }

    /// With 1, 2 or 4 bytes for each address. Others are taken as 1.
    #[must_use]
    pub const fn with_granularity(mut self, bytes: usize) -> Self {
        self.granularity = if matches!(bytes, 2 | 4) { bytes } else { 1 };
        self
    }

    /// With longer packets: of at least 8 bytes, and at most 255 for commands.
    #[must_use]
    pub fn with_max_len(mut self, command: u8, measurement: u16) -> Self {
        self.max_cto = usize::from(command.max(8));
        self.max_dto = usize::from(measurement.max(8));
        self
    }

    /// Reads and writes several packets at once.
    #[must_use]
    pub const fn with_block_mode(mut self) -> Self {
        self.block_mode = true;
        self
    }

    /// With another way to number the packets of a measurement: 0 with one number for all lists, 1
    /// to 3 with the number of the list in one byte, two bytes, or two bytes after an empty one.
    #[must_use]
    pub const fn with_id_field(mut self, kind: u8) -> Self {
        self.id = IdField::from_bits(kind);
        self
    }

    /// With times of 0, 1, 2 or 4 bytes, in microseconds. Others are taken as 0.
    #[must_use]
    pub const fn with_timestamp_size(mut self, bytes: usize) -> Self {
        self.timestamp_size = if matches!(bytes, 1 | 2 | 4) { bytes } else { 0 };
        self
    }

    /// With a name, which [`Xcp::id`](crate::Xcp::id) returns.
    #[must_use]
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = name.into();
        self
    }

    /// With another kind of checksum. Those that can't be computed are answered with 0.
    #[must_use]
    pub const fn with_checksum(mut self, kind: ChecksumType) -> Self {
        self.checksum = kind;
        self
    }

    /// With a seed and a function that computes the key, for what is protected.
    #[must_use]
    pub fn with_key(
        mut self,
        protected: Resources,
        seed: impl Into<Vec<u8>>,
        key: impl Fn(Resources, &[u8]) -> Vec<u8> + Send + 'static,
    ) -> Self {
        self.protected = protected;
        self.seed = seed.into();
        self.key = Some(Box::new(key));
        self
    }

    /// With another event. The first one is number 0. With a period of zero, it only happens by
    /// [`Slave::trigger`].
    #[must_use]
    pub fn with_event(mut self, name: impl Into<String>, period: Duration) -> Self {
        self.events.push((name.into(), period));
        self.due.push(None);
        self
    }

    /// With lists that can't be made as needed.
    #[must_use]
    pub fn with_static_lists(mut self, lists: impl IntoIterator<Item = StaticList>) -> Self {
        self.static_lists = Some(lists.into_iter().collect());
        self.reset_lists();
        self
    }

    /// With another sector that can be programmed: where it starts, and its length in bytes.
    #[must_use]
    pub fn with_sector(mut self, address: u32, len: u32) -> Self {
        self.sectors.push((address, len));
        self
    }

    /// The memory it works with.
    pub fn memory(&self) -> &[u8] {
        &self.memory
    }

    /// The memory it works with, to change it.
    pub fn memory_mut(&mut self) -> &mut [u8] {
        &mut self.memory
    }

    /// What is programmed.
    pub fn flash(&self) -> &[u8] {
        &self.flash
    }

    /// Whether there is a session.
    pub const fn is_connected(&self) -> bool {
        self.connected
    }

    /// Refuses the next commands, to test how a master handles that.
    pub const fn refuse(&mut self, commands: u32, code: ErrorCode) {
        self.refuse = Some((commands, code));
    }

    /// Doesn't answer the next commands.
    pub const fn ignore(&mut self, commands: u32) {
        self.ignore = commands;
    }

    /// Reports something.
    pub fn report(&mut self, code: EventCode, data: &[u8]) {
        self.out.push_back([&[EVENT, code.0], data].concat());
    }

    fn word(&self, bytes: &[u8]) -> u32 {
        let join = |value: u32, byte: &u8| value << 8 | u32::from(*byte);
        if self.big_endian {
            bytes.iter().fold(0, join)
        } else {
            bytes.iter().rev().fold(0, join)
        }
    }

    fn bytes(&self, value: u32, len: usize) -> Vec<u8> {
        if self.big_endian {
            value.to_be_bytes()[4 - len..].to_vec()
        } else {
            value.to_le_bytes()[..len].to_vec()
        }
    }

    fn reset_lists(&mut self) {
        let fixed = self.static_lists.iter().flatten();
        let list = |list: &StaticList| List {
            packets: vec![vec![(0, 0); list.entries.into()]; list.packets.into()],
            ..List::default()
        };
        self.lists = fixed.map(list).collect();
        self.list_pointer = None;
        self.due.fill(None);
    }

    /// The next packet to send.
    pub fn poll_transmit(&mut self) -> Option<Vec<u8>> {
        self.out.pop_front()
    }

    /// When [`Slave::on_timeout`] must be called, by the clock of `now`.
    pub fn next_wakeup(&self) -> Option<Duration> {
        self.due.iter().flatten().min().copied()
    }

    /// Runs the events that are due.
    pub fn on_timeout(&mut self, now: Duration) {
        for event in 0..self.due.len() {
            if let Some(due) = self.due[event].filter(|due| *due <= now) {
                let next = due + self.events[event].1;
                // Without catching up, if there was a long pause.
                self.due[event] = Some(if next > now {
                    next
                } else {
                    now + self.events[event].1
                });
                self.trigger(u16::try_from(event).unwrap_or(u16::MAX), now);
            }
        }
    }

    /// Lets an event happen: stimulated memory gets its values, and measurements are sent.
    pub fn trigger(&mut self, event: u16, now: Duration) {
        for i in 0..self.lists.len() {
            let list = &mut self.lists[i];
            if !list.running || list.event != event {
                continue;
            }
            if list.mode & 0x02 != 0 {
                self.apply_stimuli(i);
                continue;
            }
            list.count += 1;
            if list.count < list.prescaler {
                continue;
            }
            list.count = 0;
            self.sample(i, now);
        }
    }

    fn apply_stimuli(&mut self, list: usize) {
        let List {
            packets, stimuli, ..
        } = &self.lists[list];
        for (entries, data) in packets.iter().zip(stimuli) {
            let Some(data) = data else { continue };
            let mut data = &data[..];
            for &(address, size) in entries {
                let start = address as usize * self.granularity;
                let target = self.memory.get_mut(start..start + size);
                if let (Some(target), Some((value, rest))) = (target, data.split_at_checked(size)) {
                    target.copy_from_slice(value);
                    data = rest;
                }
            }
        }
    }

    fn sample(&mut self, number: usize, now: Duration) {
        let list = &self.lists[number];
        let page = if self.own_page == 0 {
            &self.memory
        } else {
            &self.flash
        };
        for (i, entries) in list.packets.iter().enumerate() {
            // Static lists have packets that aren't used. The first one has the time.
            if i > 0 && entries.iter().all(|(_, size)| *size == 0) {
                continue;
            }
            let id = u16::try_from(number).unwrap_or(u16::MAX);
            let mut packet = self.id.encode(list.first, low(i), id, self.big_endian);
            if i == 0 && list.mode & 0x10 != 0 {
                #[allow(clippy::cast_possible_truncation)] // It starts again at 0.
                let time = now.as_micros() as u32;
                let mask = u32::MAX >> (32 - 8 * self.timestamp_size);
                packet.extend(self.bytes(time & mask, self.timestamp_size));
            }
            for &(address, size) in entries {
                let start = address as usize * self.granularity;
                match page.get(start..start + size) {
                    Some(data) => packet.extend_from_slice(data),
                    None => packet.resize(packet.len() + size, 0),
                }
            }
            self.out.push_back(packet);
        }
    }

    /// Takes a packet of the master. `now` is any clock that only goes forward.
    pub fn on_packet(&mut self, packet: &[u8], now: Duration) {
        let Some(&code) = packet.first() else { return };
        let command = Command(code);
        if code < 0xC0 {
            self.on_stimulus(packet);
            return;
        }
        if self.ignore > 0 {
            self.ignore -= 1;
            return;
        }
        if !self.connected && command != Command::CONNECT {
            return;
        }
        if command == Command::SYNCH {
            self.block = None;
            self.out.push_back(vec![ERROR, ErrorCode::COMMAND_SYNCH.0]);
            return;
        }
        let result = match &mut self.refuse {
            Some((left @ 1.., code)) => {
                *left -= 1;
                Err(*code)
            }
            _ => self.run(command, packet, now),
        };
        match result {
            Ok(Some(answer)) => {
                self.out.push_back([&[RESPONSE][..], &answer].concat());
            }
            // The answer has been given, or comes at the end of a block.
            Ok(None) => {}
            Err(code) => {
                self.block = None;
                self.out.push_back(vec![ERROR, code.0]);
            }
        }
    }

    fn on_stimulus(&mut self, packet: &[u8]) {
        let locked = self.locked.contains(Resources::STIM);
        let Some((number, list, data)) = self.id.decode(packet, self.big_endian) else {
            return;
        };
        if locked || !self.connected {
            return;
        }
        for (i, l) in self.lists.iter_mut().enumerate() {
            let number = match list {
                Some(list) => (usize::from(list) == i).then_some(number),
                None => number.checked_sub(l.first),
            };
            let slot = number.and_then(|n| l.stimuli.get_mut(usize::from(n)));
            if let Some(slot) = slot.filter(|_| l.mode & 0x02 != 0) {
                *slot = Some(data.to_vec());
                return;
            }
        }
    }

    #[allow(clippy::too_many_lines)]
    fn run(
        &mut self,
        command: Command,
        packet: &[u8],
        now: Duration,
    ) -> Result<Option<Vec<u8>>, ErrorCode> {
        if self.locked.intersects(needs(command)) {
            return Err(ErrorCode::ACCESS_LOCKED);
        }
        // So that all commands have their parameters.
        let mut p = packet[1..].to_vec();
        p.resize(p.len().max(7), 0);
        let long = self.word(&p[3..7]);
        let done = Ok(Some(Vec::new()));
        match command {
            Command::CONNECT => {
                self.connected = true;
                self.locked = self.protected;
                let mut resources = Resources::CALIBRATION | Resources::DAQ | Resources::STIM;
                resources.set(Resources::PROGRAMMING, !self.sectors.is_empty());
                let mode = u8::from(self.big_endian)
                    | low(self.granularity >> 1) << 1
                    | if self.block_mode { 0x40 } else { 0 }
                    | 0x80;
                let mut answer = vec![resources.bits(), mode, low(self.max_cto)];
                answer.extend(self.bytes(u32::try_from(self.max_dto).unwrap_or(8), 2));
                answer.extend([1, 1]);
                Ok(Some(answer))
            }
            Command::DISCONNECT => {
                self.end_session();
                done
            }
            Command::GET_STATUS => {
                let running = self.lists.iter().any(|list| list.running);
                let status = if running { 0x40 } else { 0 };
                Ok(Some(vec![status, self.locked.bits(), 0, 0, 0]))
            }
            Command::GET_COMM_MODE_INFO => {
                let (block, max) = if self.block_mode {
                    (1, low(MAX_BLOCK))
                } else {
                    (0, 0)
                };
                Ok(Some(vec![0, block, 0, max, 0, 0, 0x10]))
            }
            Command::GET_ID => {
                let text = match p[0] {
                    0..=2 => self.name.clone().into_bytes(),
                    _ => Vec::new(),
                };
                let len = self.bytes(u32::try_from(text.len()).unwrap_or(0), 4);
                let mut answer = vec![0, 0, 0];
                answer.extend(len);
                self.text = Some(text);
                Ok(Some(answer))
            }
            Command::GET_SEED => {
                if p[0] == 0 {
                    self.asked = Resources::from_bits_retain(p[1]);
                    self.seed_sent = 0;
                    self.received_key.clear();
                }
                if !self.locked.intersects(self.asked) {
                    return Ok(Some(vec![0]));
                }
                let rest = &self.seed[self.seed_sent.min(self.seed.len())..];
                let part = &rest[..rest.len().min(self.max_cto - 2)];
                let answer = [&[low(rest.len())], part].concat();
                self.seed_sent += part.len();
                Ok(Some(answer))
            }
            Command::UNLOCK => self.unlock(p[0], &packet[2.min(packet.len())..]),
            Command::SET_MTA => {
                self.pointer = long;
                self.text = None;
                done
            }
            Command::UPLOAD => self.upload(p[0].into()),
            Command::SHORT_UPLOAD => {
                self.pointer = long;
                self.text = None;
                self.upload(p[0].into())
            }
            Command::DOWNLOAD | Command::DOWNLOAD_NEXT | Command::PROGRAM_NEXT => {
                self.download(command, packet)
            }
            Command::PROGRAM if p[0] == 0 && self.programming => done,
            Command::PROGRAM => self.download(command, packet),
            Command::BUILD_CHECKSUM => {
                let range = self.range(long as usize)?;
                let data = &self.page()[range];
                let value = self.checksum.compute(data, self.big_endian);
                let mut answer = vec![self.checksum.0, 0, 0];
                answer.extend(self.bytes(value.unwrap_or(0), 4));
                self.pointer = self.pointer.wrapping_add(long);
                Ok(Some(answer))
            }
            Command::SET_CAL_PAGE => {
                if p[2] > 1 || (p[1] != 0 && p[0] & 0x80 == 0) {
                    return Err(ErrorCode::INVALID_PAGE);
                }
                if p[0] & 1 != 0 {
                    self.own_page = p[2];
                }
                if p[0] & 2 != 0 {
                    self.xcp_page = p[2];
                }
                done
            }
            Command::GET_CAL_PAGE => match (p[0], p[1]) {
                (1, 0) => Ok(Some(vec![0, 0, self.own_page])),
                (2, 0) => Ok(Some(vec![0, 0, self.xcp_page])),
                (_, 0) => Err(ErrorCode::INVALID_MODE),
                _ => Err(ErrorCode::INVALID_SEGMENT),
            },
            Command::GET_PAG_PROCESSOR_INFO => Ok(Some(vec![1, 0])),
            Command::COPY_CAL_PAGE => match p[..4] {
                [0, 1, 0, 0] => {
                    self.memory.clone_from(&self.flash);
                    done
                }
                [0, 0 | 1, 0, 1] => Err(ErrorCode::WRITE_PROTECTED),
                _ => Err(ErrorCode::INVALID_PAGE),
            },
            Command::PROGRAM_START
            | Command::PROGRAM_CLEAR
            | Command::PROGRAM_RESET
            | Command::GET_PGM_PROCESSOR_INFO
            | Command::GET_SECTOR_INFO
                if !self.sectors.is_empty() =>
            {
                self.program(command, &p, long)
            }
            _ => self.run_daq(command, &p, long, now),
        }
    }

    fn end_session(&mut self) {
        self.connected = false;
        self.programming = false;
        self.block = None;
        for list in &mut self.lists {
            list.running = false;
        }
        self.due.fill(None);
    }

    fn unlock(&mut self, left: u8, data: &[u8]) -> Result<Option<Vec<u8>>, ErrorCode> {
        let left = usize::from(left);
        let part = &data[..data.len().min(left).min(self.max_cto - 2)];
        self.received_key.extend_from_slice(part);
        if part.len() < left {
            return Ok(Some(vec![self.locked.bits()]));
        }
        let received = std::mem::take(&mut self.received_key);
        let key = self.key.as_ref().map(|key| key(self.asked, &self.seed));
        if key != Some(received) {
            self.end_session();
            return Err(ErrorCode::ACCESS_LOCKED);
        }
        self.locked.remove(self.asked);
        Ok(Some(vec![self.locked.bits()]))
    }

    fn page(&self) -> &[u8] {
        // While programming, that is what is of interest.
        if self.xcp_page == 1 || self.programming {
            &self.flash
        } else {
            &self.memory
        }
    }

    /// The bytes of these elements at the pointer.
    fn range(&self, elements: usize) -> Result<std::ops::Range<usize>, ErrorCode> {
        let start = self.pointer as usize * self.granularity;
        let end = start + elements * self.granularity;
        if end > self.memory.len() {
            return Err(ErrorCode::OUT_OF_RANGE);
        }
        Ok(start..end)
    }

    fn upload(&mut self, elements: usize) -> Result<Option<Vec<u8>>, ErrorCode> {
        let bytes = elements * self.granularity;
        let each = self.max_cto - self.granularity;
        if bytes > each && !self.block_mode {
            return Err(ErrorCode::OUT_OF_RANGE);
        }
        let data = if let Some(text) = &mut self.text {
            let mut data: Vec<u8> = text.drain(..bytes.min(text.len())).collect();
            data.resize(bytes, 0);
            data
        } else {
            let range = self.range(elements)?;
            self.pointer += u32::try_from(elements).unwrap_or(0);
            self.page()[range].to_vec()
        };
        for part in data.chunks(each / self.granularity * self.granularity) {
            let mut answer = vec![RESPONSE];
            answer.resize(self.granularity, 0);
            answer.extend_from_slice(part);
            self.out.push_back(answer);
        }
        Ok(None)
    }

    fn download(&mut self, command: Command, packet: &[u8]) -> Result<Option<Vec<u8>>, ErrorCode> {
        let program = matches!(command, Command::PROGRAM | Command::PROGRAM_NEXT);
        let first = matches!(command, Command::DOWNLOAD | Command::PROGRAM);
        if program && !self.programming {
            return Err(ErrorCode::SEQUENCE);
        }
        let left = packet.get(1).copied().map_or(0, usize::from);
        if !first && self.block != Some(left) {
            return Err(ErrorCode::SEQUENCE);
        }
        let header = self.granularity.max(2);
        let each = (self.max_cto - header) / self.granularity;
        if left > each && (!self.block_mode || left > each * MAX_BLOCK) {
            return Err(ErrorCode::OUT_OF_RANGE);
        }
        let n = left.min(each);
        let range = self.range(n)?;
        let data = packet.get(header..header + n * self.granularity);
        let data = data.ok_or(ErrorCode::SYNTAX)?;
        if program {
            self.check_sectors(&range)?;
            if self.flash[range.clone()].iter().any(|byte| *byte != 0xFF) {
                return Err(ErrorCode::GENERIC);
            }
            self.flash[range].copy_from_slice(data);
        } else {
            if self.xcp_page == 1 {
                return Err(ErrorCode::WRITE_PROTECTED);
            }
            self.memory[range].copy_from_slice(data);
        }
        self.pointer += u32::try_from(n).unwrap_or(0);
        self.block = (left > n).then_some(left - n);
        Ok(self.block.is_none().then(Vec::new))
    }

    fn check_sectors(&self, range: &std::ops::Range<usize>) -> Result<(), ErrorCode> {
        let mut position = range.start;
        while position < range.end {
            let sector = self.sectors.iter().find_map(|&(start, len)| {
                let sector = start as usize..start as usize + len as usize;
                sector.contains(&position).then_some(sector)
            });
            position = sector.ok_or(ErrorCode::OUT_OF_RANGE)?.end;
        }
        Ok(())
    }

    fn program(
        &mut self,
        command: Command,
        p: &[u8],
        long: u32,
    ) -> Result<Option<Vec<u8>>, ErrorCode> {
        let done = Ok(Some(Vec::new()));
        match command {
            Command::PROGRAM_START => {
                if self.lists.iter().any(|list| list.running) {
                    return Err(ErrorCode::DAQ_ACTIVE);
                }
                self.programming = true;
                let (mode, blocks) = if self.block_mode {
                    (1, low(MAX_BLOCK))
                } else {
                    (0, 0)
                };
                Ok(Some(vec![0, mode, low(self.max_cto), blocks, 0, 0]))
            }
            Command::PROGRAM_CLEAR if !self.programming => Err(ErrorCode::SEQUENCE),
            Command::PROGRAM_CLEAR => {
                let range = if p[0] == 0 {
                    self.range(long as usize)?
                } else {
                    0..self.flash.len()
                };
                if p[0] == 0 {
                    self.check_sectors(&range)?;
                }
                for &(start, len) in &self.sectors {
                    let sector = start as usize..start as usize + len as usize;
                    if sector.start < range.end && range.start < sector.end {
                        if let Some(sector) = self.flash.get_mut(sector) {
                            sector.fill(0xFF);
                        }
                    }
                }
                done
            }
            Command::PROGRAM_RESET => {
                self.end_session();
                self.memory.clone_from(&self.flash);
                (self.own_page, self.xcp_page) = (0, 0);
                done
            }
            Command::GET_PGM_PROCESSOR_INFO => {
                // By address and by function.
                Ok(Some(vec![3, low(self.sectors.len())]))
            }
            _ => {
                let sector = self.sectors.get(usize::from(p[1]));
                let &(start, len) = sector.ok_or(ErrorCode::OUT_OF_RANGE)?;
                let value = match p[0] {
                    0 => start / u32::try_from(self.granularity).unwrap_or(1),
                    1 => len,
                    _ => return Err(ErrorCode::OUT_OF_RANGE),
                };
                let mut answer = vec![p[1], p[1], 0];
                answer.extend(self.bytes(value, 4));
                Ok(Some(answer))
            }
        }
    }

    #[allow(clippy::too_many_lines)]
    fn run_daq(
        &mut self,
        command: Command,
        p: &[u8],
        long: u32,
        now: Duration,
    ) -> Result<Option<Vec<u8>>, ErrorCode> {
        let done = Ok(Some(Vec::new()));
        let number = self.word(&p[1..3]) as usize;
        let dynamic = self.static_lists.is_none();
        match command {
            Command::GET_DAQ_PROCESSOR_INFO => {
                let time = if self.timestamp_size > 0 { 0x10 } else { 0 };
                let mut answer = vec![u8::from(dynamic) | 2 | time];
                let lists = if dynamic { MAX_LISTS } else { self.lists.len() };
                for n in [lists, self.events.len()] {
                    answer.extend(self.bytes(u32::try_from(n).unwrap_or(0), 2));
                }
                answer.extend([0, (low(self.id.len()) - 1) << 6]);
                Ok(Some(answer))
            }
            Command::GET_DAQ_RESOLUTION_INFO => {
                let unit = low(self.granularity);
                // Microseconds.
                let mut answer = vec![unit, 252, unit, 252, 3 << 4 | low(self.timestamp_size)];
                answer.extend(self.bytes(1, 2));
                Ok(Some(answer))
            }
            Command::GET_DAQ_EVENT_INFO => {
                let event = self.events.get(number).ok_or(ErrorCode::OUT_OF_RANGE)?;
                let name = event.0.as_bytes().to_vec();
                let millis = u8::try_from(event.1.as_millis()).unwrap_or(0);
                let answer = vec![0x0C, 255, low(name.len()), millis, 6, 0];
                self.text = Some(name);
                Ok(Some(answer))
            }
            Command::GET_DAQ_CLOCK => {
                #[allow(clippy::cast_possible_truncation)] // It starts again at 0.
                let time = now.as_micros() as u32;
                Ok(Some([&[0; 3], &self.bytes(time, 4)[..]].concat()))
            }
            Command::GET_DAQ_LIST_INFO => {
                self.lists.get(number).ok_or(ErrorCode::OUT_OF_RANGE)?;
                let list = self.static_lists.as_ref().and_then(|l| l.get(number));
                let list = list.ok_or(ErrorCode::UNKNOWN)?;
                let kind = if list.stimulates { 0x0C } else { 0x04 };
                Ok(Some(vec![kind, list.packets, list.entries, 0, 0]))
            }
            Command::FREE_DAQ if dynamic => {
                self.reset_lists();
                done
            }
            Command::ALLOC_DAQ if dynamic => {
                if number > MAX_LISTS {
                    return Err(ErrorCode::MEMORY_OVERFLOW);
                }
                self.lists = vec![List::default(); number];
                done
            }
            Command::START_STOP_SYNCH => {
                if p[0] > 2 {
                    return Err(ErrorCode::INVALID_MODE);
                }
                for list in &mut self.lists {
                    if p[0] == 0 {
                        list.running = false;
                    } else if std::mem::take(&mut list.selected) {
                        list.running = p[0] == 1;
                    }
                }
                self.schedule(now);
                done
            }
            Command::WRITE_DAQ => {
                let (list, packet, entry) = self.list_pointer.ok_or(ErrorCode::DAQ_CONFIG)?;
                let size = usize::from(p[1]) * self.granularity;
                let packet = &mut self.lists[list].packets[packet];
                let others = packet.iter().enumerate().filter(|(i, _)| *i != entry);
                let used: usize = others.map(|(_, (_, size))| size).sum();
                if used + size > self.max_dto - self.id.len() {
                    return Err(ErrorCode::DAQ_CONFIG);
                }
                *packet.get_mut(entry).ok_or(ErrorCode::DAQ_CONFIG)? = (long, size);
                self.list_pointer = Some((list, self.list_pointer.map_or(0, |p| p.1), entry + 1));
                done
            }
            Command::ALLOC_ODT
            | Command::ALLOC_ODT_ENTRY
            | Command::CLEAR_DAQ_LIST
            | Command::SET_DAQ_PTR
            | Command::SET_DAQ_LIST_MODE
            | Command::START_STOP_DAQ_LIST => {
                let first: usize = self
                    .lists
                    .iter()
                    .take(number)
                    .map(|l| l.packets.len())
                    .sum();
                let event = u16::try_from(self.word(&p[3..5])).unwrap_or(u16::MAX);
                let list = self.lists.get_mut(number).ok_or(ErrorCode::OUT_OF_RANGE)?;
                let (packet, entry) = (usize::from(p[3]), usize::from(p[4]));
                match command {
                    Command::ALLOC_ODT if dynamic => list.packets = vec![Vec::new(); packet],
                    Command::ALLOC_ODT_ENTRY if dynamic => {
                        let packet = list.packets.get_mut(packet);
                        *packet.ok_or(ErrorCode::OUT_OF_RANGE)? = vec![(0, 0); entry];
                    }
                    Command::CLEAR_DAQ_LIST => {
                        list.running = false;
                        list.packets.iter_mut().for_each(|p| p.fill((0, 0)));
                        self.schedule(now);
                    }
                    Command::SET_DAQ_PTR => {
                        let entries = list.packets.get(packet).map_or(0, Vec::len);
                        if entry >= entries {
                            return Err(ErrorCode::OUT_OF_RANGE);
                        }
                        self.list_pointer = Some((number, packet, entry));
                    }
                    Command::SET_DAQ_LIST_MODE => {
                        (list.mode, list.event) = (p[0], event);
                        (list.prescaler, list.count) = (p[5].max(1), 0);
                        list.stimuli = vec![None; list.packets.len()];
                    }
                    Command::START_STOP_DAQ_LIST => {
                        match p[0] {
                            2 => list.selected = true,
                            mode @ 0..=1 => list.running = mode == 1,
                            _ => return Err(ErrorCode::INVALID_MODE),
                        }
                        if self.id == IdField::Absolute
                            && first + list.packets.len() > usize::from(SERVICE)
                        {
                            return Err(ErrorCode::DAQ_CONFIG);
                        }
                        list.first = low(first);
                        self.schedule(now);
                        return Ok(Some(vec![low(first)]));
                    }
                    _ => return Err(ErrorCode::UNKNOWN),
                }
                done
            }
            _ => Err(ErrorCode::UNKNOWN),
        }
    }

    /// Lets the events run that have something to do.
    fn schedule(&mut self, now: Duration) {
        for (i, (due, (_, period))) in self.due.iter_mut().zip(&self.events).enumerate() {
            let used = |list: &List| list.running && usize::from(list.event) == i;
            if period.is_zero() || !self.lists.iter().any(used) {
                *due = None;
            } else if due.is_none() {
                *due = Some(now + *period);
            }
        }
    }

    /// Runs it in a thread of its own.
    pub fn start(self, transport: impl Transport + Send + 'static) -> RunningSlave {
        let slave = Arc::new(Mutex::new(self));
        let stop = Arc::new(AtomicBool::new(false));
        let thread = std::thread::spawn({
            let (slave, stop) = (Arc::clone(&slave), Arc::clone(&stop));
            move || {
                if let Err(e) = serve(&slave, transport, &stop) {
                    log::warn!("the simulated slave stopped: {e}");
                }
            }
        });
        RunningSlave {
            slave,
            stop,
            thread: Some(thread),
        }
    }
}

fn serve(
    slave: &Mutex<Slave>,
    mut transport: impl Transport,
    stop: &AtomicBool,
) -> crate::Result<()> {
    let start = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        let wait = {
            let mut slave = lock(slave);
            slave.on_timeout(start.elapsed());
            while let Some(packet) = slave.poll_transmit() {
                transport.send(&packet)?;
            }
            let next = slave.next_wakeup();
            let wait = next.map(|next| next.saturating_sub(start.elapsed()));
            // To notice what was changed from outside.
            wait.map_or(Duration::from_millis(20), |wait| {
                wait.min(Duration::from_millis(20))
            })
        };
        if let Some((_, packet)) = transport.recv(wait)? {
            lock(slave).on_packet(&packet, start.elapsed());
        }
    }
    Ok(())
}

pub(crate) fn lock<T>(slave: &Mutex<T>) -> MutexGuard<'_, T> {
    slave.lock().unwrap_or_else(PoisonError::into_inner)
}

/// What a command needs to be unlocked.
const fn needs(command: Command) -> Resources {
    match command {
        Command::DOWNLOAD
        | Command::DOWNLOAD_NEXT
        | Command::SET_CAL_PAGE
        | Command::COPY_CAL_PAGE => Resources::CALIBRATION,
        Command::FREE_DAQ
        | Command::ALLOC_DAQ
        | Command::ALLOC_ODT
        | Command::ALLOC_ODT_ENTRY
        | Command::CLEAR_DAQ_LIST
        | Command::SET_DAQ_PTR
        | Command::WRITE_DAQ
        | Command::SET_DAQ_LIST_MODE
        | Command::START_STOP_DAQ_LIST
        | Command::START_STOP_SYNCH => Resources::DAQ,
        Command::PROGRAM_START
        | Command::PROGRAM_CLEAR
        | Command::PROGRAM
        | Command::PROGRAM_NEXT
        | Command::PROGRAM_RESET => Resources::PROGRAMMING,
        _ => Resources::empty(),
    }
}

/// A [`Slave`] that runs in a thread. When it is dropped, it stops.
#[derive(Debug)]
pub struct RunningSlave {
    slave: Arc<Mutex<Slave>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl RunningSlave {
    /// The slave, to look at it or change it. It doesn't answer meanwhile.
    pub fn lock(&self) -> MutexGuard<'_, Slave> {
        lock(&self.slave)
    }
}

impl Drop for RunningSlave {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
