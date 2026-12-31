//! A simulated control unit that speaks CCP.

use std::collections::VecDeque;
use std::fmt;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use super::{Command, PACKET, RETURN, Resources, ReturnCode};
use crate::codes::ChecksumType;
use crate::slave::lock;
use crate::transport::Transport;
use crate::xcp::low;

/// How many lists it has, and how many packets each of them.
const LISTS: usize = 4;
const PACKETS: usize = 8;

type SlaveKey = Box<dyn Fn(Resources, &[u8]) -> Vec<u8> + Send>;

#[derive(Debug, Clone, Default)]
struct List {
    /// Position, address and size of each element.
    packets: Vec<Vec<(usize, usize, usize)>>,
    last: usize,
    event: u8,
    prescaler: u16,
    count: u16,
    prepared: bool,
    running: bool,
}

/// A simulated slave for CCP, without threads or transport. [`Slave::start`] runs it.
///
/// It has 4 lists for measuring, each with 8 packets. Its checksums are CRC-32.
pub struct Slave {
    station: u16,
    big_endian: bool,
    name: String,
    seed: [u8; 4],
    key: Option<SlaveKey>,
    protected: Resources,
    /// Periods of the events.
    events: Vec<Duration>,

    memory: Vec<u8>,
    page: u32,
    connected: bool,
    locked: Resources,
    asked: Resources,
    pointer: u32,
    text: Option<Vec<u8>>,
    lists: Vec<List>,
    list_pointer: (usize, usize, usize),
    due: Vec<Option<Duration>>,
    out: VecDeque<Vec<u8>>,
    refuse: Option<(u32, ReturnCode)>,
    ignore: u32,
}

impl fmt::Debug for Slave {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Slave")
            .field("station", &self.station)
            .field("connected", &self.connected)
            .field("memory", &self.memory.len())
            .finish_non_exhaustive()
    }
}

impl Slave {
    /// A slave with this station address and memory, which starts at address 0. The low byte of
    /// its numbers is first.
    pub fn new(station: u16, memory: impl Into<Vec<u8>>) -> Self {
        Self {
            station,
            big_endian: false,
            name: "slave".to_owned(),
            seed: [0; 4],
            key: None,
            protected: Resources::empty(),
            events: Vec::new(),
            memory: memory.into(),
            page: 0,
            connected: false,
            locked: Resources::empty(),
            asked: Resources::empty(),
            pointer: 0,
            text: None,
            lists: vec![List::default(); LISTS],
            list_pointer: (0, 0, 0),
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

    /// With a name, which [`Ccp::identity`](super::Ccp::identity) returns.
    #[must_use]
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = name.into();
        self
    }

    /// With a seed and a function that computes the key, for what is protected.
    #[must_use]
    pub fn with_key(
        mut self,
        protected: Resources,
        seed: [u8; 4],
        key: impl Fn(Resources, &[u8]) -> Vec<u8> + Send + 'static,
    ) -> Self {
        self.protected = protected;
        self.seed = seed;
        self.key = Some(Box::new(key));
        self
    }

    /// With another event. The first one is number 0. With a period of zero, it only happens by
    /// [`Slave::trigger`].
    #[must_use]
    pub fn with_event(mut self, period: Duration) -> Self {
        self.events.push(period);
        self.due.push(None);
        self
    }

    /// Its memory.
    pub fn memory(&self) -> &[u8] {
        &self.memory
    }

    /// Its memory, to change it.
    pub fn memory_mut(&mut self) -> &mut [u8] {
        &mut self.memory
    }

    /// Whether there is a session.
    pub const fn is_connected(&self) -> bool {
        self.connected
    }

    /// Refuses the next commands, to test how a master handles that.
    pub const fn refuse(&mut self, commands: u32, code: ReturnCode) {
        self.refuse = Some((commands, code));
    }

    /// Doesn't answer the next commands.
    pub const fn ignore(&mut self, commands: u32) {
        self.ignore = commands;
    }

    fn number(&self, bytes: &[u8]) -> u32 {
        let join = |value: u32, byte: &u8| value << 8 | u32::from(*byte);
        if self.big_endian {
            bytes.iter().fold(0, join)
        } else {
            bytes.iter().rev().fold(0, join)
        }
    }

    const fn long(&self, value: u32) -> [u8; 4] {
        if self.big_endian {
            value.to_be_bytes()
        } else {
            value.to_le_bytes()
        }
    }

    /// The next frame to send.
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
                let period = self.events[event];
                self.due[event] = Some((due + period).max(now + period / 2));
                self.trigger(low(event));
            }
        }
    }

    /// Lets an event happen, at which the measurements are sent.
    pub fn trigger(&mut self, event: u8) {
        for (i, list) in self.lists.iter_mut().enumerate() {
            if !list.running || list.event != event {
                continue;
            }
            list.count += 1;
            if list.count < list.prescaler {
                continue;
            }
            list.count = 0;
            for (j, elements) in list.packets.iter().take(list.last + 1).enumerate() {
                let mut packet = vec![0; 1 + PACKET];
                packet[0] = low(i * PACKETS + j);
                for &(position, address, size) in elements {
                    if let Some(data) = self.memory.get(address..address + size) {
                        packet[1 + position..][..size].copy_from_slice(data);
                    }
                }
                self.out.push_back(packet);
            }
        }
    }

    /// Takes a frame of the master. `now` is any clock that only goes forward.
    pub fn on_packet(&mut self, packet: &[u8], now: Duration) {
        let &[code, counter, ref parameters @ ..] = packet else {
            return;
        };
        let command = Command(code);
        let mut p = [0; 6];
        let n = parameters.len().min(6);
        p[..n].copy_from_slice(&parameters[..n]);
        if self.ignore > 0 {
            self.ignore -= 1;
            return;
        }
        if command == Command::CONNECT {
            // Others are on the same bus.
            if u16::from_le_bytes([p[0], p[1]]) != self.station {
                self.stop();
                return;
            }
            self.connected = true;
            self.locked = self.protected;
        }
        if !self.connected {
            return;
        }
        let result = match &mut self.refuse {
            Some((left @ 1.., code)) => {
                *left -= 1;
                Err(*code)
            }
            _ => self.run(command, p, now),
        };
        let (code, data) = match result {
            Ok(data) => (ReturnCode::ACKNOWLEDGE, data),
            Err(code) => (code, [0; 5]),
        };
        self.out
            .push_back([&[RETURN, code.0, counter][..], &data].concat());
    }

    fn stop(&mut self) {
        self.connected = false;
        for list in &mut self.lists {
            list.running = false;
        }
        self.due.fill(None);
    }

    fn range(&self, len: usize) -> Result<std::ops::Range<usize>, ReturnCode> {
        let start = self.pointer as usize;
        if start + len > self.memory.len() {
            return Err(ReturnCode::OUT_OF_RANGE);
        }
        Ok(start..start + len)
    }

    fn upload(&mut self, len: usize) -> Result<[u8; 5], ReturnCode> {
        let mut answer = [0; 5];
        let target = answer.get_mut(..len).ok_or(ReturnCode::OUT_OF_RANGE)?;
        if let Some(text) = &mut self.text {
            let part: Vec<u8> = text.drain(..len.min(text.len())).collect();
            target[..part.len()].copy_from_slice(&part);
        } else {
            let range = self.range(len)?;
            target.copy_from_slice(&self.memory[range]);
            self.pointer += u32::from(low(len));
        }
        Ok(answer)
    }

    fn write(&mut self, data: &[u8]) -> Result<[u8; 5], ReturnCode> {
        let range = self.range(data.len())?;
        self.memory[range].copy_from_slice(data);
        self.pointer += u32::from(low(data.len()));
        let [a, b, c, d] = self.long(self.pointer);
        Ok([0, a, b, c, d])
    }

    #[allow(clippy::many_single_char_names)]
    fn run(&mut self, command: Command, p: [u8; 6], now: Duration) -> Result<[u8; 5], ReturnCode> {
        if self.locked.intersects(needs(command)) {
            return Err(ReturnCode::ACCESS_LOCKED);
        }
        let done = Ok([0; 5]);
        match command {
            Command::CONNECT => done,
            Command::DISCONNECT => {
                self.stop();
                done
            }
            Command::GET_CCP_VERSION => Ok([2, 1, 0, 0, 0]),
            Command::EXCHANGE_ID => {
                let text = self.name.clone().into_bytes();
                let len = low(text.len());
                self.text = Some(text);
                Ok([len, 0, Resources::all().bits(), self.locked.bits(), 0])
            }
            Command::GET_SEED => {
                self.asked = Resources::from_bits_retain(p[0]);
                let [a, b, c, d] = self.seed;
                Ok([u8::from(self.locked.intersects(self.asked)), a, b, c, d])
            }
            Command::UNLOCK => {
                let key = self.key.as_ref().map(|key| key(self.asked, &self.seed));
                if key.is_none_or(|key| !p.starts_with(&key)) {
                    return Err(ReturnCode::ACCESS_LOCKED);
                }
                self.locked.remove(self.asked);
                Ok([(Resources::all() - self.locked).bits(), 0, 0, 0, 0])
            }
            Command::SET_MTA => {
                self.pointer = self.number(&p[2..]);
                self.text = None;
                done
            }
            Command::UPLOAD => self.upload(p[0].into()),
            Command::SHORT_UP => {
                self.pointer = self.number(&p[2..]);
                self.text = None;
                self.upload(p[0].into())
            }
            Command::DNLOAD | Command::PROGRAM => {
                let data = p[1..].get(..p[0].into());
                self.write(data.ok_or(ReturnCode::OUT_OF_RANGE)?)
            }
            Command::DNLOAD_6 | Command::PROGRAM_6 => self.write(&p),
            Command::CLEAR_MEMORY => {
                let range = self.range(self.number(&p[..4]) as usize)?;
                self.memory[range].fill(0xFF);
                done
            }
            Command::BUILD_CHKSUM => {
                let range = self.range(self.number(&p[..4]) as usize)?;
                let sum = ChecksumType::CRC_32.compute(&self.memory[range], self.big_endian);
                let [a, b, c, d] = self.long(sum.unwrap_or_default());
                Ok([4, a, b, c, d])
            }
            Command::GET_ACTIVE_CAL_PAGE => {
                let [a, b, c, d] = self.long(self.page);
                Ok([0, a, b, c, d])
            }
            Command::SELECT_CAL_PAGE => {
                self.page = self.pointer;
                done
            }
            _ => self.run_daq(command, p, now),
        }
    }

    fn run_daq(
        &mut self,
        command: Command,
        p: [u8; 6],
        now: Duration,
    ) -> Result<[u8; 5], ReturnCode> {
        let number = usize::from(p[0]);
        match command {
            Command::GET_DAQ_SIZE => {
                let list = self.lists.get_mut(number);
                let packets = vec![Vec::new(); PACKETS];
                *list.ok_or(ReturnCode::OUT_OF_RANGE)? = List {
                    packets,
                    ..List::default()
                };
                return Ok([low(PACKETS), low(number * PACKETS), 0, 0, 0]);
            }
            Command::SET_DAQ_PTR => {
                let (packet, position) = (usize::from(p[1]), usize::from(p[2]));
                if number >= LISTS || packet >= PACKETS || position >= PACKET {
                    return Err(ReturnCode::OUT_OF_RANGE);
                }
                self.list_pointer = (number, packet, position);
            }
            Command::WRITE_DAQ => {
                let (list, packet, position) = self.list_pointer;
                let size = usize::from(p[0]);
                let address = self.number(&p[2..]) as usize;
                if !matches!(size, 1 | 2 | 4) || position + size > PACKET {
                    return Err(ReturnCode::OUT_OF_RANGE);
                }
                let packet = self.lists[list].packets.get_mut(packet);
                let elements = packet.ok_or(ReturnCode::DAQ_INIT_REQUEST)?;
                // One that is written again, as its answer got lost.
                elements.retain(|(other, ..)| *other != position);
                elements.push((position, address, size));
            }
            Command::START_STOP => {
                let number = usize::from(p[1]);
                let prescaler = self.number(&p[4..]);
                let list = self.lists.get_mut(number);
                let list = list.ok_or(ReturnCode::OUT_OF_RANGE)?;
                (list.last, list.event) = (p[2].into(), p[3]);
                list.prescaler = u16::try_from(prescaler).unwrap_or(1).max(1);
                list.count = 0;
                match p[0] {
                    0 | 1 => list.running = p[0] == 1,
                    2 => list.prepared = true,
                    _ => return Err(ReturnCode::OUT_OF_RANGE),
                }
                self.schedule(now);
            }
            Command::START_STOP_ALL => {
                for list in &mut self.lists {
                    list.running = p[0] == 1 && std::mem::take(&mut list.prepared);
                }
                self.schedule(now);
            }
            _ => return Err(ReturnCode::UNKNOWN),
        }
        Ok([0; 5])
    }

    fn schedule(&mut self, now: Duration) {
        for (i, (due, period)) in self.due.iter_mut().zip(&self.events).enumerate() {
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

/// What a command needs to be unlocked.
const fn needs(command: Command) -> Resources {
    match command {
        Command::DNLOAD | Command::DNLOAD_6 | Command::SELECT_CAL_PAGE => Resources::CALIBRATION,
        Command::GET_DAQ_SIZE
        | Command::SET_DAQ_PTR
        | Command::WRITE_DAQ
        | Command::START_STOP
        | Command::START_STOP_ALL => Resources::DAQ,
        Command::CLEAR_MEMORY | Command::PROGRAM | Command::PROGRAM_6 => Resources::PROGRAMMING,
        _ => Resources::empty(),
    }
}

fn serve(
    slave: &Mutex<Slave>,
    mut transport: impl Transport,
    stop: &AtomicBool,
) -> crate::Result<()> {
    let start = Instant::now();
    let longest = Duration::from_millis(20);
    while !stop.load(Ordering::Relaxed) {
        let wait = {
            let mut slave = lock(slave);
            slave.on_timeout(start.elapsed());
            while let Some(packet) = slave.poll_transmit() {
                transport.send(&packet)?;
            }
            let next = slave.next_wakeup().unwrap_or(Duration::MAX);
            next.saturating_sub(start.elapsed()).min(longest)
        };
        if let Some((_, packet)) = transport.recv(wait)? {
            lock(slave).on_packet(&packet, start.elapsed());
        }
    }
    Ok(())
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
