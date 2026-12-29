//! KW1281, with which vehicles of the VW group were diagnosed before KWP2000.
//!
//! There is no public specification. This follows what open source programs agree on.

use std::fmt;
use std::time::{Duration, Instant};

use super::cable::{Cable, NAME, SYNC, failed};
use super::clock;
use super::raw::BAUD_RATE;
use crate::legacy::as_can::{CanView, refused, to_frame};
use crate::legacy::worker::{Driver, Sink, Worker};
use crate::legacy::{AsCan, LinkInfo, Transport};
use crate::{Frame, Id, IdExt as _, Message, Result, Timestamp, id};

const LISTEN: Duration = Duration::from_millis(10);
/// The key bytes of KW1281, without their parity.
const KEY_BYTES: [u8; 2] = [0x01, 0x0A];
const BLOCK_END: u8 = 0x03;
/// A block's length also counts the counter, the title and the end.
const OVERHEAD: u8 = 3;
const MAX_DATA: usize = (u8::MAX - OVERHEAD) as usize;

const CAN_ID: u32 = 0x1281_0000;
const CAN_ID_MASK: u32 = 0x1FFF_FE00;
const CAN_ID_AFTER_WAKE_UP: u32 = 0x100;

/// A block: what both sides of KW1281 send.
#[derive(Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Kw1281Block {
    /// The address of the module, up to `7F`, whoever sends the block.
    pub address: u8,
    /// What it is, such as [`Kw1281Block::READ_FAULTS`].
    pub title: u8,
    /// Up to 252 bytes.
    pub data: Vec<u8>,
    /// Whether the module sent it by itself after it was woken up, to say what it is.
    pub after_wake_up: bool,
}

impl Kw1281Block {
    /// Asks for more of what the module says about itself.
    pub const READ_IDENTIFICATION: u8 = 0x00;
    /// Clears the fault codes.
    pub const CLEAR_FAULTS: u8 = 0x05;
    /// Ends the connection.
    pub const END: u8 = 0x06;
    /// Asks for the fault codes.
    pub const READ_FAULTS: u8 = 0x07;
    /// There is nothing more to say.
    pub const ACK: u8 = 0x09;
    /// The request was refused.
    pub const NAK: u8 = 0x0A;
    /// Asks for a group of measured values.
    pub const READ_GROUP: u8 = 0x29;
    /// A group of measured values.
    pub const GROUP: u8 = 0xE7;
    /// Text.
    pub const TEXT: u8 = 0xF6;
    /// Fault codes.
    pub const FAULTS: u8 = 0xFC;

    /// A block for a module.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`](crate::ErrorKind::InvalidInput) for an address above `7F` or more than 252 bytes.
    pub fn new(address: u8, title: u8, data: &[u8]) -> Result<Self> {
        let this = Self {
            address,
            title,
            data: data.into(),
            after_wake_up: false,
        };
        this.check()?;
        Ok(this)
    }

    fn check(&self) -> Result<()> {
        if self.address > 0x7F {
            return Err(refused("the address of a KW1281 module is at most 7F"));
        }
        if self.data.len() > MAX_DATA {
            return Err(refused("a KW1281 block has at most 252 bytes of data"));
        }
        Ok(())
    }
}

impl fmt::Debug for Kw1281Block {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Kw1281Block({:02X}: {:02X} {:02X?}",
            self.address, self.title, self.data
        )?;
        f.write_str(if self.after_wake_up {
            ", after waking up)"
        } else {
            ")"
        })
    }
}

/// The times of KW1281.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Kw1281Timing {
    /// How long a bit is at 5 baud.
    pub five_baud_bit: Duration,
    /// How long the line is left alone before waking up.
    pub idle_before_init: Duration,
    /// How long the first byte may take after the address.
    pub sync_wait: Duration,
    /// How long each of the two key bytes may take.
    pub keyword_wait: Duration,
    /// The pause before the second key byte is confirmed.
    pub keyword_reply_delay: Duration,
    /// The pause before every byte that is sent.
    pub byte_delay: Duration,
    /// How long a byte or its confirmation may take within a block.
    pub byte_timeout: Duration,
    /// How long the module may take to start a block.
    pub block_timeout: Duration,
    /// The pause before a block is sent.
    pub inter_block: Duration,
    /// The pause after which an ACK is sent to keep the connection.
    pub keep_alive: Duration,
    /// What the cable and its driver add to all that is received.
    pub latency: Duration,
}

impl Default for Kw1281Timing {
    fn default() -> Self {
        let ms = Duration::from_millis;
        Self {
            five_baud_bit: ms(200),
            idle_before_init: ms(300),
            sync_wait: ms(2000),
            keyword_wait: ms(100),
            keyword_reply_delay: ms(30),
            byte_delay: ms(5),
            byte_timeout: ms(100),
            block_timeout: ms(3000),
            inter_block: ms(10),
            keep_alive: ms(50),
            latency: ms(50),
        }
    }
}

/// How to open a [`Kw1281`] connection.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Kw1281Config {
    /// The serial port of the cable.
    pub address: String,
    /// The speed of the module: 10400 (the default), 9600 or 4800.
    pub baud_rate: u32,
    /// The times to keep.
    pub timing: Kw1281Timing,
    /// Whether to receive the blocks this side sends.
    pub receive_own_messages: bool,
}

impl Kw1281Config {
    /// A cable on a serial port, at 10400 baud.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            address: address.into(),
            baud_rate: BAUD_RATE,
            timing: Kw1281Timing::default(),
            receive_own_messages: false,
        }
    }

    /// Opens the cable. Nothing is sent yet.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Unsupported`](crate::ErrorKind::Unsupported) for what isn't a serial port.
    /// - [`ErrorKind::Initialization`](crate::ErrorKind::Initialization) if it can't be opened.
    pub fn open(&self) -> Result<Kw1281> {
        self.open_on(super::open_cable(&self.address, self.baud_rate)?)
    }

    /// Uses a connection that isn't built in. It has to be at the right speed, and to have
    /// [`Transport::set_break`]. The address is only for messages.
    ///
    /// # Errors
    ///
    /// If no thread can be started.
    pub fn open_on(&self, transport: Box<dyn Transport>) -> Result<Kw1281> {
        let info = LinkInfo {
            interface: NAME,
            channel: self.address.clone(),
            device: None,
            baud_rate: self.baud_rate,
        };
        let driver = BlockDriver {
            cable: Cable::new(transport, self.baud_rate, self.timing.latency),
            timing: self.timing.clone(),
            module: None,
        };
        let own = self.receive_own_messages;
        Ok(Kw1281 {
            worker: Worker::start(NAME, &info.channel, own, driver)?,
            info,
        })
    }
}

/// A KW1281 connection through a plain cable.
///
/// A module is woken up when the first block is sent to it. It then says what it is, in
/// blocks with [`Kw1281Block::after_wake_up`]. The connection is kept until a block with
/// [`Kw1281Block::END`] is sent, or one to another module.
#[derive(Debug)]
pub struct Kw1281 {
    worker: Worker<Kw1281Block, Kw1281Block>,
    info: LinkInfo,
}

impl Kw1281 {
    /// What it is.
    pub fn info(&self) -> &LinkInfo {
        &self.info
    }

    /// Sends a block. This can take some seconds, if the module has to be woken up. The
    /// timeout is only for waiting until the line is free.
    ///
    /// The answers end with an ACK or a NAK.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::InvalidInput`](crate::ErrorKind::InvalidInput) for a block that can't be sent.
    /// - [`ErrorKind::Timeout`](crate::ErrorKind::Timeout) if the line stayed busy.
    /// - [`ErrorKind::Operation`](crate::ErrorKind::Operation) if the module didn't wake up, or doesn't confirm the block.
    /// - [`ErrorKind::Closed`](crate::ErrorKind::Closed) if the cable is gone.
    pub fn send(&self, block: &Kw1281Block, timeout: Option<Duration>) -> Result<()> {
        block.check()?;
        self.worker.send(block.clone(), timeout)
    }

    /// Receives a block. `None` if there was none in time.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Operation`](crate::ErrorKind::Operation) if the module stopped answering. It is woken up again when
    ///   the next block is sent.
    /// - [`ErrorKind::Closed`](crate::ErrorKind::Closed) if the cable is gone.
    pub fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message<Kw1281Block>>> {
        self.worker.recv(timeout)
    }
}

impl CanView for Kw1281 {
    fn info(&self) -> &LinkInfo {
        self.info()
    }

    fn send_frame(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        let id = match frame {
            Frame::Data(_) | Frame::Fd(_) => frame.id().filter(Id::is_extended),
            _ => None,
        };
        let id = id.map_or(0, |id| id.as_raw());
        match frame.data() {
            [title, data @ ..] if id & CAN_ID_MASK == CAN_ID => {
                let address = id.to_be_bytes()[3];
                self.send(&Kw1281Block::new(address, *title, data)?, timeout)
            }
            _ => Err(refused(
                "KW1281 takes data frames with the identifier 0x12810000 plus the module's \
                 address, and the title and data of a block",
            )),
        }
    }

    fn receive(&self, timeout: Option<Duration>) -> Result<Option<Message<Option<Frame>>>> {
        let msg = self.recv(timeout)?;
        Ok(msg.map(|msg| {
            msg.map(|block| {
                let flag = if block.after_wake_up {
                    CAN_ID_AFTER_WAKE_UP
                } else {
                    0
                };
                let id = id::extended(CAN_ID | flag | u32::from(block.address)).ok()?;
                to_frame(id, &[&[block.title], &block.data[..]].concat())
            })
        }))
    }
}

impl AsCan {
    /// Presents a KW1281 connection.
    pub fn kw1281(link: Kw1281) -> Self {
        Self::from_view(Box::new(link))
    }
}

/// Who may send a block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Turn {
    Tester,
    Module(Why),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Why {
    WokenUp,
    Asked,
    KeptAlive,
}

/// The one that there is a connection with.
#[derive(Debug, Clone, Copy)]
struct Module {
    address: u8,
    counter: Option<u8>,
    turn: Turn,
    since: Instant,
}

struct BlockDriver {
    cable: Cable,
    timing: Kw1281Timing,
    module: Option<Module>,
}

/// The seven bits of an address, and one that makes the number of ones odd.
fn with_parity(address: u8) -> u8 {
    if address.count_ones() % 2 == 0 {
        address | 0x80
    } else {
        address
    }
}

impl BlockDriver {
    fn wake_up(&mut self, address: u8) -> Result<Module> {
        let timing = &self.timing;
        let quiet = clock::since(self.cable.last_byte);
        clock::sleep(timing.idle_before_init.saturating_sub(quiet));
        self.cable
            .five_baud(with_parity(address), timing.five_baud_bit)?;
        let sync = self.cable.expect("a sync byte", timing.sync_wait)?;
        if sync != SYNC {
            return Err(failed(format!(
                "got {sync:02X} instead of a sync byte; is the speed right?"
            )));
        }
        let what = "its key bytes";
        let first = self.cable.expect(what, timing.keyword_wait)?;
        let second = self.cable.expect(what, timing.keyword_wait)?;
        if [first & 0x7F, second & 0x7F] != KEY_BYTES {
            return Err(failed(format!(
                "{address:02X} doesn't have KW1281: its key bytes are {first:02X} {second:02X}"
            )));
        }
        clock::sleep(timing.keyword_reply_delay);
        self.cable.write(&[!second], Duration::ZERO)?;
        Ok(Module {
            address,
            counter: None,
            turn: Turn::Module(Why::WokenUp),
            since: clock::now(),
        })
    }

    fn put(&mut self, byte: u8) -> Result<()> {
        clock::sleep(self.timing.byte_delay);
        self.cable.write(&[byte], Duration::ZERO)
    }

    fn send_block(&mut self, module: &mut Module, title: u8, data: &[u8]) -> Result<()> {
        let len = u8::try_from(data.len()).unwrap_or(u8::MAX);
        let counter = module.counter.map_or(1, |c| c.wrapping_add(1));
        clock::sleep(self.timing.inter_block);
        for byte in [len.saturating_add(OVERHEAD), counter, title]
            .iter()
            .chain(data)
        {
            self.put(*byte)?;
            let timeout = self.timing.byte_timeout;
            let answer = self.cable.expect("a confirmation", timeout)?;
            if answer != !byte {
                return Err(failed(format!("{byte:02X} was confirmed as {answer:02X}")));
            }
        }
        self.put(BLOCK_END)?;
        module.counter = Some(counter);
        module.since = clock::now();
        Ok(())
    }

    /// The rest of a block after its length.
    fn receive_block(&mut self, module: &mut Module, len: u8) -> Result<(u8, Vec<u8>)> {
        if len < OVERHEAD {
            return Err(failed(format!("got a block with the length {len}")));
        }
        self.put(!len)?;
        let timeout = self.timing.byte_timeout;
        let mut bytes = Vec::with_capacity(len.into());
        for _ in 1..len {
            let byte = self.cable.expect("the rest of a block", timeout)?;
            self.put(!byte)?;
            bytes.push(byte);
        }
        let end = self.cable.expect("the end of a block", timeout)?;
        if end != BLOCK_END {
            return Err(failed(format!("a block ended with {end:02X}")));
        }
        // Some modules are known to count wrong, so theirs is taken.
        if module
            .counter
            .is_some_and(|c| c.wrapping_add(1) != bytes[0])
        {
            log::debug!("{NAME}: {:02X} counts wrong", module.address);
        }
        module.counter = Some(bytes[0]);
        module.since = clock::now();
        Ok((bytes[1], bytes.split_off(2)))
    }

    /// Lets the module say one thing, if it starts to within the timeout.
    fn hear(
        &mut self,
        module: &mut Module,
        why: Why,
        timeout: Duration,
        out: &Sink<Kw1281Block>,
    ) -> Result<()> {
        let [len] = *self.cable.read(&mut [0], timeout)? else {
            if clock::since(module.since) > self.timing.block_timeout + self.timing.latency {
                return Err(failed(format!("{:02X} stopped answering", module.address)));
            }
            return Ok(());
        };
        let time = Timestamp::now();
        let (title, data) = self.receive_block(module, len)?;
        let last = matches!(title, Kw1281Block::ACK | Kw1281Block::NAK);
        // Those that only end what was said by itself are of no interest.
        if !last || why == Why::Asked {
            let block = Kw1281Block {
                address: module.address,
                title,
                data,
                after_wake_up: why == Why::WokenUp,
            };
            out.received(block, time);
        }
        if last {
            module.turn = Turn::Tester;
            Ok(())
        } else {
            self.send_block(module, Kw1281Block::ACK, &[])
        }
    }

    /// Lets the module finish what it says.
    fn hear_all(&mut self, module: &mut Module, out: &Sink<Kw1281Block>) -> Result<()> {
        while let Turn::Module(why) = module.turn {
            self.hear(module, why, LISTEN, out)?;
        }
        Ok(())
    }

    fn try_transmit(
        &mut self,
        mut module: Option<Module>,
        block: &Kw1281Block,
        out: &Sink<Kw1281Block>,
    ) -> Result<Option<Module>> {
        let ends = block.title == Kw1281Block::END;
        if let Some(other) = &mut module {
            self.hear_all(other, out)?;
            if other.address != block.address {
                self.send_block(other, Kw1281Block::END, &[])?;
                module = None;
            }
        }
        let mut module = match module {
            Some(module) => module,
            // There is nothing to end.
            None if ends => return Ok(None),
            None => self.wake_up(block.address)?,
        };
        self.hear_all(&mut module, out)?;
        self.send_block(&mut module, block.title, &block.data)?;
        out.sent(|| block.clone());
        module.turn = Turn::Module(Why::Asked);
        // The module doesn't answer that.
        Ok((!ends).then_some(module))
    }
}

impl Driver for BlockDriver {
    type Request = Kw1281Block;
    type Event = Kw1281Block;

    fn transmit(&mut self, block: &Kw1281Block, out: &Sink<Kw1281Block>) -> Result<()> {
        // If this fails, the connection is over.
        let module = self.module.take();
        self.module = self.try_transmit(module, block, out)?;
        Ok(())
    }

    fn listen(&mut self, out: &Sink<Kw1281Block>) -> Result<()> {
        let Some(mut module) = self.module.take() else {
            // Only to notice when the cable is gone.
            return self.cable.read(&mut [0; 16], LISTEN).map(|_| ());
        };
        match module.turn {
            Turn::Module(why) => self.hear(&mut module, why, LISTEN, out)?,
            Turn::Tester => {
                let left = self
                    .timing
                    .keep_alive
                    .saturating_sub(clock::since(module.since));
                if left.is_zero() {
                    self.send_block(&mut module, Kw1281Block::ACK, &[])?;
                    module.turn = Turn::Module(Why::KeptAlive);
                } else {
                    clock::sleep(left.min(LISTEN));
                }
            }
        }
        self.module = Some(module);
        Ok(())
    }

    fn close(&mut self) {
        if let Some(mut module) = self.module.take() {
            if module.turn == Turn::Tester {
                // Nobody is left to tell if this fails.
                let _ = self.send_block(&mut module, Kw1281Block::END, &[]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ErrorKind;

    #[test]
    fn parity() {
        assert_eq!(with_parity(0x01), 0x01);
        assert_eq!(with_parity(0x17), 0x97);
        assert_eq!(with_parity(0x00), 0x80);
    }

    #[test]
    fn blocks() {
        assert!(Kw1281Block::new(0x7F, 0, &[0; 252]).is_ok());
        for bad in [
            Kw1281Block::new(0x80, 0, &[]),
            Kw1281Block::new(1, 0, &[0; 253]),
        ] {
            assert_eq!(bad.unwrap_err().kind(), ErrorKind::InvalidInput);
        }
    }
}
