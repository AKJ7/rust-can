//! [`Channel`]: the protocol without a bus or a clock.

use alloc::collections::VecDeque;
use alloc::vec;
use alloc::vec::Vec;
use core::time::Duration;

use canbus_core::{DataFrame, Frame, Id, IdExt as _, StandardId};

use super::packet::{self, Assembler, LAST, MORE, Outcome, Packet, READY};
use super::{ACCEPTED, Config, REFUSED, SETUP, SETUP_ID, Tp20Error, decode_time, encode_time};

/// How many tests in a row may have no answer.
const MAX_TESTS: u8 = 3;
/// In a packet, after its first byte.
const PACKET: usize = 7;
/// Of received messages that nobody took.
const MAX_EVENTS: usize = 1024;

/// Something that happened to a [`Channel`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Event {
    /// It is open.
    Open,
    /// The message was sent and confirmed.
    Sent,
    /// The message couldn't be sent.
    SendFailed(Tp20Error),
    /// A message arrived.
    Received(Vec<u8>),
    /// A message arrived incompletely.
    ReceiveFailed(Tp20Error),
    /// The channel is closed, or couldn't be opened. `None` if [`Channel::close`] did it.
    Closed(Option<Tp20Error>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// A simulated module that nobody has asked yet.
    Listening,
    /// Asked for a channel, until this time.
    Opening(Option<Duration>),
    /// Asked for the parameters, until this time.
    Agreeing(Option<Duration>),
    Open,
    Closed,
}

#[derive(Debug)]
struct Sending {
    /// With its length at the start.
    data: Vec<u8>,
    position: usize,
    /// Packets since the last confirmation.
    unconfirmed: u8,
    /// Not before this.
    next: Duration,
    /// Until when to wait for a confirmation.
    waiting: Option<Duration>,
}

/// A channel of TP 2.0, without a bus, a clock or threads.
///
/// Send what [`Channel::poll_transmit`] returns, give received frames to
/// [`Channel::on_frame`], and call [`Channel::on_timeout`] at the time that
/// [`Channel::next_wakeup`] says. Time counts from any point that you choose.
/// [`Tp20`](super::Tp20) does this for blocking programs.
#[derive(Debug)]
pub struct Channel {
    config: Config,
    /// The module's address.
    module: u8,
    state: State,
    transmit_id: u16,
    receive_id: u16,
    /// What the other side asks for.
    peer_block_size: u8,
    peer_t3: Duration,
    sending: Option<Sending>,
    /// The number of the next packet.
    next_sent: u8,
    receiving: Assembler,
    /// Frames that come before data.
    control: VecDeque<(u16, Vec<u8>)>,
    events: VecDeque<Event>,
    /// When something was last sent or received.
    active: Duration,
    /// Tests without an answer.
    tests: u8,
}

impl Channel {
    /// Asks a module for a channel.
    ///
    /// # Errors
    ///
    /// [`Tp20Error::Config`] if the configuration is invalid.
    pub fn open(module: u8, config: Config) -> Result<Self, Tp20Error> {
        let mut this = Self::new(module, config)?;
        let [high, low] = this.config.receive_id.to_be_bytes();
        // The module may choose where it listens (`00 10`), and is told where to send.
        let setup = vec![
            module,
            SETUP,
            0x00,
            0x10,
            low,
            high,
            this.config.application,
        ];
        this.control.push_back((SETUP_ID, setup));
        this.state = State::Opening(None);
        Ok(this)
    }

    /// Is a simulated module, which waits until a tester asks for a channel. It then listens on
    /// `receive_id`, and sends on the identifier that the tester asks for.
    ///
    /// # Errors
    ///
    /// Those of [`Channel::open`].
    pub fn module(module: u8, receive_id: u16, config: Config) -> Result<Self, Tp20Error> {
        let mut this = Self::new(module, config.with_receive_id(receive_id))?;
        this.receive_id = receive_id;
        Ok(this)
    }

    fn new(module: u8, config: Config) -> Result<Self, Tp20Error> {
        if config.receive_id > 0x7FF || config.block_size == 0 {
            return Err(Tp20Error::Config);
        }
        Ok(Self {
            peer_block_size: config.block_size,
            config,
            module,
            state: State::Listening,
            transmit_id: 0,
            receive_id: 0,
            peer_t3: Duration::ZERO,
            sending: None,
            next_sent: 0,
            receiving: Assembler::default(),
            control: VecDeque::new(),
            events: VecDeque::new(),
            active: Duration::ZERO,
            tests: 0,
        })
    }

    /// Whether messages can be sent.
    pub fn is_open(&self) -> bool {
        self.state == State::Open
    }

    /// The settings.
    pub fn config(&self) -> &Config {
        &self.config
    }

    /// The identifiers that frames for this side have now.
    pub fn receive_ids(&self) -> Vec<u16> {
        match self.state {
            State::Listening => vec![SETUP_ID],
            State::Opening(_) => vec![SETUP_ID + u16::from(self.module)],
            _ => vec![self.receive_id],
        }
    }

    /// Sends a message. [`Event::Sent`] or [`Event::SendFailed`] says when it is over.
    ///
    /// # Errors
    ///
    /// - [`Tp20Error::Length`] if it is empty or too long.
    /// - [`Tp20Error::Busy`] if another one is being sent.
    /// - [`Tp20Error::Disconnected`] if the channel isn't open.
    pub fn send(&mut self, message: &[u8]) -> Result<(), Tp20Error> {
        if self.state != State::Open {
            return Err(Tp20Error::Disconnected);
        }
        if self.sending.is_some() {
            return Err(Tp20Error::Busy);
        }
        let len = u16::try_from(message.len()).ok().filter(|len| *len > 0);
        let len = len.ok_or(Tp20Error::Length(message.len()))?;
        self.sending = Some(Sending {
            data: [&len.to_be_bytes(), message].concat(),
            position: 0,
            unconfirmed: 0,
            next: Duration::ZERO,
            waiting: None,
        });
        Ok(())
    }

    /// Closes the channel. What [`Channel::poll_transmit`] returns afterwards tells the other
    /// side.
    pub fn close(&mut self) {
        if matches!(self.state, State::Open | State::Agreeing(_)) {
            self.control
                .push_back((self.transmit_id, vec![packet::disconnect()]));
        }
        if self.state != State::Closed {
            self.end(None);
        }
    }

    fn end(&mut self, why: Option<Tp20Error>) {
        self.state = State::Closed;
        self.receiving.interrupt();
        if self.sending.take().is_some() {
            let why = why.unwrap_or(Tp20Error::Disconnected);
            self.events.push_back(Event::SendFailed(why));
        }
        self.events.push_back(Event::Closed(why));
    }

    /// The next thing that happened.
    pub fn poll_event(&mut self) -> Option<Event> {
        self.events.pop_front()
    }

    /// The next frame to send, if it is time for one.
    pub fn poll_transmit(&mut self, now: Duration) -> Option<Frame> {
        if let Some((id, data)) = self.control.pop_front() {
            self.active = now;
            let until = now.saturating_add(self.config.timeout);
            match &mut self.state {
                State::Opening(time) | State::Agreeing(time) => *time = Some(until),
                _ => {}
            }
            return frame(id, &data);
        }
        let block_size = match self.peer_block_size {
            0 => self.config.block_size,
            size => size.min(self.config.block_size),
        };
        let sending = self.sending.as_mut()?;
        if sending.waiting.is_some() || now < sending.next {
            return None;
        }
        let rest = &sending.data[sending.position..];
        let (packet, rest) = rest.split_at(rest.len().min(PACKET));
        sending.position += packet.len();
        sending.unconfirmed += 1;
        let last = if rest.is_empty() { LAST } else { 0 };
        let confirm = last != 0 || sending.unconfirmed >= block_size;
        let kind = last | if confirm { 0 } else { MORE };
        let data = [&[kind << 4 | self.next_sent], packet].concat();
        self.next_sent = (self.next_sent + 1) & 0x0F;
        sending.next = now.saturating_add(self.config.t3.max(self.peer_t3));
        if confirm {
            sending.unconfirmed = 0;
            sending.waiting = Some(now.saturating_add(self.config.timeout));
        }
        self.active = now;
        frame(self.transmit_id, &data)
    }

    /// Takes a received frame. Others than for this channel are ignored.
    pub fn on_frame(&mut self, frame: &Frame, now: Duration) {
        let (Frame::Data(frame), Some(Id::Standard(_))) = (frame, frame.id()) else {
            return;
        };
        let (id, data) = (frame.id().as_raw(), frame.data());
        match self.state {
            State::Listening if id == u32::from(SETUP_ID) => self.on_request(data, now),
            State::Opening(_) if id == u32::from(SETUP_ID + u16::from(self.module)) => {
                self.on_setup(data, now);
            }
            State::Agreeing(_) | State::Open if id == u32::from(self.receive_id) => {
                self.active = now;
                self.tests = 0;
                self.on_channel(data, now);
            }
            _ => {}
        }
    }

    /// A tester asks a simulated module.
    fn on_request(&mut self, data: &[u8], now: Duration) {
        let &[module, SETUP, _, _, low, high, application, ..] = data else {
            return;
        };
        if module != self.module || high > 7 {
            return;
        }
        self.transmit_id = u16::from_be_bytes([high, low]);
        self.active = now;
        let answer_id = SETUP_ID + u16::from(module);
        let [listen_high, listen_low] = self.receive_id.to_be_bytes();
        let answer = vec![0, ACCEPTED, low, high, listen_low, listen_high, application];
        self.control.push_back((answer_id, answer));
        self.state = State::Open;
        self.events.push_back(Event::Open);
    }

    fn on_setup(&mut self, data: &[u8], now: Duration) {
        let &[_, code, low, high, transmit_low, transmit_high, ..] = data else {
            return;
        };
        if REFUSED.contains(&code) {
            return self.end(Some(Tp20Error::Refused(code)));
        }
        if code != ACCEPTED {
            return;
        }
        // Their upper half says whether they are valid.
        if high > 7 || transmit_high > 7 {
            return self.end(Some(Tp20Error::NoIdentifiers));
        }
        self.receive_id = u16::from_be_bytes([high, low]);
        self.transmit_id = u16::from_be_bytes([transmit_high, transmit_low]);
        self.active = now;
        self.state = State::Agreeing(None);
        self.push_parameters(false);
    }

    fn push_parameters(&mut self, is_answer: bool) {
        let Config {
            block_size, t1, t3, ..
        } = self.config;
        // T2 and T4 are not used.
        let data = vec![
            packet::parameters(is_answer),
            block_size,
            encode_time(t1),
            0xFF,
            encode_time(t3),
            0xFF,
        ];
        self.push_control(data);
    }

    fn push_control(&mut self, data: Vec<u8>) {
        // However much the other side asks for, no more than this waits.
        if self.control.len() < 64 {
            self.control.push_back((self.transmit_id, data));
        }
    }

    fn on_channel(&mut self, data: &[u8], now: Duration) {
        match Packet::parse(data) {
            Some(Packet::Parameters { is_answer, values }) => {
                if let Some((block_size, t3)) = values {
                    self.peer_block_size = block_size;
                    self.peer_t3 = decode_time(t3);
                }
                if !is_answer {
                    self.push_parameters(true);
                } else if matches!(self.state, State::Agreeing(_)) {
                    self.state = State::Open;
                    self.events.push_back(Event::Open);
                }
            }
            Some(Packet::Test) => self.push_parameters(true),
            // What was sent since the last confirmation is void.
            Some(Packet::Break) => self.receiving.interrupt(),
            Some(Packet::Disconnect) => {
                self.push_control(vec![packet::disconnect()]);
                self.end(Some(Tp20Error::Disconnected));
            }
            Some(Packet::Confirmation { ready, number }) => {
                self.on_confirmation(ready, number, now);
            }
            Some(Packet::Data {
                number,
                last,
                confirm,
                data,
            }) => {
                let outcome = self.receiving.packet(number, last, data);
                if confirm {
                    self.confirm();
                }
                match outcome {
                    Outcome::Complete(message) => self.push_received(Event::Received(message)),
                    Outcome::Lost => {
                        self.push_received(Event::ReceiveFailed(Tp20Error::PacketLost));
                    }
                    Outcome::Part | Outcome::Repeated => {}
                }
            }
            None => {}
        }
    }

    fn on_confirmation(&mut self, ready: bool, number: u8, now: Duration) {
        let Some(sending) = &mut self.sending else {
            return;
        };
        // Others are late ones, for a message that was given up.
        if sending.waiting.is_none() || number != self.next_sent {
            return;
        }
        if !ready {
            // It has the packet, but needs more time.
            sending.waiting = Some(now.saturating_add(self.config.timeout));
            return;
        }
        sending.waiting = None;
        if sending.position == sending.data.len() {
            self.sending = None;
            self.events.push_back(Event::Sent);
        }
    }

    fn push_received(&mut self, event: Event) {
        if self.events.len() < MAX_EVENTS {
            self.events.push_back(event);
        }
    }

    fn confirm(&mut self) {
        if let Some(next) = self.receiving.next() {
            self.push_control(vec![READY << 4 | next]);
        }
    }

    /// When to call [`Channel::on_timeout`] and [`Channel::poll_transmit`] again, if nothing
    /// happens before.
    pub fn next_wakeup(&self) -> Option<Duration> {
        if !self.control.is_empty() {
            return Some(Duration::ZERO);
        }
        match self.state {
            State::Opening(until) | State::Agreeing(until) => until,
            State::Open => {
                let sending = self.sending.as_ref().map(|s| s.waiting.unwrap_or(s.next));
                sending.or_else(|| self.next_test())
            }
            State::Listening | State::Closed => None,
        }
    }

    fn next_test(&self) -> Option<Duration> {
        let after = self.config.keep_alive;
        (!after.is_zero()).then(|| self.active.saturating_add(after))
    }

    /// Gives up what took too long, and tests the channel after silence.
    pub fn on_timeout(&mut self, now: Duration) {
        match self.state {
            State::Opening(Some(until)) if until <= now => {
                self.end(Some(Tp20Error::NoAnswer(self.module)));
            }
            State::Agreeing(Some(until)) if until <= now => {
                self.push_control(vec![packet::disconnect()]);
                self.end(Some(Tp20Error::Lost));
            }
            State::Open => {
                if let Some(sending) = &self.sending {
                    if sending.waiting.is_some_and(|until| until <= now) {
                        self.sending = None;
                        self.events
                            .push_back(Event::SendFailed(Tp20Error::NotConfirmed));
                    }
                } else if self.next_test().is_some_and(|time| time <= now)
                    && self.control.is_empty()
                {
                    if self.tests == MAX_TESTS {
                        return self.end(Some(Tp20Error::Lost));
                    }
                    self.tests += 1;
                    // Until it is sent, there is no reason for another one.
                    self.active = now;
                    self.push_control(vec![packet::test()]);
                }
            }
            _ => {}
        }
    }
}

fn frame(id: u16, data: &[u8]) -> Option<Frame> {
    let id = StandardId::new(id)?;
    DataFrame::new(id, data).ok().map(Into::into)
}
