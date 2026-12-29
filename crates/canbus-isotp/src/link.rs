//! [`Link`]: the protocol, without a bus or a clock.

use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::mem;
use core::time::Duration;

use canbus_core::{DataFrame, FdFrame, Frame, Protocol, Result, frame};

use crate::pdu::{self, FlowStatus, Pdu};
use crate::{Address, Config, Format, IsoTpError};

/// What fills CAN FD frames to a valid length when no padding was asked for.
const DEFAULT_PADDING: u8 = 0xCC;

/// What happened on a [`Link`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Event {
    /// The last frame of the message was handed out by [`Link::poll_transmit`].
    Sent,
    /// Sending the message was given up.
    SendFailed(IsoTpError),
    /// A message was received.
    Received(Vec<u8>),
    /// Receiving a message was given up.
    ReceiveFailed(IsoTpError),
}

/// One connection's side of the protocol. It sends and receives at the same time, one
/// message each.
///
/// It does nothing by itself. Its user passes in received frames and the time, which
/// counts from any fixed moment, and in a loop:
///
/// 1. sends the frames that [`Link::poll_transmit`] returns, until there are none;
/// 2. handles what [`Link::poll_event`] returns, until there is nothing;
/// 3. waits for a frame, for [`Link::on_frame`], but only until [`Link::next_wakeup`], and
///    then calls [`Link::on_timeout`].
///
/// If frames can queue up before they reach the link, pass in all of them before calling
/// [`Link::on_timeout`], or it may miss that an answer came in time.
///
/// ```
/// use core::time::Duration;
/// use canbus_core::id;
/// use canbus_isotp::{Address, Config, Event, Link};
///
/// let (a, b) = (id::standard(0x7E0)?, id::standard(0x7E8)?);
/// let mut tester = Link::new(Address::normal(a, b), Config::default())?;
/// let mut ecu = Link::new(Address::normal(b, a), Config::default())?;
///
/// let now = Duration::ZERO;
/// tester.send(&[7; 20])?;
/// loop {
///     if let Some(frame) = tester.poll_transmit(now) {
///         ecu.on_frame(&frame, now);
///     } else if let Some(frame) = ecu.poll_transmit(now) {
///         tester.on_frame(&frame, now);
///     } else {
///         break;
///     }
/// }
/// assert_eq!(tester.poll_event(), Some(Event::Sent));
/// assert_eq!(ecu.poll_event(), Some(Event::Received(vec![7; 20])));
/// # Ok::<(), canbus_core::Error>(())
/// ```
#[derive(Debug)]
pub struct Link {
    address: Address,
    config: Config,
    tx: Tx,
    rx: Option<Reception>,
    /// A flow control frame to send.
    reply: Option<FlowStatus>,
    events: VecDeque<Event>,
}

/// The message being sent.
#[derive(Debug)]
struct Tx {
    state: TxState,
    message: Vec<u8>,
    position: usize,
    sequence: u8,
    separation_time: Duration,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TxState {
    Idle,
    /// The first or only frame is next.
    Start,
    AwaitFlowControl {
        deadline: Duration,
        waits: u32,
    },
    Consecutive {
        /// When the next frame may be sent.
        due: Duration,
        /// How many are left in the block, if it has an end.
        left: Option<u8>,
    },
}

/// The message being received.
#[derive(Debug)]
struct Reception {
    message: Vec<u8>,
    len: usize,
    /// The data length of its frames, except for the last.
    dl: usize,
    sequence: u8,
    /// How many frames are left in the block, if it has an end.
    left: Option<u8>,
    deadline: Duration,
}

impl Link {
    /// A connection with nothing to send yet.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`](canbus_core::ErrorKind::InvalidInput) if the
    /// configuration has a frame length that CAN FD doesn't, or a separation time that is
    /// too long.
    pub fn new(address: Address, config: Config) -> Result<Self> {
        config.check()?;
        Ok(Self {
            address,
            config,
            tx: Tx {
                state: TxState::Idle,
                message: Vec::new(),
                position: 0,
                sequence: 0,
                separation_time: Duration::ZERO,
            },
            rx: None,
            reply: None,
            events: VecDeque::new(),
        })
    }

    /// The addresses.
    pub fn address(&self) -> &Address {
        &self.address
    }

    /// The configuration.
    pub fn config(&self) -> &Config {
        &self.config
    }

    /// Starts sending a message. [`Event::Sent`] or [`Event::SendFailed`] follows.
    ///
    /// # Errors
    ///
    /// [`IsoTpError::Empty`], [`IsoTpError::TooLong`], or [`IsoTpError::Busy`] if the
    /// previous message is still being sent.
    pub fn send(&mut self, message: &[u8]) -> Result<(), IsoTpError> {
        if message.is_empty() {
            return Err(IsoTpError::Empty);
        }
        if u32::try_from(message.len()).is_err() {
            return Err(IsoTpError::TooLong);
        }
        if self.is_sending() {
            return Err(IsoTpError::Busy);
        }
        self.tx.message.clear();
        self.tx.message.extend(message);
        self.tx.position = 0;
        self.tx.sequence = 0;
        self.tx.state = TxState::Start;
        Ok(())
    }

    /// Whether a message is being sent.
    pub fn is_sending(&self) -> bool {
        self.tx.state != TxState::Idle
    }

    /// Whether a message is being received.
    pub fn is_receiving(&self) -> bool {
        self.rx.is_some()
    }

    /// Gives up the messages being sent and received, without an event. The other side
    /// notices when its time runs out.
    pub fn reset(&mut self) {
        self.tx.state = TxState::Idle;
        self.rx = None;
        self.reply = None;
    }

    /// The next thing that happened.
    pub fn poll_event(&mut self) -> Option<Event> {
        self.events.pop_front()
    }

    /// The next frame to send now, if there is one.
    pub fn poll_transmit(&mut self, now: Duration) -> Option<Frame> {
        // The other side is waiting for it, so it goes first.
        if let Some(status) = self.reply.take() {
            let mut data = self.header();
            pdu::flow_control(
                &mut data,
                status,
                self.config.block_size,
                self.config.separation_time,
            );
            return self.frame(data);
        }
        match self.tx.state {
            TxState::Start => {
                let mut data = self.header();
                let message = &self.tx.message;
                if message.len() <= pdu::single_frame_capacity(self.config.tx_dl(), data.len()) {
                    pdu::single_frame(&mut data, message);
                    self.finish_send(Event::Sent);
                } else {
                    // `send` checked that it fits.
                    let len = u32::try_from(message.len()).unwrap_or(u32::MAX);
                    pdu::first_frame_header(&mut data, len);
                    self.fill(&mut data);
                    self.tx.sequence = 1;
                    self.await_flow_control(now, 0);
                }
                self.frame(data)
            }
            TxState::Consecutive { due, left } if due <= now => {
                let mut data = self.header();
                data.push(0x20 | self.tx.sequence);
                self.fill(&mut data);
                self.tx.sequence = (self.tx.sequence + 1) & 0x0F;
                let left = left.map(|n| n - 1);
                if self.tx.position == self.tx.message.len() {
                    self.finish_send(Event::Sent);
                } else if left == Some(0) {
                    self.await_flow_control(now, 0);
                } else {
                    self.tx.state = TxState::Consecutive {
                        due: now + self.tx.separation_time,
                        left,
                    };
                }
                self.frame(data)
            }
            _ => None,
        }
    }

    /// Takes a received frame. Those that don't belong to this connection are ignored, as
    /// are invalid ones.
    pub fn on_frame(&mut self, frame: &Frame, now: Duration) {
        match frame {
            Frame::Data(_) => {}
            Frame::Fd(_) if self.config.protocol() >= Protocol::Fd => {}
            _ => return,
        }
        let Some(data) = self.address.strip(frame) else {
            return;
        };
        match Pdu::parse(data, self.address.prefix_len()) {
            Some(Pdu::Single(message)) => {
                self.interrupt_reception();
                self.events.push_back(Event::Received(message.to_vec()));
            }
            Some(Pdu::First { len, data }) => {
                self.interrupt_reception();
                self.start_reception(len, data, frame.len(), now);
            }
            Some(Pdu::Consecutive { sequence, data }) => {
                self.continue_reception(sequence, data, frame.len(), now);
            }
            Some(Pdu::FlowControl {
                status,
                block_size,
                separation_time,
            }) => self.on_flow_control(status, block_size, separation_time, now),
            None => {}
        }
    }

    /// When to call [`Link::poll_transmit`] and [`Link::on_timeout`] again, unless a frame
    /// comes first. `None` if only a frame or [`Link::send`] can change anything.
    pub fn next_wakeup(&self) -> Option<Duration> {
        if self.reply.is_some() {
            return Some(Duration::ZERO);
        }
        let tx = match self.tx.state {
            TxState::Idle => None,
            TxState::Start => Some(Duration::ZERO),
            TxState::AwaitFlowControl { deadline, .. } => Some(deadline),
            TxState::Consecutive { due, .. } => Some(due),
        };
        let rx = self.rx.as_ref().map(|rx| rx.deadline);
        [tx, rx].into_iter().flatten().min()
    }

    /// Gives up what the other side took too long for.
    pub fn on_timeout(&mut self, now: Duration) {
        if let TxState::AwaitFlowControl { deadline, .. } = self.tx.state {
            if deadline <= now {
                self.finish_send(Event::SendFailed(IsoTpError::FlowControlTimeout));
            }
        }
        if self.rx.as_ref().is_some_and(|rx| rx.deadline <= now) {
            self.fail_reception(IsoTpError::ConsecutiveFrameTimeout);
        }
    }

    fn await_flow_control(&mut self, now: Duration, waits: u32) {
        self.tx.state = TxState::AwaitFlowControl {
            deadline: now.saturating_add(self.config.flow_control_timeout),
            waits,
        };
    }

    fn finish_send(&mut self, event: Event) {
        self.tx.state = TxState::Idle;
        self.events.push_back(event);
    }

    fn on_flow_control(
        &mut self,
        status: FlowStatus,
        block_size: u8,
        separation_time: Duration,
        now: Duration,
    ) {
        let TxState::AwaitFlowControl { waits, .. } = self.tx.state else {
            return;
        };
        let error = match status {
            FlowStatus::Continue => {
                self.tx.separation_time = separation_time;
                self.tx.state = TxState::Consecutive {
                    due: now,
                    left: (block_size > 0).then_some(block_size),
                };
                return;
            }
            FlowStatus::Wait if waits < self.config.max_waits => {
                self.await_flow_control(now, waits + 1);
                return;
            }
            FlowStatus::Wait => IsoTpError::TooManyWaits,
            FlowStatus::Overflow => IsoTpError::Overflow,
            FlowStatus::Unknown(status) => IsoTpError::InvalidFlowStatus(status),
        };
        self.finish_send(Event::SendFailed(error));
    }

    fn start_reception(&mut self, len: usize, data: &[u8], dl: usize, now: Duration) {
        if len > self.config.max_receive_len {
            self.reply = Some(FlowStatus::Overflow);
            return;
        }
        // It grows as data comes, so that a first frame alone can't take much memory.
        self.rx = Some(Reception {
            message: data.to_vec(),
            len,
            dl,
            sequence: 1,
            left: None,
            deadline: Duration::ZERO,
        });
        self.permit_block(now);
    }

    fn continue_reception(&mut self, sequence: u8, data: &[u8], dl: usize, now: Duration) {
        let Some(rx) = &mut self.rx else {
            return;
        };
        let wanted = (rx.len - rx.message.len()).min(rx.dl - self.address.prefix_len() - 1);
        if dl > rx.dl || data.len() < wanted {
            return;
        }
        if sequence != rx.sequence {
            let expected = rx.sequence;
            self.fail_reception(IsoTpError::WrongSequenceNumber {
                expected,
                received: sequence,
            });
            return;
        }
        rx.message.extend(&data[..wanted]);
        rx.sequence = (rx.sequence + 1) & 0x0F;
        rx.left = rx.left.map(|n| n - 1);
        if rx.message.len() == rx.len {
            let message = mem::take(&mut rx.message);
            self.rx = None;
            self.events.push_back(Event::Received(message));
        } else if rx.left == Some(0) {
            self.permit_block(now);
        } else {
            rx.deadline = now.saturating_add(self.config.consecutive_frame_timeout);
        }
    }

    /// Tells the other side to go on.
    fn permit_block(&mut self, now: Duration) {
        if let Some(rx) = &mut self.rx {
            let block_size = self.config.block_size;
            rx.left = (block_size > 0).then_some(block_size);
            rx.deadline = now.saturating_add(self.config.consecutive_frame_timeout);
            self.reply = Some(FlowStatus::Continue);
        }
    }

    fn interrupt_reception(&mut self) {
        if self.rx.is_some() {
            self.fail_reception(IsoTpError::Interrupted);
        }
    }

    fn fail_reception(&mut self, error: IsoTpError) {
        self.rx = None;
        self.reply = None;
        self.events.push_back(Event::ReceiveFailed(error));
    }

    /// The start of a frame's data: the address, if it has one there.
    fn header(&self) -> Vec<u8> {
        let mut data = Vec::with_capacity(self.config.tx_dl());
        data.extend(self.address.tx_prefix());
        data
    }

    /// Fills a frame with the next part of the message.
    fn fill(&mut self, data: &mut Vec<u8>) {
        let rest = &self.tx.message[self.tx.position..];
        let part = &rest[..rest.len().min(self.config.tx_dl() - data.len())];
        data.extend(part);
        self.tx.position += part.len();
    }

    /// Always `Some`: the data is never longer than the format allows.
    fn frame(&self, mut data: Vec<u8>) -> Option<Frame> {
        let id = self.address.tx();
        if self.config.padding.is_some() && data.len() < 8 {
            data.resize(8, self.config.padding.unwrap_or(DEFAULT_PADDING));
        }
        match self.config.format {
            Format::Classic => DataFrame::new(id, &data).ok().map(Into::into),
            Format::Fd { brs, .. } => {
                let len = frame::fd_padded_len(data.len())?;
                data.resize(len, self.config.padding.unwrap_or(DEFAULT_PADDING));
                let frame = FdFrame::new(id, &data).ok()?;
                Some(frame.with_brs(brs).into())
            }
        }
    }
}
