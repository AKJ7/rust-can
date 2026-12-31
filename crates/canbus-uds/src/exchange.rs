//! [`Exchange`]: one request and its answer, without a transport or a clock.

use alloc::vec::Vec;
use core::time::Duration;

use crate::error::{Result, UdsError};
use crate::message::{SessionTiming, answers};
use crate::service::{Nrc, Service};

/// How long to wait for a control unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Timing {
    /// For an answer (P2): 1 s by default. Control units have 50 ms for it, but the way there
    /// and back takes time too.
    pub p2: Duration,
    /// For an answer after "response pending" (P2*): 5.5 s by default.
    pub p2_extended: Duration,
    /// For all of a request, however often the control unit says that it needs longer: 10
    /// minutes by default.
    pub total: Duration,
    /// For a refusal, if no positive response was asked for: 100 ms by default.
    pub refusal: Duration,
    /// Before a request is repeated, as the control unit was busy: 100 ms by default.
    pub busy_delay: Duration,
    /// How often it is repeated then: 10 times by default.
    pub busy_repeats: u32,
    /// What is added to the times that a control unit says it needs in a session: 500 ms by
    /// default.
    pub margin: Duration,
}

impl Default for Timing {
    fn default() -> Self {
        Self {
            p2: Duration::from_secs(1),
            p2_extended: Duration::from_millis(5500),
            total: Duration::from_secs(600),
            refusal: Duration::from_millis(100),
            busy_delay: Duration::from_millis(100),
            busy_repeats: 10,
            margin: Duration::from_millis(500),
        }
    }
}

impl Timing {
    /// With [`Timing::p2`].
    #[must_use]
    pub const fn with_p2(mut self, p2: Duration) -> Self {
        self.p2 = p2;
        self
    }

    /// With [`Timing::p2_extended`].
    #[must_use]
    pub const fn with_p2_extended(mut self, p2_extended: Duration) -> Self {
        self.p2_extended = p2_extended;
        self
    }

    /// With [`Timing::total`].
    #[must_use]
    pub const fn with_total(mut self, total: Duration) -> Self {
        self.total = total;
        self
    }

    /// With [`Timing::refusal`].
    #[must_use]
    pub const fn with_refusal(mut self, refusal: Duration) -> Self {
        self.refusal = refusal;
        self
    }

    /// With [`Timing::busy_delay`] and [`Timing::busy_repeats`].
    #[must_use]
    pub const fn with_busy(mut self, delay: Duration, repeats: u32) -> Self {
        self.busy_delay = delay;
        self.busy_repeats = repeats;
        self
    }

    /// With [`Timing::margin`].
    #[must_use]
    pub const fn with_margin(mut self, margin: Duration) -> Self {
        self.margin = margin;
        self
    }

    /// With the times that a control unit says it needs, if they are longer.
    #[must_use]
    pub fn in_session(mut self, session: SessionTiming) -> Self {
        self.p2 = self.p2.max(session.p2 + self.margin);
        self.p2_extended = self.p2_extended.max(session.p2_extended + self.margin);
        self
    }
}

/// What differs between UDS and the protocols like it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Rules {
    /// Whether a request asks for no positive response.
    pub(crate) silent: fn(&[u8]) -> bool,
    /// Whether a message answers a request.
    pub(crate) answers: fn(&[u8], &[u8]) -> bool,
    /// The error for a refusal, from the service and the code.
    pub(crate) refusal: fn(u8, u8) -> UdsError,
}

impl Rules {
    pub(crate) const UDS: Self = Self {
        silent: |request| match request {
            [service, sub, ..] => Service(*service).has_sub_function() && sub & 0x80 != 0,
            _ => false,
        },
        answers,
        refusal: |service, code| UdsError::Negative {
            service: Service(service),
            code: Nrc(code),
        },
    };
}

/// What to do next in an [`Exchange`].
#[derive(Debug)]
#[non_exhaustive]
pub enum Step {
    /// Send the request, then call [`Exchange::sent`].
    Send,
    /// Give received messages to [`Exchange::on_message`], and ask again at this time.
    Wait(Duration),
    /// It is over. `None` means that no answer was asked for, and none came.
    Done(Result<Option<Vec<u8>>>),
}

#[derive(Debug)]
enum State {
    /// To be sent at this time.
    Ready(Duration),
    Waiting(Duration),
    Done(Result<Option<Vec<u8>>>),
    Taken,
}

/// One request and its answer: the protocol of UDS, without a transport, a clock or threads.
///
/// [`Client`](crate::Client) does this for blocking programs. Others, such as async ones, send
/// what it says and give it what they receive. Time counts from any point that they choose.
///
/// ```
/// use core::time::Duration;
/// use canbus_uds::{Exchange, Step, Timing};
///
/// let ms = Duration::from_millis;
/// let mut exchange = Exchange::new(&[0x22, 0xF1, 0x90], Timing::default(), ms(0));
/// assert!(matches!(exchange.poll(ms(0)), Step::Send));
/// exchange.sent(ms(1));
/// // The control unit needs longer, and then answers.
/// exchange.on_message(&[0x7F, 0x22, 0x78], ms(40));
/// assert!(matches!(exchange.poll(ms(2000)), Step::Wait(_)));
/// exchange.on_message(&[0x62, 0xF1, 0x90, 0x31], ms(3000));
/// let Step::Done(Ok(Some(answer))) = exchange.poll(ms(3000)) else { panic!() };
/// assert_eq!(answer, [0x62, 0xF1, 0x90, 0x31]);
/// ```
#[derive(Debug)]
pub struct Exchange {
    rules: Rules,
    request: Vec<u8>,
    timing: Timing,
    /// Whether to end without an answer after a while.
    silent: bool,
    repeats: u32,
    /// When to give up in any case.
    end: Duration,
    state: State,
}

impl Exchange {
    /// Starts one with an encoded request.
    pub fn new(request: &[u8], timing: Timing, now: Duration) -> Self {
        Self::with_rules(Rules::UDS, request, timing, now)
    }

    pub(crate) fn with_rules(rules: Rules, request: &[u8], timing: Timing, now: Duration) -> Self {
        Self {
            rules,
            request: request.to_vec(),
            timing,
            silent: (rules.silent)(request),
            repeats: 0,
            end: now.saturating_add(timing.total),
            state: State::Ready(now),
        }
    }

    /// What to send.
    pub fn request(&self) -> &[u8] {
        &self.request
    }

    /// The request was sent.
    pub fn sent(&mut self, now: Duration) {
        let wait = if self.silent {
            self.timing.refusal
        } else {
            self.timing.p2
        };
        self.state = State::Waiting(self.limit(now, wait));
    }

    fn limit(&self, now: Duration, wait: Duration) -> Duration {
        now.saturating_add(wait).min(self.end)
    }

    /// Takes a received message. Returns whether it belongs to this request; others are
    /// late answers, or were sent without a request.
    pub fn on_message(&mut self, message: &[u8], now: Duration) -> bool {
        if !matches!(self.state, State::Waiting(_)) || !(self.rules.answers)(&self.request, message)
        {
            return false;
        }
        let refusal = match message {
            [0x7F, service, code, ..] => Some((*service, Nrc(*code))),
            _ => None,
        };
        self.state = match refusal {
            Some((_, Nrc::RESPONSE_PENDING)) => {
                // Now it has to answer, even if it was asked not to.
                self.silent = false;
                State::Waiting(self.limit(now, self.timing.p2_extended))
            }
            Some((_, Nrc::BUSY))
                if self.repeats < self.timing.busy_repeats
                    && now.saturating_add(self.timing.busy_delay) < self.end =>
            {
                self.repeats += 1;
                State::Ready(now.saturating_add(self.timing.busy_delay))
            }
            Some((service, code)) => State::Done(Err((self.rules.refusal)(service, code.0))),
            None => State::Done(Ok(Some(message.to_vec()))),
        };
        true
    }

    /// What to do now. After [`Step::Done`], there is nothing more, and another call returns
    /// [`UdsError::Invalid`].
    pub fn poll(&mut self, now: Duration) -> Step {
        match &self.state {
            State::Ready(at) if *at <= now => return Step::Send,
            State::Ready(at) => return Step::Wait(*at),
            State::Waiting(until) if now < *until => return Step::Wait(*until),
            State::Waiting(_) => {
                self.state = State::Taken;
                return Step::Done(if self.silent {
                    Ok(None)
                } else {
                    Err(UdsError::Timeout)
                });
            }
            State::Done(_) | State::Taken => {}
        }
        match core::mem::replace(&mut self.state, State::Taken) {
            State::Done(result) => Step::Done(result),
            _ => Step::Done(Err(UdsError::invalid("the request is already over"))),
        }
    }
}
