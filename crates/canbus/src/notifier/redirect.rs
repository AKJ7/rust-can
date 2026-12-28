//! [`Redirect`]: a listener that sends messages on another bus.

use std::fmt;
use std::sync::Arc;
use std::time::Duration;

use crate::{Bus, Direction, Error, ErrorKind, Frame, Listener, Message, Result};

/// How long to wait for room in the transmit queue.
const SEND_TIMEOUT: Duration = Duration::from_secs(1);

/// Sends every message to another bus, as a gateway does.
///
/// Error frames can't be sent and are left out. So are the receiving bus's own messages
/// ([`Direction::Tx`]), or two gateways in opposite directions would pass the same frame
/// back and forth forever.
///
/// Messages that can't be sent, such as CAN FD frames to a classic bus, are counted and
/// logged, and stopping the notifier returns an error if there were any.
pub struct Redirect {
    bus: Arc<dyn Bus>,
    sent: u64,
    failed: u64,
    /// Whether the last message found no room, so that the next need not wait again.
    stuck: bool,
    first_error: Option<Error>,
}

impl fmt::Debug for Redirect {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Redirect")
            .field("to", self.bus.info())
            .field("sent", &self.sent)
            .field("failed", &self.failed)
            .finish_non_exhaustive()
    }
}

impl Redirect {
    /// Sends to the given bus.
    pub fn to(bus: impl Into<Arc<dyn Bus>>) -> Self {
        Self {
            bus: bus.into(),
            sent: 0,
            failed: 0,
            stuck: false,
            first_error: None,
        }
    }
}

impl Listener for Redirect {
    fn on_message(&mut self, msg: &Message) {
        if msg.direction == Direction::Tx || matches!(msg.frame, Frame::Error(_)) {
            return;
        }
        let timeout = if self.stuck {
            Duration::ZERO
        } else {
            SEND_TIMEOUT
        };
        match self.bus.send(&msg.frame, Some(timeout)) {
            Ok(()) => {
                self.sent += 1;
                self.stuck = false;
            }
            Err(e) => {
                self.failed += 1;
                self.stuck = e.kind() == ErrorKind::Timeout;
                if self.first_error.is_none() {
                    let info = self.bus.info();
                    log::warn!("redirecting to {} {}: {e}", info.interface, info.channel);
                    self.first_error = Some(e);
                }
            }
        }
    }

    fn stop(&mut self) -> Result<()> {
        let Some(error) = self.first_error.take() else {
            return Ok(());
        };
        Err(Error::new(
            error.kind(),
            format!(
                "{} of {} messages could not be redirected to {}; the first: {error}",
                self.failed,
                self.failed + self.sent,
                self.bus.info().channel,
            ),
        )
        .with_source(error))
    }
}
