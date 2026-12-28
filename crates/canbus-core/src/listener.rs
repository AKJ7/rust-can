//! [`Listener`]: what a notifier (`canbus::Notifier`) calls for every received message.

use crate::bus::BusInfo;
use crate::error::{Error, Result};
use crate::message::Message;

/// The bus that a message or error came from.
#[derive(Debug, Clone, Copy)]
#[non_exhaustive]
pub struct Source<'a> {
    /// Its position among the notifier's buses.
    pub index: usize,
    /// What it is.
    pub info: &'a BusInfo,
}

impl<'a> Source<'a> {
    /// The bus at a position.
    pub const fn new(index: usize, info: &'a BusInfo) -> Self {
        Self { index, info }
    }
}

/// Something that consumes messages: a logger, a decoder, a display.
///
/// Closures that take a `&Message` are listeners too.
pub trait Listener: Send {
    /// Called for every message.
    fn on_message(&mut self, msg: &Message);

    /// Called for every message, with the bus it came from. Calls
    /// [`Listener::on_message`] unless implemented.
    fn on_message_from(&mut self, source: Source<'_>, msg: &Message) {
        let _ = source;
        self.on_message(msg);
    }

    /// Called when receiving fails, and when this listener was too slow and missed
    /// messages. Does nothing unless implemented.
    fn on_error(&mut self, error: &Error) {
        let _ = error;
    }

    /// Called when receiving from a bus fails. Calls [`Listener::on_error`] unless
    /// implemented.
    fn on_error_from(&mut self, source: Source<'_>, error: &Error) {
        let _ = source;
        self.on_error(error);
    }

    /// Called once, after the last message.
    ///
    /// # Errors
    ///
    /// Whatever went wrong with finishing, or earlier without a way to tell, such as a
    /// log file that could not be written.
    fn stop(&mut self) -> Result<()> {
        Ok(())
    }
}

impl<F: FnMut(&Message) + Send> Listener for F {
    fn on_message(&mut self, msg: &Message) {
        self(msg);
    }
}
