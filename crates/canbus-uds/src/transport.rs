//! [`Transport`]: what carries the messages.

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::time::Duration;

use canbus_core::Bus;
use canbus_isotp::IsoTp;

use crate::error::Result;

/// Carries messages to a control unit and back, such as [`IsoTp`] or a
/// [`Connection`](crate::Connection).
pub trait Transport {
    /// Sends a message.
    ///
    /// # Errors
    ///
    /// If it can't be sent.
    fn send(&mut self, message: &[u8]) -> Result<()>;

    /// Receives the next message, waiting at most `timeout`, or forever with `None`.
    /// `Ok(None)` means that the timeout ran out.
    ///
    /// # Errors
    ///
    /// If receiving fails, or a message is incomplete.
    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>>;
}

impl<B: Bus> Transport for IsoTp<B> {
    fn send(&mut self, message: &[u8]) -> Result<()> {
        Ok(Self::send(self, message)?)
    }

    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        Ok(Self::recv(self, timeout)?)
    }
}

impl<T: Transport + ?Sized> Transport for Box<T> {
    fn send(&mut self, message: &[u8]) -> Result<()> {
        (**self).send(message)
    }

    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        (**self).recv(timeout)
    }
}
