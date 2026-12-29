//! `SecuredDataTransmission` (`0x84`): requests and responses that are signed or encrypted.
//!
//! The layout is that of ISO 14229-1:2020. The older one is a single record that only the
//! manufacturer understands.

use alloc::vec::Vec;

use crate::codec::Reader;
use crate::error::{Result, UdsError};
#[cfg(feature = "std")]
use crate::transport::Transport;

bitflags::bitflags! {
    /// How a [`SecuredMessage`] is protected.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    pub struct Protection: u16 {
        /// It is a request, not a response.
        const REQUEST = 0x0001;
        /// The key was agreed on before.
        const PRE_ESTABLISHED_KEY = 0x0008;
        /// The message inside is encrypted.
        const ENCRYPTED = 0x0010;
        /// There is a signature.
        const SIGNED = 0x0020;
        /// The response has to be signed too.
        const SIGN_RESPONSE = 0x0040;
    }
}

/// A protected message, with another one inside.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[allow(clippy::exhaustive_structs)] // all that the message has
pub struct SecuredMessage {
    /// How it is protected.
    pub protection: Protection,
    /// How it was signed or encrypted. The manufacturer says what a number means.
    pub algorithm: u8,
    /// Counts up, so that an old message can't be sent again.
    pub counter: u16,
    /// The message inside, encrypted if [`Protection::ENCRYPTED`] says so.
    pub message: Vec<u8>,
    /// The signature, or nothing.
    pub signature: Vec<u8>,
}

impl SecuredMessage {
    pub(crate) fn put(&self, to: &mut Vec<u8>) -> Result<()> {
        if self.message.is_empty() {
            return Err(UdsError::invalid("there is no message to protect"));
        }
        if self.signature.is_empty() == self.protection.contains(Protection::SIGNED) {
            return Err(UdsError::invalid(
                "a signed message, and only that, has a signature",
            ));
        }
        let length = u16::try_from(self.signature.len())
            .map_err(|_| UdsError::invalid("the signature is longer than 65535 bytes"))?;
        to.extend(self.protection.bits().to_be_bytes());
        to.push(self.algorithm);
        to.extend(length.to_be_bytes());
        to.extend(self.counter.to_be_bytes());
        to.extend_from_slice(&self.message);
        to.extend_from_slice(&self.signature);
        Ok(())
    }

    pub(crate) fn read(r: &mut Reader<'_>) -> Result<Self> {
        let protection = r.u16("protection")?;
        let protection = Protection::from_bits(protection).ok_or_else(|| {
            UdsError::malformed("the secured data has flags that don't exist, or another layout")
        })?;
        let algorithm = r.u8("algorithm")?;
        let length = usize::from(r.u16("length of the signature")?);
        let counter = r.u16("counter")?;
        let mut message = r.rest();
        if message.len() <= length || protection.contains(Protection::SIGNED) != (length > 0) {
            return Err(UdsError::malformed("the length of the signature is wrong"));
        }
        let signature = message.split_off(message.len() - length);
        Ok(Self {
            protection,
            algorithm,
            counter,
            message,
            signature,
        })
    }
}

/// Protects messages and checks those of the other side. The manufacturer says how, so programs
/// have to bring this. A client sets [`Protection::REQUEST`], and a server doesn't.
pub trait Protect {
    /// Wraps a message to send.
    ///
    /// # Errors
    ///
    /// Any, if that fails. The message isn't sent then.
    fn protect(&mut self, message: &[u8]) -> Result<SecuredMessage>;

    /// Checks a received message and returns what is inside.
    ///
    /// # Errors
    ///
    /// Any, if it can't be trusted.
    fn unprotect(&mut self, message: &SecuredMessage) -> Result<Vec<u8>>;
}

/// A [`Transport`] whose messages are protected, for a [`Client`](crate::Client) that need not
/// know about it.
#[cfg(feature = "std")]
#[derive(Debug)]
pub struct Secured<T, P> {
    transport: T,
    protect: P,
}

#[cfg(feature = "std")]
impl<T: Transport, P: Protect> Secured<T, P> {
    /// Protects what goes through a transport.
    pub const fn new(transport: T, protect: P) -> Self {
        Self { transport, protect }
    }
}

#[cfg(feature = "std")]
impl<T: Transport, P: Protect> Transport for Secured<T, P> {
    fn send(&mut self, message: &[u8]) -> Result<()> {
        let message = self.protect.protect(message)?;
        self.transport
            .send(&crate::Request::Secured(message).encode()?)
    }

    fn recv(&mut self, timeout: Option<core::time::Duration>) -> Result<Option<Vec<u8>>> {
        let Some(message) = self.transport.recv(timeout)? else {
            return Ok(None);
        };
        match crate::Response::decode(&message) {
            Ok(crate::Response::Secured(message)) => self.protect.unprotect(&message).map(Some),
            // Such as that the protected request was refused, which can't be protected.
            _ if message.first() == Some(&0x7F) => Ok(Some(message)),
            _ => Err(UdsError::malformed("the response is not protected")),
        }
    }
}
