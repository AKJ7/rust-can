//! [`Flash`]: the usual way to program a control unit.

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::fmt;

use crate::client::Client;
use crate::error::{Result, UdsError};
use crate::image::Image;
use crate::memory::MemoryArea;
use crate::service::{Reset, Session};
use crate::transport::Transport;

/// Makes the key for a seed.
type Key = Box<dyn FnMut(&[u8]) -> Result<Vec<u8>> + Send>;

/// Programs a control unit: changes to the programming session, unlocks it, erases and writes
/// each segment, checks it, and restarts it.
///
/// Manufacturers differ, so each step can be changed or left out. If yours needs others, call
/// the methods of [`Client`] in your own order.
///
/// **This can make a control unit useless.** An interrupted one often has only its boot loader
/// left. Nothing is repeated by itself, but [`Flash::run`] can be called again and starts over.
///
/// ```no_run
/// # fn example<T: canbus_uds::Transport + Send + 'static>(client: canbus_uds::Client<T>) -> canbus_uds::Result<()> {
/// use std::time::Duration;
/// use canbus_uds::{Flash, Image};
///
/// let file = std::fs::read_to_string("firmware.hex").unwrap();
/// let image = Image::parse(&file)?;
/// client.keep_alive(Duration::from_secs(2))?;
/// Flash::new()
///     .with_security(0x11, |seed| Ok(seed.iter().map(|byte| !byte).collect()))
///     .with_check(0xFF01)
///     .run(&client, &image, |progress| println!("{progress}"))?;
/// # Ok(())
/// # }
/// ```
#[must_use]
pub struct Flash {
    session: Option<Session>,
    security: Option<(u8, Key)>,
    erase: Option<u16>,
    check: Option<u16>,
    reset: Option<Reset>,
    format: u8,
    lengths: (u8, u8),
    retries: u32,
}

impl fmt::Debug for Flash {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Flash")
            .field("session", &self.session)
            .field("security", &self.security.as_ref().map(|(level, _)| level))
            .field("erase", &self.erase)
            .field("check", &self.check)
            .field("reset", &self.reset)
            .field("format", &self.format)
            .finish_non_exhaustive()
    }
}

impl Default for Flash {
    fn default() -> Self {
        Self::new()
    }
}

/// What [`Flash::run`] is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum FlashStep {
    /// Changing the session.
    Session,
    /// Unlocking the control unit.
    Unlock,
    /// Erasing the segment with this address.
    Erase(u64),
    /// Writing the segment with this address.
    Write(u64),
    /// Running the routine that checks.
    Check,
    /// Restarting.
    Reset,
}

/// How far [`Flash::run`] is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct FlashProgress {
    /// What it is doing.
    pub step: FlashStep,
    /// How many bytes of the image were written.
    pub done: u64,
    /// How many there are.
    pub total: u64,
}

impl fmt::Display for FlashProgress {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.step {
            FlashStep::Session => f.write_str("changing the session"),
            FlashStep::Unlock => f.write_str("unlocking"),
            FlashStep::Erase(address) => write!(f, "erasing {address:#010X}"),
            FlashStep::Write(address) => {
                write!(
                    f,
                    "writing {address:#010X}: {} of {} bytes",
                    self.done, self.total
                )
            }
            FlashStep::Check => f.write_str("checking"),
            FlashStep::Reset => f.write_str("restarting"),
        }
    }
}

impl Flash {
    /// The usual steps: the programming session, erasing with the routine `0xFF00`, writing,
    /// and a hard reset. Without unlocking and checking.
    pub fn new() -> Self {
        Self {
            session: Some(Session::PROGRAMMING),
            security: None,
            erase: Some(0xFF00),
            check: None,
            reset: Some(Reset::HARD),
            format: 0,
            lengths: (4, 4),
            retries: 0,
        }
    }

    /// With another session, or without changing it.
    pub fn with_session(mut self, session: impl Into<Option<Session>>) -> Self {
        self.session = session.into();
        self
    }

    /// Unlocks this level. `key` makes the key of the seed.
    pub fn with_security(
        mut self,
        level: u8,
        key: impl FnMut(&[u8]) -> Result<Vec<u8>> + Send + 'static,
    ) -> Self {
        self.security = Some((level, Box::new(key)));
        self
    }

    /// With another routine that erases, or without. Its parameters are the address and size
    /// of a segment, as in a download.
    pub fn with_erase(mut self, routine: impl Into<Option<u16>>) -> Self {
        self.erase = routine.into();
        self
    }

    /// Runs a routine without parameters after writing, such as `0xFF01`. It fails if the
    /// control unit refuses it; what else it says is returned by [`Flash::run`].
    pub fn with_check(mut self, routine: impl Into<Option<u16>>) -> Self {
        self.check = routine.into();
        self
    }

    /// With another reset at the end, or without.
    pub fn with_reset(mut self, reset: impl Into<Option<Reset>>) -> Self {
        self.reset = reset.into();
        self
    }

    /// Says that the image is compressed or encrypted like this.
    pub fn with_format(mut self, format: u8) -> Self {
        self.format = format;
        self
    }

    /// With other lengths of addresses and sizes than four bytes each.
    pub fn with_lengths(mut self, address: u8, size: u8) -> Self {
        self.lengths = (address, size);
        self
    }

    /// Repeats a block that had no answer, this many times. The control unit must know a
    /// repeated block by its counter, as the standard says; otherwise it writes it twice.
    pub fn with_transfer_retries(mut self, retries: u32) -> Self {
        self.retries = retries;
        self
    }

    /// Programs an image. Returns what the check said.
    ///
    /// Use [`Client::keep_alive`] too, if a step may take longer than 5 s.
    ///
    /// # Errors
    ///
    /// Those of [`Client::request`], and [`UdsError::Invalid`] if the image is empty. The
    /// control unit stays as it is then: it isn't restarted.
    pub fn run<T: Transport>(
        &mut self,
        client: &Client<T>,
        image: &Image,
        mut progress: impl FnMut(FlashProgress),
    ) -> Result<Vec<u8>> {
        let total = image.size();
        if total == 0 {
            return Err(UdsError::invalid("the image is empty"));
        }
        let areas = image.segments().iter().map(|segment| {
            let area = MemoryArea::new(segment.address, segment.data.len() as u64)
                .with_lengths(self.lengths.0, self.lengths.1);
            // Before anything is erased, whether all fit.
            let mut encoded = Vec::new();
            area.put(&mut encoded).map(|()| (area, encoded))
        });
        let areas = areas.collect::<Result<Vec<_>>>()?;
        let mut done = 0;
        let mut report = |step, done| progress(FlashProgress { step, done, total });

        if let Some(session) = self.session {
            report(FlashStep::Session, done);
            client.session(session)?;
        }
        if let Some((level, key)) = &mut self.security {
            report(FlashStep::Unlock, done);
            client.security_access(*level, key)?;
        }
        for (segment, (area, encoded)) in image.segments().iter().zip(areas) {
            if let Some(routine) = self.erase {
                report(FlashStep::Erase(segment.address), done);
                client.start_routine(routine, encoded)?;
            }
            let step = FlashStep::Write(segment.address);
            report(step, done);
            let length = client.request_download(area, self.format)?;
            client.send_blocks(length, &segment.data, self.retries, |n| {
                report(step, done + n);
            })?;
            client.transfer_exit([])?;
            done += area.size;
        }
        let mut result = Vec::new();
        if let Some(routine) = self.check {
            report(FlashStep::Check, done);
            result = client.start_routine(routine, [])?;
        }
        if let Some(reset) = self.reset {
            report(FlashStep::Reset, done);
            client.reset(reset)?;
        }
        Ok(result)
    }
}
