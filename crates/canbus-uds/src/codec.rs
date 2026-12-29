//! Reading and writing the fields of messages.

use alloc::format;
use alloc::vec::Vec;

use crate::error::{Result, UdsError};

/// Reads a message from its start.
pub(crate) struct Reader<'a> {
    data: &'a [u8],
}

impl<'a> Reader<'a> {
    pub(crate) fn new(data: &'a [u8]) -> Self {
        Self { data }
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    pub(crate) fn take(&mut self, count: usize, what: &str) -> Result<&'a [u8]> {
        let Some((taken, rest)) = self.data.split_at_checked(count) else {
            return Err(UdsError::malformed(format!(
                "the message ends before its {what}"
            )));
        };
        self.data = rest;
        Ok(taken)
    }

    /// A number of up to eight bytes.
    pub(crate) fn number(&mut self, bytes: usize, what: &str) -> Result<u64> {
        if bytes > 8 {
            return Err(UdsError::malformed(format!("the {what} has {bytes} bytes")));
        }
        let bytes = self.take(bytes, what)?;
        Ok(bytes.iter().fold(0, |n, byte| n << 8 | u64::from(*byte)))
    }

    pub(crate) fn u8(&mut self, what: &str) -> Result<u8> {
        Ok(self.take(1, what)?[0])
    }

    pub(crate) fn u16(&mut self, what: &str) -> Result<u16> {
        let bytes = self.take(2, what)?;
        Ok(u16::from_be_bytes([bytes[0], bytes[1]]))
    }

    pub(crate) fn u24(&mut self, what: &str) -> Result<u32> {
        let bytes = self.take(3, what)?;
        Ok(u32::from_be_bytes([0, bytes[0], bytes[1], bytes[2]]))
    }

    /// Bytes with their count, as two bytes, before them.
    pub(crate) fn prefixed(&mut self, what: &str) -> Result<Vec<u8>> {
        let count = self.u16(what)?;
        Ok(self.take(count.into(), what)?.to_vec())
    }

    pub(crate) fn rest(&mut self) -> Vec<u8> {
        core::mem::take(&mut self.data).to_vec()
    }

    pub(crate) fn finish(&self) -> Result<()> {
        if self.data.is_empty() {
            return Ok(());
        }
        let count = self.data.len();
        Err(UdsError::malformed(format!(
            "the message has {count} bytes too many"
        )))
    }
}

/// Appends the last `bytes` bytes of a number, which has to fit.
pub(crate) fn put_number(to: &mut Vec<u8>, number: u64, bytes: u8, what: &str) -> Result<()> {
    if !(1..=8).contains(&bytes) || (bytes < 8 && number >> (8 * bytes) != 0) {
        return Err(UdsError::invalid(format!(
            "the {what} {number:#X} doesn't fit into {bytes} bytes"
        )));
    }
    to.extend_from_slice(&number.to_be_bytes()[8 - usize::from(bytes)..]);
    Ok(())
}

pub(crate) fn put_prefixed(to: &mut Vec<u8>, data: &[u8], what: &str) -> Result<()> {
    let count = u16::try_from(data.len())
        .map_err(|_| UdsError::invalid(format!("the {what} is longer than 65535 bytes")))?;
    to.extend_from_slice(&count.to_be_bytes());
    to.extend_from_slice(data);
    Ok(())
}

/// How many bytes a number needs, at least one.
pub(crate) fn width(number: u64) -> u8 {
    let bits = 64 - number.leading_zeros();
    // At most 8.
    u8::try_from(bits.div_ceil(8).max(1)).unwrap_or(8)
}
