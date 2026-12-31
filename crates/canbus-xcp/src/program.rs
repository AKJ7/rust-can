//! Programming by XCP.

use std::time::Duration;

use crate::codes::Command;
use crate::error::{Result, XcpError};
use crate::transport::Transport;
use crate::xcp::{WriteMode, Xcp, array};

/// How to program.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct ProgramConfig {
    /// How long erasing may take.
    pub erase_timeout: Duration,
    /// Compares a checksum of each part afterwards, if the slave can compute it.
    pub verify: bool,
    /// Resets the slave at the end, which also ends the session.
    pub reset: bool,
}

impl Default for ProgramConfig {
    fn default() -> Self {
        Self {
            erase_timeout: Duration::from_secs(30),
            verify: true,
            reset: true,
        }
    }
}

impl ProgramConfig {
    /// With another [`ProgramConfig::erase_timeout`].
    #[must_use]
    pub const fn with_erase_timeout(mut self, timeout: Duration) -> Self {
        self.erase_timeout = timeout;
        self
    }

    /// With or without [`ProgramConfig::verify`].
    #[must_use]
    pub const fn with_verify(mut self, verify: bool) -> Self {
        self.verify = verify;
        self
    }

    /// With or without [`ProgramConfig::reset`].
    #[must_use]
    pub const fn with_reset(mut self, reset: bool) -> Self {
        self.reset = reset;
        self
    }
}

/// A part of the slave's memory that is erased as a whole.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Sector {
    /// Its number.
    pub number: u8,
    /// Where it starts.
    pub address: u32,
    /// Its size, in bytes.
    pub len: u32,
}

impl<T: Transport> Xcp<T> {
    /// The sectors of the slave's memory.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`]. Many slaves only have them in their A2L file.
    pub fn sectors(&mut self) -> Result<Vec<Sector>> {
        let answer = self.command(&[Command::GET_PGM_PROCESSOR_INFO.0])?;
        let &[_, count] = array(&answer)?;
        let mut sectors = Vec::new();
        for number in 0..count {
            let mut ask = |mode| {
                let answer = self.command(&[Command::GET_SECTOR_INFO.0, mode, number])?;
                let &[_, _, _, a, b, c, d] = array(&answer)?;
                Ok::<_, XcpError>(self.long([a, b, c, d]))
            };
            sectors.push(Sector {
                number,
                address: ask(0)?,
                len: ask(1)?,
            });
        }
        Ok(sectors)
    }

    /// Programs memory that can only be erased as a whole, like flash. `parts` are addresses and
    /// data. `progress` gets the number of bytes written so far.
    ///
    /// It erases the sectors that `parts` touch, if the slave tells them, or else exactly the
    /// parts themselves. All of them are erased before the first is written.
    ///
    /// # Errors
    ///
    /// [`XcpError::Invalid`] if a part isn't in any sector or the checksum is wrong, and those of
    /// [`Xcp::command`]. The slave may then have no working program.
    pub fn program(
        &mut self,
        parts: &[(u32, &[u8])],
        config: &ProgramConfig,
        mut progress: impl FnMut(usize),
    ) -> Result<()> {
        let granularity = self.info.granularity;
        if parts.iter().all(|(_, data)| data.is_empty()) {
            return Err(XcpError::invalid("there is nothing to program"));
        }
        // What isn't written is 0xFF in most flash memories.
        let parts: Vec<(u32, Vec<u8>)> = parts
            .iter()
            .filter(|(_, data)| !data.is_empty())
            .map(|&(address, data)| {
                let mut data = data.to_vec();
                data.resize(data.len().next_multiple_of(granularity), 0xFF);
                (address, data)
            })
            .collect();
        let sectors = match self.sectors() {
            Ok(sectors) if granularity == 1 => sectors,
            // Whether the sizes are then bytes isn't clear.
            Ok(_) | Err(XcpError::Refused { .. }) => Vec::new(),
            Err(e) => return Err(e),
        };
        let erase = to_erase(&parts, &sectors, granularity)?;

        let answer = self.command(&[Command::PROGRAM_START.0])?;
        let &[_, modes, max_cto, max_block, min_gap] = array(&answer)?;
        let mode = WriteMode {
            first: Command::PROGRAM,
            next: Command::PROGRAM_NEXT,
            max_cto: match usize::from(max_cto) {
                0 => self.info.max_cto,
                n @ 8.. => n.min(self.transport.max_len()),
                _ => return Err(XcpError::malformed("the slave's packets are too short")),
            },
            max_block: match modes & 1 {
                0 => 1,
                _ => usize::from(max_block).max(1),
            },
            min_gap: Duration::from_micros(100) * u32::from(min_gap),
        };
        for (address, elements) in erase {
            self.set_pointer(address, 0)?;
            let [a, b, c, d] = self.long_bytes(elements);
            self.command_within(
                &[Command::PROGRAM_CLEAR.0, 0, 0, 0, a, b, c, d],
                config.erase_timeout,
            )?;
        }
        let mut done = 0;
        for (address, data) in &parts {
            self.set_pointer(*address, 0)?;
            self.write_here(data, &mode, |n| progress(done + n))?;
            done += data.len();
        }
        // Nothing more to write.
        self.forget_pointer();
        self.command_within(&[Command::PROGRAM.0, 0], self.timeout() * 10)?;
        if config.verify {
            for (address, data) in &parts {
                match self.verify(*address, data) {
                    Ok(Some(false)) => {
                        let text = format!("the slave has other data at {address:#X}");
                        return Err(XcpError::Invalid(text));
                    }
                    Ok(Some(true)) => {}
                    Ok(None) => log::warn!("the slave's checksum is unknown, so it isn't compared"),
                    Err(e @ XcpError::Refused { .. }) => log::warn!("there is no checksum: {e}"),
                    Err(e) => return Err(e),
                }
            }
        }
        if config.reset {
            // It may restart before it answers.
            self.transport.send(&[Command::PROGRAM_RESET.0])?;
            self.end_session()?;
        }
        Ok(())
    }

    /// Erases by area instead of address: bit 0 is calibration, bit 1 code and bit 2 other
    /// permanent memory. Only slaves that program by function know this.
    ///
    /// # Errors
    ///
    /// Those of [`Xcp::command`].
    pub fn erase_areas(&mut self, areas: u32, timeout: Duration) -> Result<()> {
        let [a, b, c, d] = self.long_bytes(areas);
        self.command_within(&[Command::PROGRAM_CLEAR.0, 1, 0, 0, a, b, c, d], timeout)
            .map(drop)
    }
}

/// Addresses and lengths, in elements.
fn to_erase(
    parts: &[(u32, Vec<u8>)],
    sectors: &[Sector],
    granularity: usize,
) -> Result<Vec<(u32, u32)>> {
    let too_long = || XcpError::invalid("a part ends after the last address");
    let mut erase = Vec::new();
    for (address, data) in parts {
        let elements = u32::try_from(data.len() / granularity).map_err(|_| too_long())?;
        let last = address.checked_add(elements - 1).ok_or_else(too_long)?;
        if sectors.is_empty() {
            erase.push((*address, elements));
            continue;
        }
        let mut position = *address;
        loop {
            let sector = sectors.iter().find(|sector| {
                sector.len > 0 && (sector.address..=end(sector)).contains(&position)
            });
            let sector = sector.ok_or_else(|| {
                XcpError::invalid(format!("the slave has no sector at {position:#X}"))
            })?;
            if !erase.contains(&(sector.address, sector.len)) {
                erase.push((sector.address, sector.len));
            }
            match end(sector).checked_add(1) {
                Some(next) if next <= last => position = next,
                _ => break,
            }
        }
    }
    Ok(erase)
}

/// The last address.
const fn end(sector: &Sector) -> u32 {
    sector.address.saturating_add(sector.len - 1)
}

#[cfg(test)]
mod tests {
    use super::{Sector, to_erase};

    #[test]
    fn sectors_that_are_touched() {
        let sector = |number, address, len| Sector {
            number,
            address,
            len,
        };
        let sectors = [sector(0, 0x100, 0x100), sector(1, 0x200, 0x100)];
        let part = |address, len| vec![(address, vec![0; len])];
        let erase = |parts: &[(u32, Vec<u8>)]| to_erase(parts, &sectors, 1).ok();
        assert_eq!(erase(&part(0x1FF, 1)), Some(vec![(0x100, 0x100)]));
        let both = Some(vec![(0x100, 0x100), (0x200, 0x100)]);
        assert_eq!(erase(&part(0x1FF, 2)), both);
        assert_eq!(erase(&part(0x100, 0x200)), both);
        assert_eq!(erase(&part(0x2FF, 2)), None);
        assert_eq!(to_erase(&part(8, 8), &[], 2).unwrap(), [(8, 4)]);
        assert!(to_erase(&part(u32::MAX, 2), &[], 1).is_err());
    }
}
