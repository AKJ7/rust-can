//! KW1281: the diagnostics of the VW group before KWP2000, in vehicles of about 1995 to 2005.
//!
//! [`Kw1281Client`] asks a module over a K-Line. rust-can's interface `kline_raw` runs the link:
//! it wakes the module up, confirms every byte and keeps the connection alive.
//!
//! [`Identification`], [`faults`] and [`MeasuredValue`] read the answers, also without `std`.
//!
//! # Sources
//!
//! There is no public specification. This has what independent programs agree on:
//!
//! - `CANExplorer`, which names `kw1281test`, `vwradio` and `AndrOBD`: titles, identification,
//!   fault codes, groups and login.
//! - `kw1281test` and `KLineKWP1281Lib`: adaptation.
//!
//! Basic settings, recoding and tests of outputs come from only one source. They have titles
//! here, but no methods: send them with [`Kw1281Client::request`]. None of it has been tried
//! on a real module.

#[cfg(feature = "std")]
mod client;
#[cfg(feature = "decode")]
mod decode;

use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;

#[cfg(feature = "std")]
pub use client::Kw1281Client;
#[cfg(feature = "decode")]
pub use decode::Kw1281Decoder;

pub use crate::measured::MeasuredValue;
use crate::numbers::numbers;

/// The identifiers of the interface `kline_raw`, with the module's address in the lowest byte.
#[cfg(any(feature = "std", feature = "decode"))]
const BASE: u32 = 0x1281_0000;
/// In identifiers of the blocks that a module sends by itself after it was woken up.
#[cfg(any(feature = "std", feature = "decode"))]
const AFTER_WAKE_UP: u32 = 0x100;

numbers! {
    /// What a block is.
    Title, "title", {
        0x00 READ_IDENTIFICATION "ReadIdentification",
        0x01 READ_RAM "ReadRam",
        0x02 READ_GROUP_HEADER "GroupReadHeader",
        0x03 READ_ROM "ReadRomEeprom",
        0x04 OUTPUT_TEST "OutputTest",
        0x05 CLEAR_FAULTS "ClearFaultCodes",
        0x06 END "End",
        0x07 READ_FAULTS "ReadFaultCodes",
        0x08 READ_SINGLE "SingleReading",
        0x09 ACK "ACK",
        0x0A NAK "NAK",
        0x0C WRITE_ROM "WriteRomEeprom",
        0x10 RECODE "Recoding",
        0x19 READ_EEPROM "ReadEeprom",
        0x1A WRITE_EEPROM "WriteEeprom",
        0x21 READ_ADAPTATION "AdaptationRead",
        0x22 TEST_ADAPTATION "AdaptationTest",
        0x28 BASIC_SETTING "BasicSetting",
        0x29 READ_GROUP "GroupRead",
        0x2A SAVE_ADAPTATION "AdaptationSave",
        0x2B LOGIN "Login",
        0xE6 ADAPTATION "AdaptationResponse",
        0xE7 GROUP "GroupReadResponse",
        0xEF EEPROM "ReadEepromResponse",
        0xF5 OUTPUT_TESTED "OutputTestResponse",
        0xF6 TEXT "AsciiData",
        0xF9 EEPROM_WRITTEN "WriteEepromResponse",
        0xFC FAULTS "FaultCodes",
        0xFD ROM "ReadRomEepromResponse",
        0xFE RAM "ReadRamResponse",
    }
}

/// A block: what both sides send.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[allow(clippy::exhaustive_structs)]
pub struct Block {
    /// What it is.
    pub title: Title,
    /// What it contains. Zeros can follow where a CAN FD frame carried it.
    pub data: Vec<u8>,
}

/// A fault code. Displayed as workshops write it, such as `00513`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(clippy::exhaustive_structs)]
pub struct Fault {
    /// A number of the VW group, not one of OBD-II.
    pub code: u16,
    /// What kind of fault it is, as the module has it.
    pub status: u8,
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:05}", self.code)
    }
}

/// The fault codes in a block with [`Title::FAULTS`].
pub fn faults(data: &[u8]) -> Vec<Fault> {
    let codes = data.chunks_exact(3).filter_map(|c| match c {
        // There are none, or it is the end of a frame.
        [0xFF, 0xFF, 0x88] | [0, 0, 0] => None,
        _ => Some(Fault {
            code: u16::from_be_bytes([c[0], c[1]]),
            status: c[2],
        }),
    });
    codes.collect()
}

/// What a module says about itself.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct Identification {
    /// Its texts. The first one starts with the part number, and the next ones usually are its
    /// name.
    pub texts: Vec<String>,
    /// How it is coded.
    pub coding: Option<u16>,
    /// The number of the workshop that coded it.
    pub workshop: Option<u32>,
}

impl Identification {
    /// Reads the blocks with [`Title::TEXT`]. Others are left out.
    pub fn from_blocks<'a>(blocks: impl IntoIterator<Item = &'a Block>) -> Self {
        let mut this = Self::default();
        for block in blocks.into_iter().filter(|b| b.title == Title::TEXT) {
            if let [0, a, b, c, d, ..] = block.data[..] {
                let coding = u16::from_be_bytes([a, b]);
                this.coding = Some(coding >> 1);
                this.workshop = Some(u32::from_be_bytes([0, b & 1, c, d]));
            } else {
                this.texts.push(text(&block.data));
            }
        }
        this
    }
}

impl fmt::Display for Identification {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (index, text) in self.texts.iter().enumerate() {
            write!(f, "{}{}", if index == 0 { "" } else { " " }, text.trim())?;
        }
        if let (Some(coding), Some(workshop)) = (self.coding, self.workshop) {
            write!(f, " (coding {coding:05}, workshop {workshop:05})")?;
        }
        Ok(())
    }
}

/// The text of a block. Bit 7 of a byte is not a part of it.
fn text(data: &[u8]) -> String {
    let text: String = data
        .iter()
        .map(|byte| match byte & 0x7F {
            c @ 0x20..=0x7E => char::from(c),
            _ => ' ',
        })
        .collect();
    text.trim_end().into()
}

/// Whether the first text says that there are more.
#[cfg(feature = "std")]
fn has_more(block: &Block) -> bool {
    block.title == Title::TEXT && block.data.first().is_some_and(|byte| byte & 0x80 != 0)
}

#[cfg(test)]
mod tests {
    use alloc::string::ToString as _;
    use alloc::vec;

    use super::*;

    #[test]
    fn identification() {
        let block = |data: &[u8]| Block {
            title: Title::TEXT,
            data: data.to_vec(),
        };
        let blocks = [
            block(b"\xB1J0920905L  "),
            block(b"KOMBI\0\0"),
            // 400 and 99999, as CANExplorer's simulated module has them.
            block(&[0x00, 0x03, 0x21, 0x86, 0x9F]),
        ];
        let ident = Identification::from_blocks(&blocks);
        assert_eq!(ident.texts, ["1J0920905L", "KOMBI"]);
        assert_eq!((ident.coding, ident.workshop), (Some(400), Some(99999)));
        assert_eq!(
            ident.to_string(),
            "1J0920905L KOMBI (coding 00400, workshop 99999)"
        );
        assert_eq!(Identification::from_blocks(&[]).to_string(), "");
    }

    #[test]
    fn fault_codes() {
        let expected = vec![
            Fault {
                code: 500,
                status: 0x23,
            },
            Fault {
                code: 640,
                status: 0xA3,
            },
        ];
        let data = [0x01, 0xF4, 0x23, 0x02, 0x80, 0xA3, 0, 0, 0, 0, 0];
        assert_eq!(faults(&data), expected);
        assert_eq!(expected[0].to_string(), "00500");
        assert!(faults(&[0xFF, 0xFF, 0x88]).is_empty());
    }
}
