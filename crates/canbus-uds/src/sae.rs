//! [`SaeCode`]: fault codes of two bytes.

use core::fmt;

/// A fault code of two bytes, as OBD-II, KWP2000 and GMLAN have them.
///
/// Displayed as in SAE J2012, such as `P0420`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SaeCode(pub u16);

impl SaeCode {
    /// Whether the standard says what it means. The meaning of the others is up to the
    /// manufacturer.
    pub const fn is_standard(self) -> bool {
        let (letter, digit) = (self.0 >> 14, self.0 >> 12 & 3);
        match digit {
            0 => true,
            // P2 is the standard's, and so is P3 from P3400 on.
            2 => letter == 0,
            3 => letter == 0 && self.0 & 0xFFF >= 0x400 || letter == 3,
            _ => false,
        }
    }
}

impl fmt::Display for SaeCode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let letter = ['P', 'C', 'B', 'U'][usize::from(self.0 >> 14)];
        write!(f, "{letter}{}{:03X}", self.0 >> 12 & 3, self.0 & 0xFFF)
    }
}

/// Why a text is not a [`SaeCode`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParseSaeCodeError;

impl fmt::Display for ParseSaeCodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(
            "a fault code is a letter of PCBU, a digit up to 3 and three hexadecimal digits",
        )
    }
}

impl core::error::Error for ParseSaeCodeError {}

impl core::str::FromStr for SaeCode {
    type Err = ParseSaeCodeError;

    fn from_str(text: &str) -> Result<Self, Self::Err> {
        let [letter, digit @ b'0'..=b'3', rest @ ..] = text.as_bytes() else {
            return Err(ParseSaeCodeError);
        };
        let letter = b"PCBU"
            .iter()
            .zip(0..)
            .find(|(l, _)| l.eq_ignore_ascii_case(letter));
        let (_, letter): (_, u16) = letter.ok_or(ParseSaeCodeError)?;
        if rest.len() != 3 {
            return Err(ParseSaeCodeError);
        }
        let rest = rest.iter().try_fold(0, |number, digit| {
            let digit = char::from(*digit).to_digit(16)?;
            Some(number << 4 | u16::try_from(digit).ok()?)
        });
        let rest = rest.ok_or(ParseSaeCodeError)?;
        Ok(Self(letter << 14 | u16::from(digit - b'0') << 12 | rest))
    }
}

#[cfg(test)]
mod tests {
    use alloc::string::ToString as _;

    use super::*;

    #[test]
    fn text() {
        for (raw, text) in [
            (0x0420, "P0420"),
            (0x4123, "C0123"),
            (0xE103, "U2103"),
            (0x9ABC, "B1ABC"),
        ] {
            assert_eq!(SaeCode(raw).to_string(), text);
            assert_eq!(text.parse(), Ok(SaeCode(raw)));
        }
        for raw in 0..=u16::MAX {
            assert_eq!(SaeCode(raw).to_string().parse(), Ok(SaeCode(raw)));
        }
        for bad in [
            "", "P", "P0", "P042", "P04200", "X0420", "P4000", "P04+1", "P0é0",
        ] {
            assert!(bad.parse::<SaeCode>().is_err(), "{bad}");
        }
        assert!(SaeCode(0x0420).is_standard() && SaeCode(0x2100).is_standard());
        assert!(!SaeCode(0x1234).is_standard() && !SaeCode(0x3000).is_standard());
    }
}
