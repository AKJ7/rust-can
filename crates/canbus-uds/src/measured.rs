//! [`MeasuredValue`]: the values that control units of the VW group measure.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;

/// One value of a group, as KW1281 and KWP2000 modules of the VW group send them: which
/// formula it has, and two bytes for it.
///
/// Displayed with its unit if this crate knows the formula, such as `840 /min`, and else as
/// it is.
///
/// The formulas are not public. Those here are the ones on which the free programs
/// `kw1281test` and `KLineKWP1281Lib` agree. A module may use them differently.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MeasuredValue {
    /// The number of the formula.
    pub formula: u8,
    /// The first byte, often a factor.
    pub a: u8,
    /// The second byte, often what was measured.
    pub b: u8,
}

impl MeasuredValue {
    /// All values of a group. Bytes after the last whole value are left out.
    pub fn all(data: &[u8]) -> Vec<Self> {
        let values = data.chunks_exact(3);
        values
            .map(|v| Self {
                formula: v[0],
                a: v[1],
                b: v[2],
            })
            .collect()
    }

    /// The value and its unit, which can be empty. `None` for formulas that this crate doesn't
    /// know, and those that are text.
    pub fn value(&self) -> Option<(f64, &'static str)> {
        let (a, b) = (f64::from(self.a), f64::from(self.b));
        let both = u16::from_be_bytes([self.a, self.b]);
        let signed = f64::from(i16::from_be_bytes([self.a, self.b]));
        let ab = a * b;
        // Around 128.
        let centred = a * (b - 128.0);
        Some(match self.formula {
            1 => (0.2 * ab, "/min"),
            2 => (0.002 * ab, "%"),
            3 => (0.002 * ab, "°"),
            // Before the top dead centre.
            4 => (-0.01 * a * (b - 127.0), "°"),
            5 => (0.1 * a * (b - 100.0), "°C"),
            6 | 21 => (0.001 * ab, "V"),
            7 => (0.01 * ab, "km/h"),
            8 => (0.1 * ab, ""),
            9 => (0.02 * a * (b - 127.0), "°"),
            11 => (1.0 + 0.0001 * centred, ""),
            12 => (0.001 * ab, "Ω"),
            13 => (0.001 * a * (b - 127.0), "mm"),
            14 => (0.005 * ab, "bar"),
            15 => (0.01 * ab, "ms"),
            18 => (0.04 * ab, "mbar"),
            19 => (0.01 * ab, "l"),
            20 => (centred / 128.0, "%"),
            22 => (0.001 * ab, "ms"),
            23 => (ab / 256.0, "%"),
            24 => (0.001 * ab, "A"),
            25 => ((256.0 * b + a) / 180.0, "g/s"),
            26 => (b - a, "°C"),
            28 => (b - a, ""),
            30 => (ab / 12.0, "°"),
            31 => (ab / 2560.0, ""),
            34 => (0.01 * centred, "°"),
            35 => (0.01 * ab, "l/h"),
            36 => (f64::from(both) * 10.0, "km"),
            38 => (0.001 * centred, "°"),
            40 => (25.5 * a + 0.1 * b - 400.0, "A"),
            42 => (25.5 * a + 0.1 * b - 400.0, "kW"),
            43 => (25.5 * a + 0.1 * b, "V"),
            47 => (centred, "ms"),
            49 => (0.025 * ab, "mg/h"),
            51 => (centred / 255.0, "mg/h"),
            52 => (0.02 * a * (b - 50.0), "Nm"),
            53 => ((256.0 * (b - 128.0) + a) / 180.0, "g/s"),
            54 => (f64::from(both), ""),
            55 => (0.005 * ab, "s"),
            60 => (0.01 * f64::from(both), "s"),
            62 => (0.256 * ab, "s"),
            64 => (a + b, "Ω"),
            65 => (0.01 * a * (b - 127.0), "mm"),
            67 => (2.5 * signed, "°"),
            68 => (0.1358 * signed, "°/s"),
            69 => (0.3255 * signed, "bar"),
            70 => (0.192 * signed, "m/s²"),
            _ => return None,
        })
    }

    /// The text, for formulas that have one: whether something is warm, switches as bits, two
    /// letters, or the time.
    pub fn text(&self) -> Option<String> {
        let Self { formula, a, b } = *self;
        Some(match formula {
            10 => (if b == 0 { "cold" } else { "warm" }).into(),
            16 => format!("{a:08b} {b:08b}"),
            17 => [a, b]
                .iter()
                .map(|c| {
                    if c.is_ascii_graphic() {
                        char::from(*c)
                    } else {
                        ' '
                    }
                })
                .collect(),
            44 => format!("{a:02}:{b:02}"),
            _ => return None,
        })
    }
}

impl fmt::Display for MeasuredValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(text) = self.text() {
            return f.write_str(&text);
        }
        let Some((value, unit)) = self.value() else {
            let Self { formula, a, b } = self;
            return write!(f, "formula {formula}: {a} {b}");
        };
        // With no more digits than there are.
        let text = format!("{value:.4}");
        let text = text.trim_end_matches('0').trim_end_matches('.');
        f.write_str(text)?;
        if !unit.is_empty() {
            write!(f, " {unit}")?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use alloc::string::ToString as _;

    use super::*;

    #[test]
    fn values() {
        let all = MeasuredValue::all(&[1, 200, 21, 5, 10, 180, 17, b'A', b'4', 200, 1, 2, 9]);
        let text: Vec<_> = all.iter().map(MeasuredValue::to_string).collect();
        assert_eq!(text, ["840 /min", "80 °C", "A4", "formula 200: 1 2"]);
        for formula in 0..=u8::MAX {
            for (a, b) in [(0, 0), (255, 255), (0, 255), (255, 0)] {
                let value = MeasuredValue { formula, a, b };
                assert!(value.value().is_none_or(|(v, _)| v.is_finite()));
                assert!(!value.to_string().is_empty());
            }
        }
    }
}
