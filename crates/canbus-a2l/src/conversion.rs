//! [`Conversion`]: from what is stored to what it means, and back.

use std::collections::HashMap;

use crate::error::{A2lError, Result};
use crate::formula::Formula;
use crate::tree::{Block, number};
use crate::value::Value;

/// How what is stored becomes what it means: a `COMPU_METHOD`.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Conversion {
    /// Its name.
    pub name: String,
    /// The unit of the result.
    pub unit: String,
    /// What it does.
    pub kind: ConversionKind,
}

/// What a [`Conversion`] does.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum ConversionKind {
    /// Nothing.
    Identical,
    /// The result is `factor * stored + offset`.
    Linear {
        /// The factor.
        factor: f64,
        /// The offset.
        offset: f64,
    },
    /// With `a` to `f` as they are in the file, `stored` is
    /// `(a * x² + b * x + c) / (d * x² + e * x + f)` for the result `x`.
    Rational([f64; 6]),
    /// Looks it up.
    Table {
        /// Stored values and results, by the stored value.
        points: Vec<(f64, f64)>,
        /// Whether values between two points are allowed.
        interpolate: bool,
        /// The result for all others.
        default: Option<f64>,
    },
    /// Finds a word.
    Text {
        /// The first and last stored value of each word.
        ranges: Vec<(f64, f64, String)>,
        /// The word for all others.
        default: Option<String>,
    },
    /// Computes it.
    Formula {
        /// For the result.
        formula: Formula,
        /// For what is stored. Without it, values can't be written.
        inverse: Option<Formula>,
    },
    /// The file has a mistake here, or something this crate can't do. This says what.
    Unsupported(String),
}

#[allow(clippy::many_single_char_names)] // The names that they have in the standard
impl Conversion {
    pub(crate) fn identical() -> Self {
        Self {
            name: "NO_COMPU_METHOD".to_owned(),
            unit: String::new(),
            kind: ConversionKind::Identical,
        }
    }

    pub(crate) fn unsupported(name: &str, why: impl Into<String>) -> Self {
        Self {
            name: name.to_owned(),
            unit: String::new(),
            kind: ConversionKind::Unsupported(why.into()),
        }
    }

    /// Reads a block, with the tables of the file. `old` is whether it is from before 1.60.
    pub(crate) fn parse(block: &Block<'_>, tables: &HashMap<&str, &Block<'_>>, old: bool) -> Self {
        let kind = read(block, tables, old).unwrap_or_else(ConversionKind::Unsupported);
        Self {
            name: block.text(0).unwrap_or_default().to_owned(),
            unit: block.text(4).unwrap_or_default().to_owned(),
            kind,
        }
    }

    /// The factor and offset, if it has no more than these.
    pub fn linear(&self) -> Option<(f64, f64)> {
        match self.kind {
            ConversionKind::Identical => Some((1.0, 0.0)),
            ConversionKind::Linear { factor, offset } => Some((factor, offset)),
            ConversionKind::Rational([a, b, c, d, e, f])
                if a == 0.0 && d == 0.0 && e == 0.0 && b != 0.0 =>
            {
                Some((f / b, -c / b))
            }
            _ => None,
        }
    }

    fn fail(&self, value: impl std::fmt::Display) -> A2lError {
        A2lError::Value(format!("{} has no result for {value}", self.name))
    }

    /// What a stored value means.
    ///
    /// # Errors
    ///
    /// [`A2lError::Value`] if there is no result, and [`A2lError::Unsupported`].
    pub fn physical(&self, stored: f64) -> Result<Value> {
        let value = match &self.kind {
            ConversionKind::Identical => stored,
            ConversionKind::Linear { factor, offset } => factor * stored + offset,
            &ConversionKind::Rational([a, b, c, d, e, f]) => {
                let (a, b, c) = (a - stored * d, b - stored * e, c - stored * f);
                if a == 0.0 {
                    -c / b
                } else {
                    // There may be two results. This is the larger one if `a` is positive.
                    (-b + (b * b - 4.0 * a * c).sqrt()) / (2.0 * a)
                }
            }
            ConversionKind::Table {
                points,
                interpolate,
                default,
            } => look_up(points, stored, *interpolate)
                .or(*default)
                .ok_or_else(|| self.fail(stored))?,
            ConversionKind::Text { ranges, default } => {
                let mut ranges = ranges.iter();
                let found = ranges.find(|(low, high, _)| (*low..=*high).contains(&stored));
                let text = found.map(|(.., text)| text).or(default.as_ref());
                // Without a word, the number is all there is.
                return Ok(match text {
                    Some(text) => Value::Text(text.clone()),
                    None => Value::Number(stored),
                });
            }
            ConversionKind::Formula { formula, .. } => formula.evaluate(stored),
            ConversionKind::Unsupported(why) => return Err(A2lError::Unsupported(why.clone())),
        };
        // What is stored may already be infinite.
        if value.is_finite() || !stored.is_finite() {
            Ok(Value::Number(value))
        } else {
            Err(self.fail(stored))
        }
    }

    /// What to store for a value.
    ///
    /// # Errors
    ///
    /// [`A2lError::Value`] if there is nothing for it, and [`A2lError::Unsupported`].
    pub fn stored(&self, value: &Value) -> Result<f64> {
        let x = match (&self.kind, value) {
            (ConversionKind::Unsupported(why), _) => {
                return Err(A2lError::Unsupported(why.clone()));
            }
            (ConversionKind::Text { ranges, .. }, Value::Text(text)) => {
                let found = ranges.iter().find(|(.., other)| other == text);
                return found.map(|(low, ..)| *low).ok_or_else(|| self.fail(value));
            }
            (_, Value::Text(_)) => return Err(self.fail(value)),
            (_, Value::Number(x)) => *x,
        };
        let stored = match &self.kind {
            ConversionKind::Linear { factor, offset } => (x - offset) / factor,
            ConversionKind::Rational([a, b, c, d, e, f]) => {
                (a * x * x + b * x + c) / (d * x * x + e * x + f)
            }
            ConversionKind::Table {
                points,
                interpolate,
                ..
            } => {
                let mut turned: Vec<_> = points.iter().map(|(a, b)| (*b, *a)).collect();
                turned.sort_by(|a, b| a.0.total_cmp(&b.0));
                look_up(&turned, x, *interpolate).ok_or_else(|| self.fail(x))?
            }
            ConversionKind::Formula { inverse, .. } => {
                let inverse = inverse.as_ref().ok_or_else(|| {
                    A2lError::Unsupported(format!("{} has no formula to write with", self.name))
                })?;
                inverse.evaluate(x)
            }
            _ => x,
        };
        if stored.is_finite() || !x.is_finite() {
            Ok(stored)
        } else {
            Err(self.fail(x))
        }
    }
}

/// Outside of all points, the first or last one counts, if `interpolate`.
fn look_up(points: &[(f64, f64)], x: f64, interpolate: bool) -> Option<f64> {
    let after = points.partition_point(|(from, _)| *from < x);
    #[allow(clippy::float_cmp)]
    if let Some((from, to)) = points.get(after) {
        if *from == x {
            return Some(*to);
        }
    }
    if !interpolate || x.is_nan() {
        return None;
    }
    let (Some(a), Some(b)) = (after.checked_sub(1).map(|i| points[i]), points.get(after)) else {
        return if after == 0 {
            points.first().map(|p| p.1)
        } else {
            points.last().map(|p| p.1)
        };
    };
    Some(a.1 + (b.1 - a.1) * (x - a.0) / (b.0 - a.0))
}

fn read(
    block: &Block<'_>,
    tables: &HashMap<&str, &Block<'_>>,
    old: bool,
) -> Result<ConversionKind, String> {
    let name = block.text(0).unwrap_or_default();
    // Name, description, kind, format and unit.
    let skip = 5;
    let coefficients = |keyword, count| {
        let mut numbers = block.numbers_after(keyword, skip);
        numbers.truncate(count);
        if numbers.len() < count {
            return Err(format!("{name} has no {keyword}"));
        }
        Ok(numbers)
    };
    match block.text(2).unwrap_or_default() {
        "IDENTICAL" => Ok(ConversionKind::Identical),
        "LINEAR" => {
            let numbers = coefficients("COEFFS_LINEAR", 2)?;
            Ok(ConversionKind::Linear {
                factor: numbers[0],
                offset: numbers[1],
            })
        }
        "RAT_FUNC" => {
            let numbers = coefficients("COEFFS", 6)?;
            let numbers = numbers.try_into().map_err(|_| String::new())?;
            Ok(ConversionKind::Rational(numbers))
        }
        "FORM" => {
            let formula = block.find("FORMULA").filter(|f| !f.tokens.is_empty());
            let formula = formula.ok_or_else(|| format!("{name} has no FORMULA"))?;
            let inverse = formula.text_after("FORMULA_INV", 1);
            let text = formula.text(0).unwrap_or_default();
            Ok(ConversionKind::Formula {
                formula: Formula::parse(text, old)?,
                inverse: inverse.map(|text| Formula::parse(text, old)).transpose()?,
            })
        }
        kind @ ("TAB_INTP" | "TAB_NOINTP" | "TAB_VERB") => {
            let table = block.text_after("COMPU_TAB_REF", skip);
            let table = table.ok_or_else(|| format!("{name} has no COMPU_TAB_REF"))?;
            let table = tables
                .get(table)
                .ok_or_else(|| format!("there is no table {table}"))?;
            read_table(table, kind == "TAB_INTP")
        }
        kind => Err(format!("{name} has the unknown kind {kind}")),
    }
}

fn read_table(block: &Block<'_>, interpolate: bool) -> Result<ConversionKind, String> {
    let name = block.text(0).unwrap_or_default();
    let ranges = block.kind == "COMPU_VTAB_RANGE";
    let (at, width) = if ranges { (2, 3) } else { (3, 2) };
    let count: usize = block.int(at).unwrap_or(0);
    let end = count.checked_mul(width).and_then(|n| n.checked_add(at + 1));
    let rows = end.and_then(|end| block.tokens.get(at + 1..end));
    let rows = rows.ok_or_else(|| format!("the table {name} is too short"))?;
    let rows = rows.chunks_exact(width);
    let bad = || format!("the table {name} has something other than numbers");
    let skip = end.unwrap_or_default();
    let is_text =
        block.kind != "COMPU_TAB" || rows.clone().any(|row| number(&row[1].text).is_none());
    if is_text {
        let ranges: Option<Vec<_>> = rows
            .map(|row| {
                let low = number(&row[0].text)?;
                let high = number(&row[width - 2].text)?;
                Some((low, high, row[width - 1].text.to_string()))
            })
            .collect();
        let default = block.text_after("DEFAULT_VALUE", skip);
        return Ok(ConversionKind::Text {
            ranges: ranges.ok_or_else(bad)?,
            default: default.map(ToOwned::to_owned),
        });
    }
    let points: Option<Vec<_>> = rows
        .map(|row| Some((number(&row[0].text)?, number(&row[1].text)?)))
        .collect();
    let mut points = points.ok_or_else(bad)?;
    points.sort_by(|a, b| a.0.total_cmp(&b.0));
    let default = block.text_after("DEFAULT_VALUE_NUMERIC", skip);
    Ok(ConversionKind::Table {
        points,
        interpolate,
        default: default.and_then(number),
    })
}
