//! Numbers as files have them.

/// A whole number, also if it is written as `10.0` or `1e3`.
pub(crate) fn whole(text: &str) -> Option<i128> {
    let text = text.strip_prefix('+').unwrap_or(text);
    if let Ok(value) = text.parse() {
        return Some(value);
    }
    let value: f64 = float(text)?;
    #[allow(clippy::cast_possible_truncation)] // checked
    (value.fract() == 0.0 && value.abs() < 1e30).then_some(value as i128)
}

/// Any number, but not `inf` or `nan`.
pub(crate) fn float(text: &str) -> Option<f64> {
    text.parse().ok().filter(|value: &f64| value.is_finite())
}

/// A whole number of another type.
pub(crate) fn int<T: TryFrom<i128>>(text: &str) -> Option<T> {
    T::try_from(whole(text)?).ok()
}

/// With the prefixes `0x`, `0o` and `0b`.
pub(crate) fn prefixed(text: &str) -> Option<i128> {
    let digits = text.get(2..).unwrap_or_default();
    match text.get(..2).map(str::to_ascii_lowercase).as_deref() {
        Some("0x") => i128::from_str_radix(digits, 16).ok(),
        Some("0o") => i128::from_str_radix(digits, 8).ok(),
        Some("0b") => i128::from_str_radix(digits, 2).ok(),
        _ => whole(text),
    }
}
