//! The words of a DBC file.

use crate::error::{Problem, Report, Result};

#[derive(Debug, Clone, PartialEq)]
pub(super) enum Kind<'a> {
    /// A name or keyword.
    Word(&'a str),
    /// A number, perhaps with a sign.
    Number(&'a str),
    /// The text between quotes.
    Text(String),
    Mark(char),
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Token<'a> {
    pub(super) kind: Kind<'a>,
    pub(super) line: usize,
    /// Whether nothing comes before it in its line.
    pub(super) first: bool,
    /// Where it is in the text.
    pub(super) start: usize,
    pub(super) end: usize,
}

/// How long the number at the start of a text is. 0 if there is none.
fn number_len(text: &str) -> usize {
    let bytes = text.as_bytes();
    let digits = |from: usize| {
        let rest = bytes.get(from..).unwrap_or_default();
        rest.iter().take_while(|b| b.is_ascii_digit()).count()
    };
    let sign = usize::from(matches!(bytes.first(), Some(b'+' | b'-')));
    let whole = digits(sign);
    let mut len = sign + whole;
    let mut fraction = 0;
    if bytes.get(len) == Some(&b'.') {
        fraction = digits(len + 1);
        if whole + fraction > 0 {
            len += 1 + fraction;
        }
    }
    if whole + fraction == 0 {
        return 0;
    }
    if matches!(bytes.get(len), Some(b'e' | b'E')) {
        let sign = usize::from(matches!(bytes.get(len + 1), Some(b'+' | b'-')));
        let exponent = digits(len + 1 + sign);
        if exponent > 0 {
            len += 1 + sign + exponent;
        }
    }
    len
}

fn is_word(c: char) -> bool {
    c.is_alphanumeric() || c == '_'
}

/// How long the text in quotes is, with them. `None` if it doesn't end.
fn quoted_len(text: &str) -> Option<usize> {
    let mut escaped = false;
    for (at, c) in text.char_indices().skip(1) {
        match c {
            '"' if !escaped => return Some(at + 1),
            _ => escaped = c == '\\' && !escaped,
        }
    }
    None
}

pub(super) fn tokens<'a>(text: &'a str, report: &mut Report) -> Result<Vec<Token<'a>>> {
    let mut tokens = Vec::new();
    let (mut at, mut line, mut first) = (0, 1, true);
    while let Some(c) = text[at..].chars().next() {
        let rest = &text[at..];
        let start = at;
        if c == '\n' {
            (at, line, first) = (at + 1, line + 1, true);
            continue;
        }
        if c.is_whitespace() || c == '\u{FEFF}' {
            at += c.len_utf8();
            continue;
        }
        if rest.starts_with("//") {
            at += rest.find('\n').unwrap_or(rest.len());
            continue;
        }
        let number = number_len(rest);
        let word: usize = rest
            .chars()
            .take_while(|c| is_word(*c))
            .map(char::len_utf8)
            .sum();
        let kind = if number > 0 && number >= word {
            at += number;
            Kind::Number(&rest[..number])
        } else if word > 0 {
            at += word;
            Kind::Word(&rest[..word])
        } else if c == '"' {
            let len = if let Some(len) = quoted_len(rest) {
                len
            } else {
                report.mistake(Problem::new(line, "a text has no closing quote"))?;
                rest.find('\n').unwrap_or(rest.len())
            };
            at += len;
            let inner = rest[1..len].strip_suffix('"').unwrap_or(&rest[1..len]);
            Kind::Text(inner.replace("\\\"", "\""))
        } else {
            at += c.len_utf8();
            Kind::Mark(c)
        };
        tokens.push(Token {
            kind,
            line,
            first,
            start,
            end: at,
        });
        line += text[start..at].matches('\n').count();
        first = false;
    }
    Ok(tokens)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn kinds(text: &str) -> Vec<Kind<'_>> {
        let mut report = Report {
            strict: true,
            ..Report::default()
        };
        let tokens = tokens(text, &mut report).unwrap();
        tokens.into_iter().map(|token| token.kind).collect()
    }

    #[test]
    fn numbers_and_names() {
        use Kind::{Mark, Number, Text, Word};
        assert_eq!(
            kinds("0|16@1+ (0.25,-40) [-1E+3|.5] \"a \\\"b\\\"\" // no"),
            [
                Number("0"),
                Mark('|'),
                Number("16"),
                Mark('@'),
                Number("1"),
                Mark('+'),
                Mark('('),
                Number("0.25"),
                Mark(','),
                Number("-40"),
                Mark(')'),
                Mark('['),
                Number("-1E+3"),
                Mark('|'),
                Number(".5"),
                Mark(']'),
                Text("a \"b\"".into()),
            ]
        );
        assert_eq!(
            kinds("2ndGear 1e 5-7"),
            [Word("2ndGear"), Word("1e"), Number("5"), Number("-7")]
        );
    }
}
