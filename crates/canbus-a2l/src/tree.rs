//! The blocks of a file, whatever they are for.

use std::borrow::Cow;
use std::path::{Path, PathBuf};

use crate::error::{A2lError, Problem, Result};

/// How deep blocks can be in others. No real file comes close.
const MAX_DEPTH: usize = 64;
/// How many files can be included, each time counted.
const MAX_INCLUDES: usize = 10_000;

/// The text of a file.
#[derive(Debug)]
pub(crate) struct Source {
    name: String,
    folder: Option<PathBuf>,
    text: String,
}

impl Source {
    pub(crate) fn new(path: Option<&Path>, bytes: &[u8]) -> Self {
        Self {
            name: path.map_or_else(String::new, |path| path.display().to_string()),
            folder: path.and_then(Path::parent).map(Path::to_owned),
            text: text_of(bytes),
        }
    }
}

/// The encoding isn't in the file. Older ones are in Latin-1.
fn text_of(bytes: &[u8]) -> String {
    let utf16 = |from: fn([u8; 2]) -> u16| {
        let units = bytes[2..].chunks_exact(2).map(|b| from([b[0], b[1]]));
        char::decode_utf16(units)
            .map(|c| c.unwrap_or(char::REPLACEMENT_CHARACTER))
            .collect()
    };
    match bytes {
        [0xEF, 0xBB, 0xBF, rest @ ..] => String::from_utf8_lossy(rest).into_owned(),
        [0xFF, 0xFE, ..] => utf16(u16::from_le_bytes),
        [0xFE, 0xFF, ..] => utf16(u16::from_be_bytes),
        _ => match std::str::from_utf8(bytes) {
            Ok(text) => text.to_owned(),
            Err(_) => bytes.iter().map(|&byte| char::from(byte)).collect(),
        },
    }
}

/// A word, a number or a text.
#[derive(Debug, Clone)]
pub(crate) struct Token<'a> {
    pub text: Cow<'a, str>,
    /// Whether it was in quotes.
    pub quoted: bool,
    line: usize,
    source: usize,
}

struct Tokens<'a> {
    text: &'a str,
    position: usize,
    line: usize,
    source: usize,
}

impl<'a> Iterator for Tokens<'a> {
    type Item = Token<'a>;

    fn next(&mut self) -> Option<Token<'a>> {
        self.skip_space();
        let bytes = self.text.as_bytes();
        let start = self.position;
        let line = self.line;
        let first = *bytes.get(start)?;
        let text = if first == b'"' {
            self.position += 1;
            self.string()
        } else {
            let rest = &bytes[start..];
            let end = rest
                .iter()
                .position(|&byte| byte.is_ascii_whitespace() || byte == b'"');
            // A comment right after a word.
            let comment = rest.windows(2).position(|two| matches!(two, b"/*" | b"//"));
            let end = end.unwrap_or(rest.len()).min(comment.unwrap_or(rest.len()));
            self.position += end;
            Cow::Borrowed(&self.text[start..start + end])
        };
        Some(Token {
            text,
            quoted: first == b'"',
            line,
            source: self.source,
        })
    }
}

impl<'a> Tokens<'a> {
    fn skip_to(&mut self, end: usize) {
        let skipped = &self.text.as_bytes()[self.position..end];
        #[allow(clippy::naive_bytecount)] // Only a few bytes at a time
        let lines = skipped.iter().filter(|&&byte| byte == b'\n').count();
        self.line += lines;
        self.position = end;
    }

    fn skip_space(&mut self) {
        loop {
            let rest = &self.text[self.position..];
            let space = rest
                .bytes()
                .position(|byte| !byte.is_ascii_whitespace() && byte != 0)
                .unwrap_or(rest.len());
            self.skip_to(self.position + space);
            let rest = &self.text[self.position..];
            let len = if let Some(comment) = rest.strip_prefix("/*") {
                comment.find("*/").map_or(rest.len(), |end| end + 4)
            } else if rest.starts_with("//") {
                rest.find('\n').unwrap_or(rest.len())
            } else {
                return;
            };
            self.skip_to(self.position + len);
        }
    }

    /// The text up to the closing quote. A quote in it is doubled, or has a backslash.
    fn string(&mut self) -> Cow<'a, str> {
        let bytes = self.text.as_bytes();
        let start = self.position;
        let mut changed: Option<String> = None;
        let mut from = start;
        let mut i = start;
        while let Some(&byte) = bytes.get(i) {
            let skip = match (byte, bytes.get(i + 1)) {
                (b'"', Some(b'"')) | (b'\\', Some(b'"' | b'\\')) => true,
                (b'"', _) => break,
                _ => false,
            };
            if skip {
                let text = changed.get_or_insert_default();
                text.push_str(&self.text[from..i]);
                from = i + 1;
                i += 2;
            } else {
                i += 1;
            }
        }
        let rest = &self.text[from..i];
        self.skip_to((i + 1).min(bytes.len()));
        match changed {
            Some(text) => Cow::Owned(text + rest),
            None => Cow::Borrowed(rest),
        }
    }
}

/// Everything between `/begin` and `/end`.
#[derive(Debug)]
pub(crate) struct Block<'a> {
    pub kind: Cow<'a, str>,
    /// What isn't in further blocks.
    pub tokens: Vec<Token<'a>>,
    pub blocks: Vec<Block<'a>>,
    line: usize,
    source: usize,
}

impl<'a> Block<'a> {
    fn new(kind: Cow<'a, str>, line: usize, source: usize) -> Self {
        Self {
            kind,
            tokens: Vec::new(),
            blocks: Vec::new(),
            line,
            source,
        }
    }

    pub(crate) const fn empty() -> Self {
        Self {
            kind: Cow::Borrowed(""),
            tokens: Vec::new(),
            blocks: Vec::new(),
            line: 1,
            source: 0,
        }
    }

    /// One of the parameters that come first.
    pub(crate) fn text(&self, index: usize) -> Option<&str> {
        self.tokens.get(index).map(|token| &*token.text)
    }

    pub(crate) fn float(&self, index: usize) -> Option<f64> {
        number(self.text(index)?)
    }

    pub(crate) fn int<T: TryFrom<i128>>(&self, index: usize) -> Option<T> {
        int(self.text(index)?)
    }

    /// The tokens after a keyword. The first `skip` tokens can't be one.
    pub(crate) fn after(&self, keyword: &str, skip: usize) -> Option<&[Token<'a>]> {
        let tokens = self.tokens.get(skip..)?;
        let found = tokens.iter().position(|t| !t.quoted && t.text == keyword)?;
        Some(&tokens[found + 1..])
    }

    pub(crate) fn has(&self, keyword: &str, skip: usize) -> bool {
        self.after(keyword, skip).is_some()
    }

    pub(crate) fn text_after(&self, keyword: &str, skip: usize) -> Option<&str> {
        Some(&*self.after(keyword, skip)?.first()?.text)
    }

    pub(crate) fn int_after<T: TryFrom<i128>>(&self, keyword: &str, skip: usize) -> Option<T> {
        int(self.text_after(keyword, skip)?)
    }

    /// All numbers after a keyword.
    pub(crate) fn numbers_after(&self, keyword: &str, skip: usize) -> Vec<f64> {
        let tokens = self.after(keyword, skip).unwrap_or_default();
        let numbers = tokens.iter().map_while(|token| number(&token.text));
        numbers.collect()
    }

    pub(crate) fn all<'b>(&'b self, kind: &'b str) -> impl Iterator<Item = &'b Block<'a>> {
        self.blocks.iter().filter(move |block| block.kind == kind)
    }

    pub(crate) fn find(&self, kind: &str) -> Option<&Block<'a>> {
        self.blocks.iter().find(|block| block.kind == kind)
    }
}

/// A number as files have them, maybe hexadecimal.
pub(crate) fn number(text: &str) -> Option<f64> {
    #[allow(clippy::cast_precision_loss)] // They are what the values are, too.
    match hexadecimal(text) {
        Some(value) => Some(value as f64),
        None => text.parse().ok().filter(|value: &f64| value.is_finite()),
    }
}

fn hexadecimal(text: &str) -> Option<i128> {
    let (sign, digits) = match text.strip_prefix('-') {
        Some(rest) => (-1, rest),
        None => (1, text),
    };
    let digits = digits
        .strip_prefix("0x")
        .or_else(|| digits.strip_prefix("0X"))?;
    let value = u64::from_str_radix(digits, 16).ok()?;
    Some(sign * i128::from(value))
}

pub(crate) fn int<T: TryFrom<i128>>(text: &str) -> Option<T> {
    let value = hexadecimal(text).or_else(|| text.parse().ok());
    let value = value.or_else(|| {
        let value = number(text)?;
        #[allow(clippy::cast_possible_truncation)] // checked
        (value.fract() == 0.0 && value.abs() < 1e18).then_some(value as i128)
    });
    T::try_from(value?).ok()
}

/// Reads files and those that they include.
pub(crate) fn sources(main: Source) -> (Vec<Source>, Vec<Problem>) {
    let mut sources = vec![main];
    let mut problems = Vec::new();
    let mut next = 0;
    while next < sources.len() {
        for (line, name) in includes(&sources, next) {
            let Some(path) = resolve(&sources[next], &name) else {
                continue;
            };
            if position(&sources, &path).is_some() {
                continue;
            }
            match std::fs::read(&path) {
                Ok(bytes) => sources.push(Source::new(Some(&path), &bytes)),
                Err(e) => {
                    let text = format!("`{name}` can't be included: {e}");
                    problems.push(problem(&sources, next, line, text));
                }
            }
        }
        next += 1;
    }
    (sources, problems)
}

fn tokens(sources: &[Source], source: usize) -> Tokens<'_> {
    Tokens {
        text: &sources[source].text,
        position: 0,
        line: 1,
        source,
    }
}

fn includes(sources: &[Source], source: usize) -> Vec<(usize, String)> {
    let mut tokens = tokens(sources, source);
    let mut found = Vec::new();
    while let Some(token) = tokens.next() {
        if !token.quoted && token.text.eq_ignore_ascii_case("/include") {
            if let Some(name) = tokens.next() {
                found.push((token.line, name.text.into_owned()));
            }
        }
    }
    found
}

fn resolve(source: &Source, name: &str) -> Option<PathBuf> {
    // Files from Windows have its separators.
    let name = name.replace('\\', "/");
    Some(source.folder.as_ref()?.join(name))
}

fn position(sources: &[Source], path: &Path) -> Option<usize> {
    let name = path.display().to_string();
    sources.iter().position(|source| source.name == name)
}

fn problem(sources: &[Source], source: usize, line: usize, text: impl Into<String>) -> Problem {
    Problem {
        file: (source > 0).then(|| sources[source].name.clone()),
        line,
        text: text.into(),
    }
}

/// The blocks of all files, and what is wrong with them.
pub(crate) struct Tree<'a> {
    sources: &'a [Source],
    pub root: Block<'a>,
    pub problems: Vec<Problem>,
}

impl<'a> Tree<'a> {
    pub(crate) fn problem(&mut self, block: (usize, usize), text: impl Into<String>) {
        let problem = problem(self.sources, block.0, block.1, text);
        self.problems.push(problem);
    }

    pub(crate) fn parse(sources: &'a [Source], problems: Vec<Problem>) -> Result<Self> {
        let mut tree = Self {
            sources,
            root: Block::empty(),
            problems,
        };
        let mut files = vec![tokens(sources, 0)];
        let mut stack: Vec<Block<'a>> = Vec::new();
        let mut includes = 0;
        while let Some(file) = files.last_mut() {
            let Some(token) = file.next() else {
                files.pop();
                continue;
            };
            let here = (token.source, token.line);
            let current = stack.last_mut().unwrap_or(&mut tree.root);
            if token.quoted || !token.text.starts_with('/') {
                current.tokens.push(token);
                continue;
            }
            match &*token.text.to_ascii_lowercase() {
                "/include" => {
                    let name = file.next().map(|token| token.text).unwrap_or_default();
                    let path = resolve(&sources[token.source], &name);
                    let Some(source) = path.and_then(|path| position(sources, &path)) else {
                        if sources[token.source].folder.is_none() {
                            tree.problem(here, format!("`{name}` isn't included"));
                        }
                        continue;
                    };
                    includes += 1;
                    if files.iter().any(|file| file.source == source) || includes > MAX_INCLUDES {
                        tree.problem(here, format!("`{name}` is included in itself"));
                        continue;
                    }
                    files.push(tokens(sources, source));
                }
                "/begin" => {
                    let kind = file.next().map(|token| token.text).unwrap_or_default();
                    if stack.len() >= MAX_DEPTH {
                        return Err(A2lError::Invalid("the blocks never end".to_owned()));
                    }
                    if kind == "A2ML" {
                        // It has another grammar.
                        skip_a2ml(file);
                        continue;
                    }
                    stack.push(Block::new(kind, token.line, token.source));
                }
                "/end" => {
                    let kind = file.next().map(|token| token.text).unwrap_or_default();
                    let Some(depth) = stack.iter().rposition(|block| block.kind == kind) else {
                        tree.problem(here, format!("no {kind} was open to end here"));
                        continue;
                    };
                    while stack.len() > depth {
                        let missing = stack.len() > depth + 1;
                        tree.close(&mut stack, missing);
                    }
                }
                _ => current.tokens.push(token),
            }
        }
        while !stack.is_empty() {
            tree.close(&mut stack, true);
        }
        Ok(tree)
    }

    fn close(&mut self, stack: &mut Vec<Block<'a>>, missing: bool) {
        if let Some(block) = stack.pop() {
            if missing {
                self.problem(block.place(), format!("this {} has no end", block.kind));
            }
            let parent = stack.last_mut().unwrap_or(&mut self.root);
            parent.blocks.push(block);
        }
    }
}

impl Block<'_> {
    pub(crate) const fn place(&self) -> (usize, usize) {
        (self.source, self.line)
    }
}

fn skip_a2ml(file: &mut Tokens<'_>) {
    while let Some(token) = file.next() {
        if !token.quoted && token.text == "/end" {
            let mut ahead = Tokens {
                text: file.text,
                ..*file
            };
            if ahead.next().is_some_and(|token| token.text == "A2ML") {
                *file = ahead;
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Source, Tree, int, number};

    #[test]
    fn blocks_and_their_mistakes() {
        let text = r#"A 1 /* x */ "a ""b"" \"c\" \n" // y
            /begin ONE 0x1F/* z */ 2
              /begin A2ML block "x" /begin what; /end A2ML
              /begin TWO "/end" /begin THREE
              /end TWO
              KEY 3 4
            /end ONE /end FOUR
            /begin FIVE"#;
        let sources = [Source::new(None, text.as_bytes())];
        let tree = Tree::parse(&sources, Vec::new()).unwrap();
        assert_eq!(tree.root.text(2), Some(r#"a "b" "c" \n"#));
        let one = tree.root.find("ONE").unwrap();
        assert_eq!(one.int::<u8>(0), Some(31));
        assert_eq!(one.numbers_after("KEY", 0), [3.0, 4.0]);
        let two = one.find("TWO").unwrap();
        assert_eq!((two.text(0), two.blocks.len()), (Some("/end"), 1));
        let problems: Vec<_> = tree.problems.iter().map(ToString::to_string).collect();
        let expected = [
            "line 4: this THREE has no end",
            "line 7: no FOUR was open to end here",
            "line 8: this FIVE has no end",
        ];
        assert_eq!(problems, expected);
    }

    #[test]
    fn numbers() {
        assert_eq!(number("-0x10"), Some(-16.0));
        assert_eq!(number("1.5E3"), Some(1500.0));
        assert_eq!(number("nan"), None);
        assert_eq!(int::<u32>("4294967295"), Some(u32::MAX));
        assert_eq!(int::<u32>("1e3"), Some(1000));
        assert_eq!(int::<u8>("256"), None);
        assert_eq!(int::<u64>("0xFFFFFFFFFFFFFFFF"), Some(u64::MAX));
    }
}
