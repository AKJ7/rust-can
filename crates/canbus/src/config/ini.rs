//! A reader for the INI dialect of Python's `configparser`, which python-can uses
//! for its configuration files.

use std::collections::BTreeMap;

use crate::{Error, ErrorKind, Result};

type Section = BTreeMap<String, String>;

/// The section whose values every other section inherits.
const DEFAULTS: &str = "DEFAULT";

/// The merged contents of one or more files.
#[derive(Debug, Default)]
pub(super) struct Ini {
    sections: BTreeMap<String, Section>,
}

fn invalid(message: String) -> Error {
    Error::new(ErrorKind::Initialization, message)
}

impl Ini {
    /// Parses `text` and merges it in; its values replace those already there.
    /// `name` names the file in errors.
    pub(super) fn merge(&mut self, text: &str, name: &str) -> Result<()> {
        let mut parsed: BTreeMap<String, Section> = BTreeMap::new();
        let mut section: Option<String> = None;
        // The key a deeper indented line continues, and that key's indentation.
        let mut current: Option<(String, usize)> = None;

        let text = text.strip_prefix('\u{feff}').unwrap_or(text);
        for (number, line) in text.lines().enumerate() {
            let at = |what: &str| invalid(format!("{name}, line {}: {what}", number + 1));
            let trimmed = line.trim();
            if trimmed.is_empty() || trimmed.starts_with(['#', ';']) {
                continue;
            }
            let indent = line.len() - line.trim_start().len();

            if let (Some(sect), Some((key, key_indent))) = (&section, &current) {
                if indent > *key_indent {
                    if let Some(value) = parsed.get_mut(sect).and_then(|s| s.get_mut(key)) {
                        value.push('\n');
                        value.push_str(trimmed);
                    }
                    continue;
                }
            }

            if let Some(rest) = trimmed.strip_prefix('[') {
                let end = rest
                    .rfind(']')
                    .filter(|&end| end > 0)
                    .ok_or_else(|| at("a section header without a name or closing bracket"))?;
                let header = rest[..end].to_owned();
                if parsed.contains_key(&header) {
                    return Err(at(&format!("section [{header}] appears twice")));
                }
                parsed.insert(header.clone(), Section::new());
                section = Some(header);
                current = None;
                continue;
            }

            let Some(values) = section.as_ref().and_then(|s| parsed.get_mut(s)) else {
                return Err(at("a value before the first [section]"));
            };
            let (key, value) = trimmed
                .split_once(['=', ':'])
                .map(|(k, v)| (k.trim(), v.trim()))
                .filter(|(k, _)| !k.is_empty())
                .ok_or_else(|| at("expected `key = value`"))?;
            if values.insert(key.to_owned(), value.to_owned()).is_some() {
                return Err(at(&format!("`{key}` appears twice in its section")));
            }
            current = Some((key.to_owned(), indent));
        }

        for (header, values) in parsed {
            self.sections.entry(header).or_default().extend(values);
        }
        Ok(())
    }

    /// The values of a section, with those it inherits from `[DEFAULT]`, or `None`
    /// if there is no such section.
    pub(super) fn section(&self, name: &str) -> Result<Option<Section>> {
        let Some(own) = self.sections.get(name) else {
            return Ok(None);
        };
        let mut values = self.sections.get(DEFAULTS).cloned().unwrap_or_default();
        values.extend(own.clone());
        for (key, value) in &mut values {
            // configparser would substitute another key's value here. Using the text
            // as it stands would open the wrong thing.
            if value.replace("%%", "").contains("%(") {
                return Err(invalid(format!(
                    "`{key}` in section [{name}]: `%(name)s` interpolation is not supported"
                )));
            }
            *value = value.replace("%%", "%");
        }
        Ok(Some(values))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(text: &str) -> Result<Ini> {
        let mut ini = Ini::default();
        ini.merge(text, "test")?;
        Ok(ini)
    }

    #[test]
    fn reads_what_configparser_reads() {
        let ini = parse(
            "\u{feff}# comment\n[DEFAULT]\nbitrate=250000\n\n[default]\n; comment\ninterface : pcan\n\
             channel = a=b # kept\nCase = 50%%\n[HS]\nlong = one\n   two\n",
        )
        .unwrap();
        let default = ini.section("default").unwrap().unwrap();
        assert_eq!(default["interface"], "pcan");
        assert_eq!(default["channel"], "a=b # kept");
        assert_eq!(default["Case"], "50%");
        assert_eq!(default["bitrate"], "250000");
        assert_eq!(ini.section("HS").unwrap().unwrap()["long"], "one\ntwo");
        assert!(ini.section("hs").unwrap().is_none());
    }

    #[test]
    fn later_files_win() {
        let mut ini = parse("[default]\na = 1\nb = 1\n").unwrap();
        ini.merge("[default]\nb = 2\n", "second").unwrap();
        let default = ini.section("default").unwrap().unwrap();
        assert_eq!((&*default["a"], &*default["b"]), ("1", "2"));
    }

    #[test]
    fn errors_name_the_line() {
        for (text, line) in [
            ("a = 1", 1),
            ("[x]\nnonsense", 2),
            ("[x\n", 1),
            ("[]\n", 1),
            ("[x]\na=1\na=2", 3),
            ("[x]\n[x]", 2),
        ] {
            let err = parse(text).unwrap_err();
            assert!(
                err.message().starts_with(&format!("test, line {line}:")),
                "{text:?} gave {err}"
            );
        }
        assert!(parse("[x]\na = %(b)s").unwrap().section("x").is_err());
    }
}
