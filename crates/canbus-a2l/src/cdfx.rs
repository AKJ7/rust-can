//! [`Cdfx`]: files with the values of characteristics.

use std::collections::{BTreeMap, HashMap};
use std::ops::Range;
use std::path::Path;

use roxmltree::{Document, Node, ParsingOptions};

use crate::access::Values;
use crate::error::{A2lError, Problem, Result};
use crate::tree::int;
use crate::value::Value;

/// The values of a characteristic in a CDFX file.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Entry {
    /// The name of the characteristic.
    pub name: String,
    /// What kind it is, such as `VALUE` or `MAP`.
    pub category: String,
    /// The unit, or empty.
    pub unit: String,
    /// How finished it is, such as `checked`, or empty.
    pub state: String,
    /// The values, as those of [`A2l::read_from`](crate::A2l::read_from). Where the file has
    /// none, as for infinite ones, they are [`f64::NAN`].
    pub values: Values,
    places: Vec<Place>,
    axes: Vec<Vec<Place>>,
}

/// A CDFX file (ASAM CDF 2.x): the values of characteristics, as people read them.
///
/// New values can be put into a file that another tool has made. The rest of it stays as it is.
/// New files can't be made, as the order that they must have isn't public.
///
/// ```no_run
/// # let a2l = canbus_a2l::A2l::open("")?;
/// # let mut memory = canbus_a2l::Image::default();
/// use canbus_a2l::Cdfx;
///
/// let mut file = Cdfx::open("values.cdfx")?;
/// for entry in file.entries() {
///     a2l.write_to(&mut memory, &entry.name, &entry.values)?;
/// }
/// let map = a2l.read_from(&mut memory, "FuelMap")?;
/// file.set("FuelMap", &map)?;
/// file.save("new.cdfx")?;
/// # Ok::<(), canbus_a2l::A2lError>(())
/// ```
#[derive(Debug, Clone)]
pub struct Cdfx {
    text: String,
    entries: Vec<Entry>,
    names: HashMap<String, usize>,
    changes: BTreeMap<usize, (Range<usize>, String)>,
    problems: Vec<Problem>,
}

/// Where a value is in the text.
#[derive(Debug, Clone, PartialEq)]
struct Place {
    range: Range<usize>,
    /// The name of the element, if it has to be written again, as in `<V/>`.
    close: Option<String>,
    is_text: bool,
}

type Read = (Vec<Value>, Vec<Place>);

impl Cdfx {
    /// Reads a file.
    ///
    /// # Errors
    ///
    /// [`A2lError::Io`], and those of [`Cdfx::parse`].
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        let text = String::from_utf8(std::fs::read(path)?);
        let text = text.map_err(|_| A2lError::Unsupported("the file isn't UTF-8".to_owned()))?;
        Self::parse(text)
    }

    /// Reads a text.
    ///
    /// # Errors
    ///
    /// [`A2lError::Invalid`] if it isn't CDFX.
    pub fn parse(text: impl Into<String>) -> Result<Self> {
        let text = text.into();
        let options = ParsingOptions {
            allow_dtd: true,
            ..ParsingOptions::default()
        };
        let document = Document::parse_with_options(&text, options);
        let document = document.map_err(|e| A2lError::Invalid(format!("this isn't XML: {e}")))?;
        let root = document.root_element();
        if root.tag_name().name() != "MSRSW" {
            let name = root.tag_name().name();
            let text = format!("this isn't CDFX: it starts with {name}, and not MSRSW");
            return Err(A2lError::Invalid(text));
        }
        let mut entries: Vec<Entry> = Vec::new();
        let mut names = HashMap::new();
        let mut problems = Vec::new();
        for node in root.descendants().filter(|node| is(*node, "SW-INSTANCE")) {
            // Without a name, it is part of another one.
            let Some(name) = text_of(node, "SHORT-NAME") else {
                continue;
            };
            let entry = if names.contains_key(&name) {
                Err("is there several times".to_owned())
            } else {
                read(node, &name)
            };
            match entry {
                Ok(entry) => {
                    names.insert(name, entries.len());
                    entries.push(entry);
                }
                Err(why) => problems.push(Problem {
                    file: None,
                    line: document.text_pos_at(node.range().start).row as usize,
                    text: format!("{name} {why}"),
                }),
            }
        }
        Ok(Self {
            entries,
            names,
            changes: BTreeMap::new(),
            problems,
            text,
        })
    }

    /// All characteristics that could be read.
    pub fn entries(&self) -> &[Entry] {
        &self.entries
    }

    /// The values of a characteristic.
    ///
    /// # Errors
    ///
    /// [`A2lError::Unknown`] if there are none.
    pub fn entry(&self, name: &str) -> Result<&Entry> {
        let index = self.names.get(name);
        index
            .map(|&i| &self.entries[i])
            .ok_or_else(|| A2lError::Unknown(name.to_owned()))
    }

    /// What couldn't be read.
    pub fn problems(&self) -> &[Problem] {
        &self.problems
    }

    /// Changes the values of a characteristic, and the points of the axes if `values` has them
    /// and they are in the file. There must be as many as before.
    ///
    /// # Errors
    ///
    /// [`A2lError::Unknown`], and [`A2lError::Value`] if they are too few or too many, or a text
    /// is where a number was. Then nothing changes.
    pub fn set(&mut self, name: &str, values: &Values) -> Result<()> {
        let index = self.names.get(name);
        let index = *index.ok_or_else(|| A2lError::Unknown(name.to_owned()))?;
        let entry = &mut self.entries[index];
        let mut pairs = vec![(&entry.places, &values.values)];
        if !values.axes.is_empty() {
            if values.axes.len() != entry.axes.len() {
                let text = format!("{name} has {} axes in the file", entry.axes.len());
                return Err(A2lError::Value(text));
            }
            let axes = entry.axes.iter().zip(&values.axes);
            pairs.extend(axes.filter(|(places, _)| !places.is_empty()));
        }
        let mut changes = Vec::new();
        for (places, values) in pairs {
            if places.len() != values.len() {
                let (old, new) = (places.len(), values.len());
                let text = format!("{name} has {old} values in the file, and not {new}");
                return Err(A2lError::Value(text));
            }
            for (place, value) in places.iter().zip(values) {
                if place.is_text != value.as_str().is_some() {
                    let kind = if place.is_text { "a text" } else { "a number" };
                    let text = format!("{name} has {kind} in the file, and not {value}");
                    return Err(A2lError::Value(text));
                }
                let mut new = match value {
                    // The way of the file to say it
                    Value::Number(number) if !number.is_finite() => String::new(),
                    _ => escape(&value.to_string()),
                };
                if let Some(name) = &place.close {
                    new = format!(">{new}</{name}>");
                }
                changes.push((place.range.start, (place.range.clone(), new)));
            }
        }
        self.changes.extend(changes);
        entry.values.values.clone_from(&values.values);
        for (i, axis) in values.axes.iter().enumerate() {
            if !entry.axes[i].is_empty() {
                entry.values.axes[i].clone_from(axis);
            }
        }
        Ok(())
    }

    /// The text, with all changes.
    pub fn to_xml(&self) -> String {
        let mut text = String::with_capacity(self.text.len());
        let mut end = 0;
        for (range, new) in self.changes.values() {
            text.push_str(&self.text[end..range.start]);
            text.push_str(new);
            end = range.end;
        }
        text.push_str(&self.text[end..]);
        text
    }

    /// Writes a file, with all changes.
    ///
    /// # Errors
    ///
    /// [`A2lError::Io`].
    pub fn save(&self, path: impl AsRef<Path>) -> Result<()> {
        Ok(std::fs::write(path, self.to_xml())?)
    }
}

fn escape(text: &str) -> String {
    let text = text.replace('&', "&amp;").replace('<', "&lt;");
    text.replace('>', "&gt;")
}

fn is(node: Node<'_, '_>, name: &str) -> bool {
    node.is_element() && node.tag_name().name() == name
}

fn child<'a, 'b>(node: Node<'a, 'b>, name: &str) -> Option<Node<'a, 'b>> {
    node.children().find(|node| is(*node, name))
}

/// `None` if it is empty.
fn text_of(node: Node<'_, '_>, name: &str) -> Option<String> {
    let text = child(node, name)?.text()?.trim();
    (!text.is_empty()).then(|| text.to_owned())
}

fn read(node: Node<'_, '_>, name: &str) -> Result<Entry, String> {
    let category = text_of(node, "CATEGORY").unwrap_or_default();
    let content = child(node, "SW-VALUE-CONT");
    let mut groups = Vec::new();
    let (mut values, mut places) = match content.and_then(|node| child(node, "SW-VALUES-PHYS")) {
        Some(node) => read_values(node, &mut groups)?,
        None => return Err("has no values".to_owned()),
    };
    let mut points = Vec::new();
    let mut axes = Vec::new();
    if let Some(node) = child(node, "SW-AXIS-CONTS") {
        for axis in node.children().filter(|node| is(*node, "SW-AXIS-CONT")) {
            let values = child(axis, "SW-VALUES-PHYS");
            let values = values.map(|node| read_values(node, &mut Vec::new()));
            let (values, places) = values.transpose()?.unwrap_or_default();
            points.push(values);
            axes.push(places);
        }
    }
    let fits = match &*category {
        "VALUE" | "DEPENDENT_VALUE" | "BOOLEAN" | "ASCII" => values.len() == 1,
        "VAL_BLK" | "COM_AXIS" | "CURVE_AXIS" | "RES_AXIS" => true,
        "CURVE" => axes.len() == 1 && (points[0].is_empty() || points[0].len() == values.len()),
        "MAP" => {
            let [x, y] = &points[..] else {
                return Err(format!("is a map with {} axes", points.len()));
            };
            if by_column(&groups, x.len(), y.len(), values.len())? {
                let (width, height) = (x.len(), y.len());
                let order = |i| i % width * height + i / width;
                values = (0..values.len())
                    .map(|i| values[order(i)].clone())
                    .collect();
                places = (0..places.len())
                    .map(|i| places[order(i)].clone())
                    .collect();
            }
            true
        }
        _ => return Err(format!("is a {category}, which isn't supported")),
    };
    if !fits {
        return Err(format!("has {} values, for a {category}", values.len()));
    }
    let history = child(node, "SW-CS-HISTORY");
    let newest = history.and_then(|node| child(node, "CS-ENTRY"));
    let unit = content.and_then(|node| text_of(node, "UNIT-DISPLAY-NAME"));
    Ok(Entry {
        name: name.to_owned(),
        category,
        unit: unit.unwrap_or_default(),
        state: newest
            .and_then(|node| text_of(node, "STATE"))
            .unwrap_or_default(),
        values: Values {
            values,
            axes: points,
        },
        places,
        axes,
    })
}

/// Which way the groups of a map go isn't public, so that only their sizes tell it.
fn by_column(groups: &[usize], width: usize, height: usize, count: usize) -> Result<bool, String> {
    if count != width * height {
        return Err(format!(
            "has {count} values, for {width} times {height} points"
        ));
    }
    let are = |number, size| groups.len() == number && groups.iter().all(|n| *n == size);
    match (are(width, height), are(height, width)) {
        (true, false) => Ok(true),
        (false, true) => Ok(false),
        // One value has no direction.
        (true, true) if width == 1 => Ok(false),
        _ => Err(format!(
            "is a map of {width} times {height} points, and the file doesn't tell which way it goes"
        )),
    }
}

/// All values, and how many each group has.
fn read_values(node: Node<'_, '_>, groups: &mut Vec<usize>) -> Result<Read, String> {
    let mut values = Vec::new();
    let mut places = Vec::new();
    for node in node.children().filter(Node::is_element) {
        let is_text = match node.tag_name().name() {
            "V" => false,
            "VT" => true,
            "VG" => {
                if node.descendants().skip(1).any(|node| is(node, "VG")) {
                    return Err("has groups in groups, which aren't supported".to_owned());
                }
                let (more, more_places) = read_values(node, &mut Vec::new())?;
                groups.push(more.len());
                values.extend(more);
                places.extend(more_places);
                continue;
            }
            other => return Err(format!("has values as {other}, which isn't supported")),
        };
        let text = node.text().unwrap_or_default();
        values.push(if is_text {
            Value::Text(text.to_owned())
        } else {
            Value::Number(number(text.trim())?)
        });
        places.push(place(node, is_text));
    }
    Ok((values, places))
}

fn number(text: &str) -> Result<f64, String> {
    if text.is_empty() {
        return Ok(f64::NAN);
    }
    let digits = text.trim_start_matches(['-', '+']).to_ascii_lowercase();
    #[allow(clippy::cast_precision_loss)]
    let number = if let Some(bits) = digits.strip_prefix("0b") {
        let value = u64::from_str_radix(bits, 2).ok().map(|value| value as f64);
        value.map(|value| if text.starts_with('-') { -value } else { value })
    } else if digits.starts_with("0x") {
        int::<i64>(text).map(|value| value as f64)
    } else {
        text.parse().ok()
    };
    number.ok_or_else(|| format!("has the value {text}, which isn't a number"))
}

fn place(node: Node<'_, '_>, is_text: bool) -> Place {
    let inside = node.first_child().zip(node.last_child());
    if let Some((first, last)) = inside {
        return Place {
            range: first.range().start..last.range().end,
            close: None,
            is_text,
        };
    }
    let range = node.range();
    let source = &node.document().input_text()[range.clone()];
    if source.ends_with("/>") {
        let name = source[1..].split(|c: char| c.is_whitespace() || c == '/');
        Place {
            range: range.end - 2..range.end,
            close: Some(name.into_iter().next().unwrap_or_default().to_owned()),
            is_text,
        }
    } else {
        let end = range.start + source.rfind("</").unwrap_or(source.len());
        Place {
            range: end..end,
            close: None,
            is_text,
        }
    }
}
