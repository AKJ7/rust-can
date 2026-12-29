//! [`Layout`]: a message compiled for decoding, and what is wrong with it.

use std::collections::HashMap;
use std::ops::RangeInclusive;

use crate::attributes::{AttributeType, AttributeValue};
use crate::codec::Codec;
use crate::database::Contents;
use crate::error::Problem;
use crate::message::MessageDef;
use crate::signal::Signal;

/// How deep multiplexers can depend on each other.
const MAX_DEPTH: usize = 16;

/// How to decode a message.
#[derive(Debug, Clone)]
pub(crate) struct Layout {
    /// As many as the message has.
    pub(crate) signals: Vec<Compiled>,
    /// Their indices, with multiplexers before what depends on them.
    pub(crate) order: Vec<usize>,
    /// Of the messages in a container.
    pub(crate) contained: Vec<Layout>,
    /// Whether a CAN FD frame has a faster data phase.
    pub(crate) brs: bool,
}

#[derive(Debug, Clone)]
pub(crate) struct Compiled {
    /// `None` if it can't be decoded.
    pub(crate) codec: Option<Codec>,
    /// The multiplexers and the values that they must have, from the first on.
    pub(crate) conditions: Vec<Condition>,
}

type Condition = (Codec, Vec<RangeInclusive<u64>>);

impl Compiled {
    /// Whether the multiplexers say that the signal is there.
    #[inline]
    pub(crate) fn is_active(&self, data: &[u8]) -> bool {
        self.conditions.iter().all(|(codec, values)| {
            let value = codec.selector(data);
            value.is_some_and(|value| values.iter().any(|range| range.contains(&value)))
        })
    }
}

/// Whether no data has both.
fn exclude_each_other(a: &[Condition], b: &[Condition]) -> bool {
    let disjoint = |a: &[RangeInclusive<u64>], b: &[RangeInclusive<u64>]| {
        let overlap = |a: &RangeInclusive<u64>| {
            b.iter()
                .any(|b| a.start() <= b.end() && b.start() <= a.end())
        };
        !a.iter().any(overlap)
    };
    a.iter().any(|(codec, values)| {
        let same = b.iter().filter(|(other, _)| other == codec);
        same.into_iter().any(|(_, others)| disjoint(values, others))
    })
}

impl Layout {
    /// Compiles a message, and adds what is wrong with it.
    pub(crate) fn new(
        message: &MessageDef,
        contents: &Contents,
        mistakes: &mut Vec<Problem>,
    ) -> Self {
        let mut mistake = |text: String| {
            let text = format!("message `{}`: {text}", message.name);
            mistakes.push(Problem::new(None, text));
        };
        let mut names: HashMap<&str, usize> = HashMap::new();
        for (i, signal) in message.signals.iter().enumerate() {
            if names.insert(&signal.name, i).is_some() {
                mistake(format!("there are two signals `{}`", signal.name));
            }
        }
        let length = usize::from(message.length);
        let codecs: Vec<Option<Codec>> = message.signals.iter().map(Codec::new).collect();
        let mut signals = Vec::with_capacity(codecs.len());
        for (signal, codec) in message.signals.iter().zip(&codecs) {
            match codec {
                None => mistake(format!(
                    "the signal `{}` can't have {} bits",
                    signal.name, signal.length
                )),
                Some(codec) if codec.end() > length => {
                    mistake(format!("the signal `{}` doesn't fit into it", signal.name));
                }
                Some(_) => {}
            }
            let conditions = conditions(signal, message, &names, &codecs);
            signals.push(Compiled {
                codec: codec.clone(),
                conditions: conditions.unwrap_or_else(|text| {
                    mistake(text);
                    Vec::new()
                }),
            });
        }
        for (a, b) in overlaps(&signals, length) {
            let names = (&message.signals[a].name, &message.signals[b].name);
            mistake(format!(
                "the signals `{}` and `{}` overlap",
                names.0, names.1
            ));
        }
        let mut order: Vec<usize> = (0..signals.len()).collect();
        order.sort_by_key(|&i| signals[i].conditions.len());
        let contained = message.container.iter().flat_map(|c| &c.messages);
        Self {
            signals,
            order,
            brs: brs(message, contents),
            contained: contained
                .map(|m| Self::new(m, contents, mistakes))
                .collect(),
        }
    }
}

fn conditions(
    signal: &Signal,
    message: &MessageDef,
    names: &HashMap<&str, usize>,
    codecs: &[Option<Codec>],
) -> Result<Vec<Condition>, String> {
    let mut conditions = Vec::new();
    let mut signal = signal;
    while let Some(multiplexer) = &signal.multiplexer {
        let at = names.get(multiplexer.signal.as_str());
        let codec = at.and_then(|&at| Some((at, codecs[at].clone()?)));
        let Some((at, codec)) = codec else {
            return Err(format!(
                "the signal `{}` depends on `{}`, which isn't there",
                signal.name, multiplexer.signal
            ));
        };
        if conditions.len() == MAX_DEPTH {
            return Err(format!(
                "the multiplexers of `{}` go round in circles",
                signal.name
            ));
        }
        conditions.push((codec, multiplexer.values.clone()));
        signal = &message.signals[at];
    }
    conditions.reverse();
    Ok(conditions)
}

/// The signals that have bits in common while both are there.
fn overlaps(signals: &[Compiled], length: usize) -> Vec<(usize, usize)> {
    let mut found = Vec::new();
    // Those with bits in each byte.
    let mut users: Vec<Vec<(usize, u8)>> = vec![Vec::new(); length];
    for (i, signal) in signals.iter().enumerate() {
        let Some(codec) = signal.codec.as_ref().filter(|c| c.end() <= length) else {
            continue;
        };
        let (first, masks) = codec.masks();
        let before = found.len();
        for (users, mask) in users[first..].iter_mut().zip(masks) {
            for &(other, bits) in users.iter() {
                let known = found[before..].contains(&(other, i));
                if bits & mask != 0
                    && !known
                    && !exclude_each_other(&signals[other].conditions, &signal.conditions)
                {
                    found.push((other, i));
                }
            }
            users.push((i, mask));
        }
    }
    found
}

fn brs(message: &MessageDef, contents: &Contents) -> bool {
    let value = contents.message_attribute(message, "CANFD_BRS");
    let as_number = |value: &AttributeValue| match value {
        AttributeValue::Text(text) => {
            // A choice such as `0` or `1`; others go by their place.
            let definition = contents.definition("CANFD_BRS").map(|d| &d.value_type);
            let place = match definition {
                Some(AttributeType::Enum(choices)) => choices.iter().position(|c| c == text),
                _ => None,
            };
            text.parse()
                .ok()
                .or(place.map(|p| if p == 0 { 0.0 } else { 1.0 }))
        }
        _ => value.as_f64(),
    };
    value.and_then(as_number) != Some(0.0)
}
