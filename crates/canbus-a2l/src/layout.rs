//! Record layouts: how characteristics are stored.

use crate::tree::{Block, int};
use crate::value::DataType;

/// Alignments, by what is aligned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Alignments {
    byte: usize,
    word: usize,
    long: usize,
    int64: usize,
    float16: usize,
    float32: usize,
    float64: usize,
}

impl Default for Alignments {
    /// Everything at a multiple of its size.
    fn default() -> Self {
        Self {
            byte: 1,
            word: 2,
            long: 4,
            int64: 8,
            float16: 2,
            float32: 4,
            float64: 8,
        }
    }
}

impl Alignments {
    /// Changes those that a block has.
    pub(crate) fn with(mut self, block: &Block<'_>) -> Self {
        for (keyword, target) in [
            ("ALIGNMENT_BYTE", &mut self.byte),
            ("ALIGNMENT_WORD", &mut self.word),
            ("ALIGNMENT_LONG", &mut self.long),
            ("ALIGNMENT_INT64", &mut self.int64),
            ("ALIGNMENT_FLOAT16_IEEE", &mut self.float16),
            ("ALIGNMENT_FLOAT32_IEEE", &mut self.float32),
            ("ALIGNMENT_FLOAT64_IEEE", &mut self.float64),
        ] {
            if let Some(value) = block.int_after(keyword, 1).filter(|n: &u16| *n > 0) {
                *target = value.into();
            }
        }
        self
    }

    const fn of(self, kind: DataType) -> usize {
        match kind {
            DataType::U8 | DataType::I8 => self.byte,
            DataType::U16 | DataType::I16 => self.word,
            DataType::U32 | DataType::I32 => self.long,
            DataType::U64 | DataType::I64 => self.int64,
            DataType::F16 => self.float16,
            DataType::F32 => self.float32,
            DataType::F64 => self.float64,
        }
    }
}

/// What a part of a layout is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Part {
    /// The values. For maps, whether those of the second axis are next to each other.
    Values { by_column: bool },
    /// The points of an axis, maybe from the last to the first.
    Points { axis: usize, reversed: bool },
    /// How many points of an axis are used.
    Count { axis: usize },
    /// Anything else.
    Other,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Item {
    position: u32,
    pub part: Part,
    pub kind: DataType,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Layout {
    pub items: Vec<Item>,
    /// How many points the axes always have.
    pub fixed: [Option<usize>; 2],
    alignments: Alignments,
}

const AXES: [&str; 2] = ["X", "Y"];

impl Layout {
    pub(crate) fn parse(block: &Block<'_>, alignments: Alignments) -> Result<Self, String> {
        let name = block.text(0).unwrap_or_default();
        let mut layout = Self {
            items: Vec::new(),
            fixed: [None; 2],
            alignments: alignments.with(block),
        };
        let mut i = 1;
        while let Some(keyword) = block.text(i) {
            let axis = keyword.rsplit('_').next();
            let axis = axis.and_then(|letter| AXES.iter().position(|axis| *axis == letter));
            let unknown = || format!("the layout {name} has {keyword}, which isn't supported");
            let kind = |at| {
                let kind = block.text(at).unwrap_or_default();
                DataType::from_name(kind)
                    .ok_or_else(|| format!("the layout {name} has the unknown type {kind}"))
            };
            let (part, kind, len) = match keyword {
                "FNC_VALUES" => {
                    check_direct(name, block.text(i + 4))?;
                    let by_column = match block.text(i + 3) {
                        Some("COLUMN_DIR") => true,
                        Some("ROW_DIR") => false,
                        mode => {
                            let mode = mode.unwrap_or_default();
                            return Err(format!(
                                "the layout {name} has {mode}, which isn't supported"
                            ));
                        }
                    };
                    (Part::Values { by_column }, kind(i + 2)?, 5)
                }
                "AXIS_PTS_X" | "AXIS_PTS_Y" => {
                    check_direct(name, block.text(i + 4))?;
                    let reversed = block.text(i + 3) == Some("INDEX_DECR");
                    let axis = axis.ok_or_else(unknown)?;
                    (Part::Points { axis, reversed }, kind(i + 2)?, 5)
                }
                "NO_AXIS_PTS_X" | "NO_AXIS_PTS_Y" => {
                    let axis = axis.ok_or_else(unknown)?;
                    (Part::Count { axis }, kind(i + 2)?, 3)
                }
                "FIX_NO_AXIS_PTS_X" | "FIX_NO_AXIS_PTS_Y" => {
                    let count = block.int(i + 1).map(|n: u16| n.into());
                    layout.fixed[axis.ok_or_else(unknown)?] = count;
                    i += 2;
                    continue;
                }
                "RESERVED" => {
                    let kind = match block.text(i + 2) {
                        Some("BYTE") => DataType::U8,
                        Some("WORD") => DataType::U16,
                        Some("LONG") => DataType::U32,
                        _ => return Err(unknown()),
                    };
                    (Part::Other, kind, 3)
                }
                _ if keyword.starts_with("ALIGNMENT_") => {
                    i += 2;
                    continue;
                }
                "STATIC_RECORD_LAYOUT" | "STATIC_ADDRESS_OFFSETS" => {
                    // Everything is where it would be with the most points.
                    return Err(unknown());
                }
                "IDENTIFICATION" => (Part::Other, kind(i + 2)?, 3),
                _ if ["RIP_ADDR_", "OFFSET_", "SHIFT_OP_", "DIST_OP_", "SRC_ADDR_"]
                    .iter()
                    .any(|start| keyword.starts_with(start)) =>
                {
                    (Part::Other, kind(i + 2)?, 3)
                }
                _ => return Err(unknown()),
            };
            let position = block.text(i + 1).and_then(int);
            let position = position.ok_or_else(|| format!("the layout {name} is incomplete"))?;
            layout.items.push(Item {
                position,
                part,
                kind,
            });
            i += len;
        }
        layout.items.sort_by_key(|item| item.position);
        Ok(layout)
    }

    pub(crate) fn values(&self) -> Option<&Item> {
        let mut items = self.items.iter();
        items.find(|item| matches!(item.part, Part::Values { .. }))
    }

    pub(crate) fn points(&self, axis: usize) -> Option<&Item> {
        let mut items = self.items.iter();
        items.find(|item| matches!(item.part, Part::Points { axis: a, .. } if a == axis))
    }

    /// Where an item starts, if the ones before it end at `end`.
    pub(crate) const fn align(&self, end: usize, kind: DataType) -> usize {
        end.next_multiple_of(self.alignments.of(kind))
    }
}

fn check_direct(name: &str, mode: Option<&str>) -> Result<(), String> {
    match mode {
        Some("DIRECT") => Ok(()),
        _ => Err(format!(
            "the layout {name} has pointers, which aren't supported"
        )),
    }
}
