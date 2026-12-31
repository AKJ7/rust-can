//! [`A2l`]: what a file says.

use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

use crate::conversion::Conversion;
use crate::error::{A2lError, Problem, Result};
use crate::interface::{CcpSettings, XcpSettings};
use crate::layout::{Alignments, Item, Layout, Part};
use crate::tree::{Block, Source, Tree, number, sources};
use crate::value::{DataType, Value};

/// Something that a control unit computes, and that can be read while it runs.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Measurement {
    /// Its name.
    pub name: String,
    /// What it is.
    pub description: String,
    /// Where it is. Some have none, as they aren't in the memory.
    pub address: Option<u32>,
    /// The address extension.
    pub extension: u8,
    /// How it is stored.
    pub data_type: DataType,
    /// The bits that belong to it, if not all.
    pub bit_mask: Option<u64>,
    /// Whether the high byte is first, if the file says it.
    pub big_endian: Option<bool>,
    /// The size of each dimension, for an array. The last one is next to each other.
    pub shape: Vec<usize>,
    /// What it means.
    pub conversion: Arc<Conversion>,
    /// Its unit.
    pub unit: String,
    /// The lowest and highest value.
    pub limits: (f64, f64),
    /// Whether it can also be written.
    pub writable: bool,
    /// The events at which it can be measured, with the usual one first. Empty if the file
    /// doesn't say.
    pub events: Vec<u16>,
}

impl Measurement {
    /// How many values it has.
    pub fn count(&self) -> usize {
        self.shape.iter().product()
    }

    /// Its size in the memory, in bytes.
    pub fn size(&self) -> usize {
        self.data_type.size() * self.count()
    }

    /// Reads its first value from bytes. `big_endian` is used if the file doesn't say.
    ///
    /// # Errors
    ///
    /// [`A2lError::Value`] if there are too few bytes, or no result for them.
    pub fn value(&self, bytes: &[u8], big_endian: bool) -> Result<Value> {
        let big_endian = self.big_endian.unwrap_or(big_endian);
        let stored = self.data_type.decode(bytes, big_endian, self.bit_mask);
        let stored = stored.ok_or_else(|| {
            A2lError::Value(format!("{} has {} bytes", self.name, self.data_type.size()))
        })?;
        self.conversion.physical(stored)
    }

    /// Reads all its values from bytes, or many of them one after the other, such as those of a
    /// measurement.
    ///
    /// # Errors
    ///
    /// [`A2lError::Value`] if there is no result for one of them.
    pub fn values(&self, bytes: &[u8], big_endian: bool) -> Result<Vec<Value>> {
        let each = bytes.chunks_exact(self.data_type.size());
        each.map(|bytes| self.value(bytes, big_endian)).collect()
    }
}

/// What kind of characteristic it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Kind {
    /// One value.
    Value,
    /// Several values.
    Block,
    /// A text.
    Text,
    /// Values along an axis.
    Curve,
    /// Values along two axes.
    Map,
    /// The points of an axis that others share: `AXIS_PTS`.
    Axis,
    /// Something this crate can't read, such as with more than two axes.
    Other,
}

/// Where the points of an axis are.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum AxisKind {
    /// With the values.
    Standard,
    /// These, as stored.
    Fixed(Vec<f64>),
    /// In another characteristic of this name.
    Shared(String),
}

/// An axis of a curve or map.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Axis {
    /// Where its points are.
    pub kind: AxisKind,
    /// The measurement that goes along it. May be `NO_INPUT_QUANTITY`.
    pub input: String,
    /// What the points mean.
    pub conversion: Arc<Conversion>,
    /// Their unit.
    pub unit: String,
    /// How many there are at most.
    pub max_points: usize,
    /// The lowest and highest point.
    pub limits: (f64, f64),
}

/// Something that can be calibrated.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Characteristic {
    /// Its name.
    pub name: String,
    /// What it is.
    pub description: String,
    /// What kind it is.
    pub kind: Kind,
    /// Where it is.
    pub address: u32,
    /// The address extension.
    pub extension: u8,
    /// The bits that belong to it, if not all.
    pub bit_mask: Option<u64>,
    /// Whether the high byte is first, if the file says it.
    pub big_endian: Option<bool>,
    /// What the values mean.
    pub conversion: Arc<Conversion>,
    /// Their unit.
    pub unit: String,
    /// The lowest and highest value.
    pub limits: (f64, f64),
    /// The size of each dimension of a block, or the longest text.
    pub shape: Vec<usize>,
    /// The axes of a curve or map: first the one along which it is wide.
    pub axes: Vec<Axis>,
    /// Whether it must not be written.
    pub read_only: bool,
    pub(crate) max_points: usize,
    /// Or why it can't be used.
    pub(crate) layout: std::result::Result<Arc<Layout>, String>,
}

/// What an A2L file says.
///
/// Everything that has a mistake, or that this crate doesn't know, is in [`A2l::problems`], and
/// the rest can be used.
#[derive(Debug, Clone, Default)]
pub struct A2l {
    pub(crate) project: String,
    pub(crate) module: String,
    pub(crate) big_endian: Option<bool>,
    pub(crate) epk: Option<(String, Option<u32>)>,
    pub(crate) xcp: Option<XcpSettings>,
    pub(crate) ccp: Option<CcpSettings>,
    measurements: Vec<Measurement>,
    characteristics: Vec<Characteristic>,
    measurement_names: HashMap<String, usize>,
    characteristic_names: HashMap<String, usize>,
    problems: Vec<Problem>,
}

impl A2l {
    /// Reads a file and those that it includes.
    ///
    /// # Errors
    ///
    /// [`A2lError::Io`] if it can't be read, and [`A2lError::Invalid`] if it isn't an A2L file.
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let source = Source::new(Some(path), &std::fs::read(path)?);
        let (sources, problems) = sources(source);
        Self::read(&sources, problems)
    }

    /// Reads a text. Files that it includes are left out.
    ///
    /// # Errors
    ///
    /// [`A2lError::Invalid`] if it isn't an A2L file.
    pub fn parse(text: &str) -> Result<Self> {
        Self::read(&[Source::new(None, text.as_bytes())], Vec::new())
    }

    fn read(sources: &[Source], problems: Vec<Problem>) -> Result<Self> {
        let mut tree = Tree::parse(sources, problems)?;
        let root = std::mem::replace(&mut tree.root, Block::empty());
        let version = root.after("ASAP2_VERSION", 0).unwrap_or_default();
        let part = |i: usize| version.get(i).and_then(|token| token.text.parse().ok());
        let version: (u32, u32) = (part(0).unwrap_or(1), part(1).unwrap_or(60));
        // Some files are only the inside of a project or module.
        let project = root.find("PROJECT").unwrap_or(&root);
        let Some(module) = project.find("MODULE") else {
            return Err(A2lError::Invalid("the file has no MODULE".to_owned()));
        };
        if project.all("MODULE").count() > 1 {
            tree.problem(module.place(), "only the first of several modules is read");
        }
        let mut reader = Reader {
            tree,
            alignments: Alignments::default(),
            conversions: HashMap::new(),
            layouts: HashMap::new(),
            a2l: Self {
                project: project.text(0).unwrap_or_default().to_owned(),
                module: module.text(0).unwrap_or_default().to_owned(),
                ..Self::default()
            },
        };
        reader.module(module, version < (1, 60));
        let mut a2l = reader.a2l;
        a2l.problems = reader.tree.problems;
        Ok(a2l)
    }

    /// The name of the project.
    pub fn project(&self) -> &str {
        &self.project
    }

    /// The name of the module.
    pub fn module(&self) -> &str {
        &self.module
    }

    /// Whether numbers have their high byte first, if the file says it.
    pub const fn big_endian(&self) -> Option<bool> {
        self.big_endian
    }

    /// The text that says which program the file belongs to, and where it is in the memory.
    pub fn epk(&self) -> Option<(&str, Option<u32>)> {
        self.epk.as_ref().map(|(text, address)| (&**text, *address))
    }

    /// How to reach the control unit by XCP.
    pub const fn xcp(&self) -> Option<&XcpSettings> {
        self.xcp.as_ref()
    }

    /// How to reach the control unit by CCP.
    pub const fn ccp(&self) -> Option<&CcpSettings> {
        self.ccp.as_ref()
    }

    /// Everything that can be measured.
    pub fn measurements(&self) -> &[Measurement] {
        &self.measurements
    }

    /// Everything that can be calibrated, with the axes that are shared.
    pub fn characteristics(&self) -> &[Characteristic] {
        &self.characteristics
    }

    /// A measurement by its name.
    ///
    /// # Errors
    ///
    /// [`A2lError::Unknown`] if there is none.
    pub fn measurement(&self, name: &str) -> Result<&Measurement> {
        let index = self.measurement_names.get(name);
        index
            .map(|&i| &self.measurements[i])
            .ok_or_else(|| A2lError::Unknown(name.to_owned()))
    }

    /// A characteristic by its name.
    ///
    /// # Errors
    ///
    /// [`A2lError::Unknown`] if there is none.
    pub fn characteristic(&self, name: &str) -> Result<&Characteristic> {
        let index = self.characteristic_names.get(name);
        index
            .map(|&i| &self.characteristics[i])
            .ok_or_else(|| A2lError::Unknown(name.to_owned()))
    }

    /// What was left out when reading the file.
    pub fn problems(&self) -> &[Problem] {
        &self.problems
    }
}

struct Reader<'a> {
    tree: Tree<'a>,
    alignments: Alignments,
    conversions: HashMap<String, Arc<Conversion>>,
    layouts: HashMap<String, std::result::Result<Arc<Layout>, String>>,
    a2l: A2l,
}

impl Reader<'_> {
    fn module(&mut self, module: &Block<'_>, old: bool) {
        if let Some(common) = module.find("MOD_COMMON") {
            self.alignments = Alignments::default().with(common);
            self.a2l.big_endian = self.byte_order(common, 1);
        }
        if let Some(parameters) = module.find("MOD_PAR") {
            if let Some(text) = parameters.text_after("EPK", 1) {
                let address = parameters.int_after("ADDR_EPK", 1);
                self.a2l.epk = Some((text.to_owned(), address));
            }
        }
        for interface in module.all("IF_DATA") {
            match interface.text(0) {
                Some("XCP" | "XCPplus") if self.a2l.xcp.is_none() => {
                    self.a2l.xcp = Some(XcpSettings::parse(interface));
                }
                Some("ASAP1B_CCP") if self.a2l.ccp.is_none() => {
                    self.a2l.ccp = Some(CcpSettings::parse(interface));
                }
                _ => {}
            }
        }
        let tables = module.blocks.iter().filter(|block| {
            matches!(
                &*block.kind,
                "COMPU_TAB" | "COMPU_VTAB" | "COMPU_VTAB_RANGE"
            )
        });
        let tables = tables.filter_map(|block| Some((block.text(0)?, block)));
        let tables: HashMap<&str, &Block<'_>> = tables.collect();
        for block in module.all("COMPU_METHOD") {
            let conversion = Conversion::parse(block, &tables, old);
            if let crate::ConversionKind::Unsupported(why) = &conversion.kind {
                self.tree.problem(block.place(), why);
            }
            self.conversions
                .insert(conversion.name.clone(), Arc::new(conversion));
        }
        for block in module.all("RECORD_LAYOUT") {
            let layout = Layout::parse(block, self.alignments).map(Arc::new);
            let name = block.text(0).unwrap_or_default().to_owned();
            self.layouts.insert(name, layout);
        }
        for block in &module.blocks {
            let result = match &*block.kind {
                "MEASUREMENT" => self.measurement(block),
                "CHARACTERISTIC" => self.characteristic(block),
                "AXIS_PTS" => self.axis_points(block),
                "INSTANCE" | "BLOB" => Err(format!(
                    "{} is a {}, which isn't supported",
                    block.text(0).unwrap_or_default(),
                    block.kind
                )),
                _ => Ok(()),
            };
            if let Err(why) = result {
                self.tree.problem(block.place(), why);
            }
        }
    }

    fn byte_order(&mut self, block: &Block<'_>, skip: usize) -> Option<bool> {
        match block.text_after("BYTE_ORDER", skip)? {
            "MSB_FIRST" => Some(true),
            "MSB_LAST" => Some(false),
            other => {
                // The standard had LITTLE_ENDIAN and BIG_ENDIAN the wrong way round once.
                let text = format!("the byte order {other} isn't clear, and is ignored");
                self.tree.problem(block.place(), text);
                None
            }
        }
    }

    fn conversion(&self, name: &str) -> Arc<Conversion> {
        match self.conversions.get(name) {
            Some(conversion) => Arc::clone(conversion),
            None if name == "NO_COMPU_METHOD" => Arc::new(Conversion::identical()),
            None => {
                let why = format!("there is no conversion {name}");
                Arc::new(Conversion::unsupported(name, why))
            }
        }
    }

    fn measurement(&mut self, block: &Block<'_>) -> std::result::Result<(), String> {
        let name = block.text(0).unwrap_or_default().to_owned();
        let kind = block.text(2).unwrap_or_default();
        let data_type = DataType::from_name(kind)
            .ok_or_else(|| format!("{name} has the unknown type {kind:?}"))?;
        let conversion = self.conversion(block.text(3).unwrap_or_default());
        let skip = 8;
        let measurement = Measurement {
            description: block.text(1).unwrap_or_default().to_owned(),
            address: block.int_after("ECU_ADDRESS", skip),
            extension: extension(block, skip),
            data_type,
            bit_mask: block.int_after("BIT_MASK", skip).filter(|mask| *mask != 0),
            big_endian: self.byte_order(block, skip),
            shape: shape(block, "ARRAY_SIZE", skip)
                .ok_or_else(|| format!("{name} has impossible dimensions"))?,
            unit: unit(block, &conversion, skip),
            conversion,
            limits: limits(block, 6).ok_or_else(|| format!("{name} is incomplete"))?,
            writable: block.has("READ_WRITE", skip),
            events: events(block),
            name,
        };
        let index = self.a2l.measurements.len();
        let names = &mut self.a2l.measurement_names;
        if names.contains_key(&measurement.name) {
            return Err(format!("there are several {}", measurement.name));
        }
        names.insert(measurement.name.clone(), index);
        self.a2l.measurements.push(measurement);
        Ok(())
    }

    fn layout(&self, name: &str) -> std::result::Result<Arc<Layout>, String> {
        match self.layouts.get(name) {
            Some(layout) => layout.clone(),
            None => Err(format!("there is no layout {name}")),
        }
    }

    fn characteristic(&mut self, block: &Block<'_>) -> std::result::Result<(), String> {
        let name = block.text(0).unwrap_or_default().to_owned();
        let (kind, dimensions) = match block.text(2).unwrap_or_default() {
            "VALUE" => (Kind::Value, 0),
            "VAL_BLK" => (Kind::Block, 0),
            "ASCII" => (Kind::Text, 0),
            "CURVE" => (Kind::Curve, 1),
            "MAP" => (Kind::Map, 2),
            _ => (Kind::Other, 0),
        };
        let mut layout = self.layout(block.text(4).unwrap_or_default());
        if kind == Kind::Other {
            layout = Err("this kind isn't supported".to_owned());
        }
        let conversion = self.conversion(block.text(6).unwrap_or_default());
        let skip = 9;
        let mut found = Vec::new();
        for block in block.all("AXIS_DESCR") {
            match self.axis(block) {
                Ok(axis) => found.push(axis),
                Err(why) => layout = Err(why),
            }
        }
        if layout.is_ok() && found.len() != dimensions && kind != Kind::Other {
            layout = Err(format!("it has {} axes", found.len()));
        }
        if layout
            .as_ref()
            .is_ok_and(|layout| layout.values().is_none())
        {
            layout = Err("its layout has no values".to_owned());
        }
        let characteristic = Characteristic {
            description: block.text(1).unwrap_or_default().to_owned(),
            kind,
            address: block
                .int(3)
                .ok_or_else(|| format!("{name} has no address"))?,
            extension: extension(block, skip),
            bit_mask: block.int_after("BIT_MASK", skip).filter(|mask| *mask != 0),
            big_endian: self.byte_order(block, skip),
            unit: unit(block, &conversion, skip),
            conversion,
            limits: limits(block, 7).ok_or_else(|| format!("{name} is incomplete"))?,
            shape: shape(block, "NUMBER", skip)
                .ok_or_else(|| format!("{name} has impossible dimensions"))?,
            axes: found,
            read_only: block.has("READ_ONLY", skip),
            max_points: 0,
            layout,
            name,
        };
        self.add(characteristic)
    }

    fn axis_points(&mut self, block: &Block<'_>) -> std::result::Result<(), String> {
        let name = block.text(0).unwrap_or_default().to_owned();
        let mut layout = self.layout(block.text(4).unwrap_or_default());
        if layout
            .as_ref()
            .is_ok_and(|layout| layout.points(0).is_none())
        {
            layout = Err("its layout has no points".to_owned());
        }
        let conversion = self.conversion(block.text(6).unwrap_or_default());
        let skip = 10;
        let characteristic = Characteristic {
            description: block.text(1).unwrap_or_default().to_owned(),
            kind: Kind::Axis,
            address: block
                .int(2)
                .ok_or_else(|| format!("{name} has no address"))?,
            extension: extension(block, skip),
            bit_mask: None,
            big_endian: self.byte_order(block, skip),
            unit: unit(block, &conversion, skip),
            conversion,
            limits: limits(block, 8).ok_or_else(|| format!("{name} is incomplete"))?,
            shape: Vec::new(),
            axes: Vec::new(),
            read_only: block.has("READ_ONLY", skip),
            max_points: block.int::<u16>(7).unwrap_or(0).into(),
            layout,
            name,
        };
        self.add(characteristic)
    }

    fn add(&mut self, characteristic: Characteristic) -> std::result::Result<(), String> {
        let name = &characteristic.name;
        let problem = match &characteristic.layout {
            Err(why) => Some(format!("{name} can't be used: {why}")),
            Ok(_) => None,
        };
        let names = &mut self.a2l.characteristic_names;
        if names.contains_key(name) {
            return Err(format!("there are several {name}"));
        }
        names.insert(name.clone(), self.a2l.characteristics.len());
        self.a2l.characteristics.push(characteristic);
        problem.map_or(Ok(()), Err)
    }

    fn axis(&mut self, block: &Block<'_>) -> std::result::Result<Axis, String> {
        let skip = 6;
        let reference = |keyword| {
            let name = block.text_after(keyword, skip);
            name.map(|name| AxisKind::Shared(name.to_owned()))
                .ok_or_else(|| format!("an axis has no {keyword}"))
        };
        let kind = match block.text(0).unwrap_or_default() {
            "STD_AXIS" => AxisKind::Standard,
            "COM_AXIS" => reference("AXIS_PTS_REF")?,
            "CURVE_AXIS" => reference("CURVE_AXIS_REF")?,
            "FIX_AXIS" => AxisKind::Fixed(fixed_points(block, skip)?),
            other => return Err(format!("an axis is a {other}, which isn't supported")),
        };
        if block.text_after("DEPOSIT", skip) == Some("DIFFERENCE") {
            return Err("an axis has differences, which aren't supported".to_owned());
        }
        let conversion = self.conversion(block.text(2).unwrap_or_default());
        Ok(Axis {
            kind,
            input: block.text(1).unwrap_or_default().to_owned(),
            unit: unit(block, &conversion, skip),
            conversion,
            max_points: block.int::<u16>(3).unwrap_or(0).into(),
            limits: limits(block, 4).ok_or("an axis is incomplete")?,
        })
    }
}

fn fixed_points(block: &Block<'_>, skip: usize) -> std::result::Result<Vec<f64>, String> {
    if let Some(list) = block.find("FIX_AXIS_PAR_LIST") {
        let points = list.tokens.iter().map(|token| number(&token.text));
        let points: Option<Vec<f64>> = points.collect();
        return points.ok_or_else(|| "a fixed axis has something other than numbers".to_owned());
    }
    let (numbers, distance) = match block.numbers_after("FIX_AXIS_PAR", skip) {
        numbers if !numbers.is_empty() => {
            let distance = numbers.get(1).map(|shift| 2_f64.powf(*shift));
            (numbers, distance)
        }
        _ => {
            let numbers = block.numbers_after("FIX_AXIS_PAR_DIST", skip);
            let distance = numbers.get(1).copied();
            (numbers, distance)
        }
    };
    let (Some(&[first, _, count]), Some(distance)) = (numbers.first_chunk(), distance) else {
        return Err("a fixed axis has no points".to_owned());
    };
    if !(0.0..=65535.0).contains(&count) {
        return Err("a fixed axis has too many points".to_owned());
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // checked
    let count = count as u16;
    Ok((0..count)
        .map(|i| first + distance * f64::from(i))
        .collect())
}

fn limits(block: &Block<'_>, at: usize) -> Option<(f64, f64)> {
    Some((block.float(at)?, block.float(at + 1)?))
}

fn extension(block: &Block<'_>, skip: usize) -> u8 {
    // It is a signed number in the file.
    let extension: Option<i32> = block.int_after("ECU_ADDRESS_EXTENSION", skip);
    extension.map_or(0, |extension| extension.to_le_bytes()[0])
}

fn unit(block: &Block<'_>, conversion: &Conversion, skip: usize) -> String {
    let unit = block.text_after("PHYS_UNIT", skip);
    unit.unwrap_or(&conversion.unit).to_owned()
}

/// Empty for a single value. `None` if it can't be.
fn shape(block: &Block<'_>, old: &str, skip: usize) -> Option<Vec<usize>> {
    let mut sizes = block.numbers_after("MATRIX_DIM", skip);
    if sizes.is_empty() {
        sizes = block.numbers_after(old, skip);
        sizes.truncate(1);
    }
    let mut shape = Vec::new();
    let mut count = 1_usize;
    for size in sizes {
        if !(1.0..=16_777_216.0).contains(&size) {
            return None;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // checked
        let size = size as usize;
        count = count.checked_mul(size).filter(|count| *count <= 1 << 24)?;
        shape.push(size);
    }
    // Old files always have three, most of them 1.
    while shape.last() == Some(&1) {
        shape.pop();
    }
    Some(shape)
}

/// The events of `IF_DATA XCP`.
fn events(block: &Block<'_>) -> Vec<u16> {
    let mut found = Vec::new();
    for data in block.all("IF_DATA") {
        if !matches!(data.text(0), Some("XCP" | "XCPplus")) {
            continue;
        }
        let Some(events) = data.find("DAQ_EVENT") else {
            continue;
        };
        let lists = [
            events.find("DEFAULT_EVENT_LIST"),
            events.find("AVAILABLE_EVENT_LIST"),
            Some(events),
        ];
        for list in lists.into_iter().flatten() {
            for pair in list.tokens.windows(2) {
                let event = crate::tree::int(&pair[1].text);
                if let Some(event) = event.filter(|_| pair[0].text == "EVENT") {
                    if !found.contains(&event) {
                        found.push(event);
                    }
                }
            }
        }
    }
    found
}

/// Where the parts of a characteristic are.
pub(crate) type Places = Vec<(usize, Item)>;

/// How many elements an item has, with these numbers of points.
pub(crate) fn elements(item: &Item, points: [usize; 2], values: usize) -> usize {
    match item.part {
        Part::Values { .. } => values,
        Part::Points { axis, .. } => points[axis],
        Part::Count { .. } | Part::Other => 1,
    }
}
