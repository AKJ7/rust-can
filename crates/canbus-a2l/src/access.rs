//! Reading and writing characteristics in a memory.

use crate::conversion::Conversion;
use crate::error::{A2lError, Result};
use crate::layout::{Item, Part};
use crate::model::{A2l, AxisKind, Characteristic, Kind, Measurement, Places, elements};
use crate::value::Value;

/// The result of a [`Memory`].
pub type MemoryResult<T> = std::result::Result<T, Box<dyn std::error::Error + Send + Sync>>;

/// Memory of a control unit, or a copy of it.
pub trait Memory {
    /// Reads `len` bytes.
    ///
    /// # Errors
    ///
    /// If that isn't possible.
    fn read(&mut self, address: u32, extension: u8, len: usize) -> MemoryResult<Vec<u8>>;

    /// Writes these bytes.
    ///
    /// # Errors
    ///
    /// If that isn't possible.
    fn write(&mut self, address: u32, extension: u8, data: &[u8]) -> MemoryResult<()>;

    /// How many bytes an address has.
    fn granularity(&self) -> usize {
        1
    }

    /// Whether numbers have their high byte first, if the A2L file doesn't say.
    fn big_endian(&self) -> bool {
        false
    }
}

/// A copy of memory, for example from a file with a program.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Image {
    parts: Vec<(u32, Vec<u8>)>,
}

impl Image {
    /// These parts: where each starts, and its bytes.
    pub fn new(parts: impl IntoIterator<Item = (u32, Vec<u8>)>) -> Self {
        Self {
            parts: parts.into_iter().collect(),
        }
    }

    /// The parts, with what was written.
    pub fn parts(&self) -> &[(u32, Vec<u8>)] {
        &self.parts
    }

    fn find(&mut self, address: u32, len: usize) -> MemoryResult<&mut [u8]> {
        let mut parts = self.parts.iter_mut();
        let found = parts.find_map(|(start, data)| {
            let at = usize::try_from(address.checked_sub(*start)?).ok()?;
            data.get_mut(at..at.checked_add(len)?)
        });
        found.ok_or_else(|| format!("there are no {len} bytes at {address:#X}").into())
    }
}

impl Memory for Image {
    fn read(&mut self, address: u32, _: u8, len: usize) -> MemoryResult<Vec<u8>> {
        self.find(address, len).map(|data| data.to_vec())
    }

    fn write(&mut self, address: u32, _: u8, data: &[u8]) -> MemoryResult<()> {
        self.find(address, data.len())?.copy_from_slice(data);
        Ok(())
    }
}

/// The values of a characteristic or measurement.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct Values {
    /// The values. Those of a map are row by row: the first axis goes along a row, so the value
    /// at the points `x` and `y` is `values[y * axes[0].len() + x]`. A text is one value.
    pub values: Vec<Value>,
    /// The points of each axis.
    pub axes: Vec<Vec<Value>>,
}

impl Values {
    /// Without axes, or to leave them as they are.
    pub fn new<V: Into<Value>>(values: impl IntoIterator<Item = V>) -> Self {
        Self {
            values: values.into_iter().map(Into::into).collect(),
            axes: Vec::new(),
        }
    }

    /// With the points of the axes.
    #[must_use]
    pub fn with_axes(mut self, axes: impl IntoIterator<Item = Vec<Value>>) -> Self {
        self.axes = axes.into_iter().collect();
        self
    }
}

/// How often an axis can be in another characteristic, which again has one.
const MAX_DEPTH: u32 = 4;

struct Plan {
    places: Places,
    points: [usize; 2],
    values: usize,
    size: usize,
    big_endian: bool,
}

impl A2l {
    /// Reads a characteristic, or a measurement if there is none of this name.
    ///
    /// # Errors
    ///
    /// [`A2lError::Unknown`], [`A2lError::Unsupported`] if this crate can't read it,
    /// [`A2lError::Memory`], and [`A2lError::Value`] if its bytes mean nothing.
    pub fn read_from(&self, memory: &mut dyn Memory, name: &str) -> Result<Values> {
        match self.characteristic(name) {
            Ok(characteristic) => self.read_one(memory, characteristic, 0),
            Err(_) => self.read_measurement(memory, self.measurement(name)?),
        }
    }

    /// Writes a characteristic, or a measurement if there is none of this name. If there are
    /// axes in `values`, their points are written too, if they are next to the values. Those of
    /// others are written by the name of these.
    ///
    /// Nothing is written if a value is wrong. The number of points can't be changed.
    ///
    /// # Errors
    ///
    /// Those of [`A2l::read_from`], and [`A2lError::Value`] if a value is outside of the limits, or
    /// there are too few or too many.
    pub fn write_to(&self, memory: &mut dyn Memory, name: &str, values: &Values) -> Result<()> {
        match self.characteristic(name) {
            Ok(characteristic) => self.write_one(memory, characteristic, values),
            Err(_) => self.write_measurement(memory, self.measurement(name)?, values),
        }
    }

    fn order(&self, own: Option<bool>, memory: &dyn Memory) -> bool {
        own.or(self.big_endian)
            .unwrap_or_else(|| memory.big_endian())
    }

    fn read_measurement(&self, memory: &mut dyn Memory, m: &Measurement) -> Result<Values> {
        let big_endian = self.order(m.big_endian, memory);
        let address = address_of(m)?;
        let bytes = memory.read(address, m.extension, m.size());
        let bytes = exact(bytes, m.size())?;
        Ok(Values {
            values: m.values(&bytes, big_endian)?,
            axes: Vec::new(),
        })
    }

    fn write_measurement(
        &self,
        memory: &mut dyn Memory,
        m: &Measurement,
        values: &Values,
    ) -> Result<()> {
        if !m.writable {
            return Err(A2lError::Value(format!("{} can only be read", m.name)));
        }
        check_count(&m.name, values.values.len(), m.count())?;
        let big_endian = self.order(m.big_endian, memory);
        let address = address_of(m)?;
        let mut bytes = exact(memory.read(address, m.extension, m.size()), m.size())?;
        for (value, target) in values
            .values
            .iter()
            .zip(bytes.chunks_exact_mut(m.data_type.size()))
        {
            let stored = to_stored(&m.name, &m.conversion, m.limits, value)?;
            let new = m.data_type.encode(stored, big_endian, m.bit_mask, target)?;
            target.copy_from_slice(&new);
        }
        let written = memory.write(address, m.extension, &bytes);
        written.map_err(A2lError::Memory)
    }

    /// Finds out where everything is, for which the numbers of points are read.
    fn plan(&self, memory: &mut dyn Memory, c: &Characteristic, depth: u32) -> Result<Plan> {
        let layout = c
            .layout
            .as_ref()
            .map_err(|why| A2lError::Unsupported(format!("{} can't be used: {why}", c.name)))?;
        let big_endian = self.order(c.big_endian, memory);
        let mut points = [1; 2];
        let mut stored = [false; 2];
        if c.kind == Kind::Axis {
            points[0] = layout.fixed[0].unwrap_or(c.max_points);
            stored[0] = true;
        }
        for (i, axis) in c.axes.iter().enumerate() {
            points[i] = match &axis.kind {
                AxisKind::Fixed(fixed) => fixed.len(),
                AxisKind::Shared(name) => self.shared(memory, name, depth)?.len(),
                AxisKind::Standard => {
                    stored[i] = true;
                    layout.fixed[i].unwrap_or(axis.max_points)
                }
            };
        }
        let most = points;
        let shape: usize = c.shape.iter().product();
        let mut places = Vec::new();
        let mut end = 0;
        for item in &layout.items {
            let start = layout.align(end, item.kind);
            places.push((start, *item));
            if let Part::Count { axis } = item.part {
                if stored[axis] {
                    let bytes = read_part(memory, c, start, item.kind.size())?;
                    let count = item.kind.decode(&bytes, big_endian, None).unwrap_or(0.0);
                    #[allow(clippy::cast_precision_loss)]
                    if !(0.0..=most[axis] as f64).contains(&count) {
                        let name = &c.name;
                        let text = format!("{name} has {count} points, of at most {}", most[axis]);
                        return Err(A2lError::Value(text));
                    }
                    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // checked
                    {
                        points[axis] = count as usize;
                    }
                }
            }
            end = start + item.kind.size() * elements(item, points, shape * points[0] * points[1]);
        }
        Ok(Plan {
            places,
            points,
            values: shape * points[0] * points[1],
            size: end,
            big_endian,
        })
    }

    fn shared(&self, memory: &mut dyn Memory, name: &str, depth: u32) -> Result<Vec<Value>> {
        if depth >= MAX_DEPTH {
            return Err(A2lError::Unsupported(format!("{name} is its own axis")));
        }
        let axis = self.characteristic(name)?;
        Ok(self.read_one(memory, axis, depth + 1)?.values)
    }

    fn read_one(&self, memory: &mut dyn Memory, c: &Characteristic, depth: u32) -> Result<Values> {
        let plan = self.plan(memory, c, depth)?;
        let bytes = read_part(memory, c, 0, plan.size)?;
        let mut result = Values::default();
        for (i, axis) in c.axes.iter().enumerate() {
            result.axes.push(match &axis.kind {
                AxisKind::Shared(name) => self.shared(memory, name, depth)?,
                AxisKind::Fixed(points) => points
                    .iter()
                    .map(|&point| axis.conversion.physical(point))
                    .collect::<Result<_>>()?,
                AxisKind::Standard => points_of(&plan, i, &bytes, &axis.conversion)?,
            });
        }
        if c.kind == Kind::Axis {
            result.values = points_of(&plan, 0, &bytes, &c.conversion)?;
            return Ok(result);
        }
        let Some((start, item)) = place(&plan, |part| matches!(part, Part::Values { .. })) else {
            return Err(missing(c));
        };
        if c.kind == Kind::Text {
            let text = bytes[start..].iter().take(plan.values);
            let text = text.take_while(|byte| **byte != 0);
            let text = text.map(|&byte| char::from(byte)).collect();
            result.values = vec![Value::Text(text)];
            return Ok(result);
        }
        for i in 0..plan.values {
            let at = start + item.kind.size() * position(&item, i, plan.points);
            let stored = item.kind.decode(&bytes[at..], plan.big_endian, c.bit_mask);
            let stored = stored.ok_or_else(|| missing(c))?;
            result.values.push(c.conversion.physical(stored)?);
        }
        Ok(result)
    }

    fn write_one(
        &self,
        memory: &mut dyn Memory,
        c: &Characteristic,
        values: &Values,
    ) -> Result<()> {
        let name = &c.name;
        if c.read_only {
            return Err(A2lError::Value(format!("{name} can only be read")));
        }
        let plan = self.plan(memory, c, 0)?;
        let mut bytes = read_part(memory, c, 0, plan.size)?;
        let old = bytes.clone();
        if !values.axes.is_empty() {
            check_count(name, values.axes.len(), c.axes.len())?;
        }
        for (i, (axis, points)) in c.axes.iter().zip(&values.axes).enumerate() {
            check_count(name, points.len(), plan.points[i])?;
            if axis.kind == AxisKind::Standard {
                let (conversion, limits) = (&axis.conversion, axis.limits);
                write_points(name, &plan, i, &mut bytes, conversion, limits, points)?;
            }
        }
        if c.kind == Kind::Axis {
            check_count(name, values.values.len(), plan.points[0])?;
            let points = &values.values;
            write_points(name, &plan, 0, &mut bytes, &c.conversion, c.limits, points)?;
        } else {
            let place = place(&plan, |part| matches!(part, Part::Values { .. }));
            let (start, item) = place.ok_or_else(|| missing(c))?;
            if c.kind == Kind::Text {
                write_text(name, values, &mut bytes[start..start + plan.values])?;
            } else {
                check_count(name, values.values.len(), plan.values)?;
                for (i, value) in values.values.iter().enumerate() {
                    let size = item.kind.size();
                    let at = start + size * position(&item, i, plan.points);
                    let target = &mut bytes[at..at + size];
                    let stored = to_stored(name, &c.conversion, c.limits, value)?;
                    let mask = c.bit_mask;
                    let new = item.kind.encode(stored, plan.big_endian, mask, target)?;
                    target.copy_from_slice(&new);
                }
            }
        }
        // Only what has changed, in whole addresses.
        let granularity = memory.granularity().max(1);
        let changed = |i: &usize| bytes[*i] != old[*i];
        let (Some(first), Some(last)) = (
            (0..bytes.len()).find(changed),
            (0..bytes.len()).rfind(changed),
        ) else {
            return Ok(());
        };
        let first = first / granularity * granularity;
        let last = (last + 1).next_multiple_of(granularity).min(bytes.len());
        let address = offset(c.address, first / granularity)?;
        memory
            .write(address, c.extension, &bytes[first..last])
            .map_err(A2lError::Memory)
    }
}

fn address_of(m: &Measurement) -> Result<u32> {
    m.address
        .ok_or_else(|| A2lError::Unsupported(format!("{} isn't in the memory", m.name)))
}

fn missing(c: &Characteristic) -> A2lError {
    A2lError::Unsupported(format!("the layout of {} is incomplete", c.name))
}

fn exact(bytes: MemoryResult<Vec<u8>>, len: usize) -> Result<Vec<u8>> {
    let mut bytes = bytes.map_err(A2lError::Memory)?;
    if bytes.len() < len {
        let text = format!("only {} of {len} bytes could be read", bytes.len());
        return Err(A2lError::Memory(text.into()));
    }
    bytes.truncate(len);
    Ok(bytes)
}

fn offset(address: u32, elements: usize) -> Result<u32> {
    let elements = u32::try_from(elements).ok();
    let address = elements.and_then(|elements| address.checked_add(elements));
    address.ok_or_else(|| A2lError::Invalid("something ends after the last address".to_owned()))
}

/// Bytes `start` to `start + len` of a characteristic.
fn read_part(
    memory: &mut dyn Memory,
    c: &Characteristic,
    start: usize,
    len: usize,
) -> Result<Vec<u8>> {
    let granularity = memory.granularity().max(1);
    let skip = start % granularity;
    let address = offset(c.address, start / granularity)?;
    let bytes = memory.read(address, c.extension, skip + len);
    Ok(exact(bytes, skip + len)?.split_off(skip))
}

fn place(plan: &Plan, is: impl Fn(Part) -> bool) -> Option<(usize, Item)> {
    plan.places.iter().find(|(_, item)| is(item.part)).copied()
}

/// Where the value of row by row number `i` is.
const fn position(item: &Item, i: usize, points: [usize; 2]) -> usize {
    match item.part {
        Part::Values { by_column: true } if points[0] > 1 && points[1] > 1 => {
            i % points[0] * points[1] + i / points[0]
        }
        _ => i,
    }
}

/// Where the points of an axis are, in their order.
fn point_places(plan: &Plan, axis: usize) -> Option<(Item, Vec<usize>)> {
    let is = |part| matches!(part, Part::Points { axis: a, .. } if a == axis);
    let (start, item) = place(plan, is)?;
    let places = (0..plan.points[axis]).map(|i| start + i * item.kind.size());
    let places = if matches!(item.part, Part::Points { reversed: true, .. }) {
        places.rev().collect()
    } else {
        places.collect()
    };
    Some((item, places))
}

fn points_of(
    plan: &Plan,
    axis: usize,
    bytes: &[u8],
    conversion: &Conversion,
) -> Result<Vec<Value>> {
    let incomplete = || A2lError::Unsupported("a layout has no points for an axis".to_owned());
    let (item, places) = point_places(plan, axis).ok_or_else(incomplete)?;
    let points = places.into_iter().map(|at| {
        let stored = item.kind.decode(&bytes[at..], plan.big_endian, None);
        conversion.physical(stored.ok_or_else(incomplete)?)
    });
    points.collect()
}

fn write_points(
    name: &str,
    plan: &Plan,
    axis: usize,
    bytes: &mut [u8],
    conversion: &Conversion,
    limits: (f64, f64),
    points: &[Value],
) -> Result<()> {
    let (item, places) = point_places(plan, axis)
        .ok_or_else(|| A2lError::Unsupported(format!("the axis of {name} has no points")))?;
    for (at, point) in places.into_iter().zip(points) {
        let stored = to_stored(name, conversion, limits, point)?;
        let new = item.kind.encode(stored, plan.big_endian, None, &[])?;
        bytes[at..at + new.len()].copy_from_slice(&new);
    }
    Ok(())
}

fn write_text(name: &str, values: &Values, target: &mut [u8]) -> Result<()> {
    let [Value::Text(text)] = &values.values[..] else {
        return Err(A2lError::Value(format!("{name} is one text")));
    };
    let bytes: Option<Vec<u8>> = text.chars().map(|c| u8::try_from(c).ok()).collect();
    let bytes = bytes.filter(|bytes| bytes.len() <= target.len());
    let bytes = bytes.ok_or_else(|| {
        let len = target.len();
        A2lError::Value(format!("{name} has at most {len} characters of Latin-1"))
    })?;
    target.fill(0);
    target[..bytes.len()].copy_from_slice(&bytes);
    Ok(())
}

fn check_count(name: &str, given: usize, needed: usize) -> Result<()> {
    if given == needed {
        return Ok(());
    }
    let text = format!("{name} takes {needed} values, and not {given}");
    Err(A2lError::Value(text))
}

fn to_stored(
    name: &str,
    conversion: &Conversion,
    (low, high): (f64, f64),
    value: &Value,
) -> Result<f64> {
    if let Value::Number(number) = value {
        // As it may have been computed from what is stored.
        let margin = 1e-9 * low.abs().max(high.abs()).min(1e300);
        if low <= high && !(low - margin..=high + margin).contains(number) {
            let text = format!("{number} isn't between {low} and {high}, the limits of {name}");
            return Err(A2lError::Value(text));
        }
    }
    conversion.stored(value)
}
