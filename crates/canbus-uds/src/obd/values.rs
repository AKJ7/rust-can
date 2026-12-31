//! [`Pid`]: the parameters of OBD-II, and what their data means.

use alloc::format;
use alloc::vec::Vec;
use core::fmt;

use crate::sae::SaeCode;

/// A parameter: something that a control unit measures.
///
/// ```
/// use canbus_uds::obd::Pid;
///
/// let values = Pid::ENGINE_SPEED.values(&[0x27, 0x10]);
/// assert_eq!(values[0].to_string(), "Engine speed: 2500 /min");
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Pid(pub u8);

/// A value with its name. Displayed with both and the unit.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Value {
    /// What it is.
    pub name: &'static str,
    /// How much it is.
    pub quantity: Quantity,
}

/// What a [`Value`] is.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum Quantity {
    /// A number and its unit, which can be empty.
    Number(f64, &'static str),
    /// One of several states.
    State(&'static str),
    /// A fault code.
    Code(SaeCode),
}

impl fmt::Display for Quantity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Number(value, unit) => {
                f.write_str(&number(*value))?;
                if !unit.is_empty() {
                    write!(f, " {unit}")?;
                }
                Ok(())
            }
            Self::State(state) => f.write_str(state),
            Self::Code(code) => write!(f, "{code}"),
        }
    }
}

impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.name, self.quantity)
    }
}

/// With at most three digits after the point.
pub(super) fn number(value: f64) -> alloc::string::String {
    let text = format!("{value:.3}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    // Not "-0".
    if text == "-0" { "0" } else { text }.into()
}

/// How a value follows from the data.
#[derive(Debug, Clone, Copy)]
enum Rule {
    /// Bytes from the first one, as a number that is multiplied, then added to.
    Number {
        bytes: usize,
        signed: bool,
        factor: f64,
        offset: f64,
        unit: &'static str,
    },
    State(fn(u8) -> &'static str),
    Code,
}

struct Field {
    name: &'static str,
    /// The first byte.
    at: usize,
    /// Whether the first byte of the data says that this is there, and with which bit.
    present: u8,
    rule: Rule,
}

const fn field(name: &'static str, at: usize, rule: Rule) -> Field {
    Field {
        name,
        at,
        present: 0,
        rule,
    }
}

const fn optional(name: &'static str, at: usize, present: u8, rule: Rule) -> Field {
    Field {
        name,
        at,
        present,
        rule,
    }
}

const fn linear(bytes: usize, factor: f64, offset: f64, unit: &'static str) -> Rule {
    Rule::Number {
        bytes,
        signed: false,
        factor,
        offset,
        unit,
    }
}

const fn signed(factor: f64, unit: &'static str) -> Rule {
    Rule::Number {
        bytes: 2,
        signed: true,
        factor,
        offset: 0.0,
        unit,
    }
}

const PERCENT: Rule = linear(1, 100.0 / 255.0, 0.0, "%");
/// Around 0.
const TRIM: Rule = linear(1, 100.0 / 128.0, -100.0, "%");
const TORQUE: Rule = linear(1, 1.0, -125.0, "%");
const CELSIUS: Rule = linear(1, 1.0, -40.0, "°C");
const CATALYST: Rule = linear(2, 0.1, -40.0, "°C");
const KILOPASCAL: Rule = linear(1, 1.0, 0.0, "kPa");
const RAIL: Rule = linear(2, 10.0, 0.0, "kPa");
const KILOMETRES: Rule = linear(2, 1.0, 0.0, "km");
const MINUTES: Rule = linear(2, 1.0, 0.0, "min");
const LAMBDA: Rule = linear(2, 2.0 / 65536.0, 0.0, "");
const COUNT: Rule = linear(1, 1.0, 0.0, "");

macro_rules! pids {
    ($($number:literal $($constant:ident)? $name:literal [$($field:expr),*],)*) => {
        impl Pid {
            $($(
                #[doc = concat!("`", stringify!($number), "`: ", $name, ".")]
                pub const $constant: Self = Self($number);
            )?)*

            /// What it is called, if this crate knows it.
            pub const fn name(self) -> Option<&'static str> {
                match self.0 {
                    $($number => Some($name),)*
                    _ => None,
                }
            }

            fn fields(self) -> &'static [Field] {
                match self.0 {
                    $($number => {
                        const FIELDS: &[Field] = &[$($field),*];
                        FIELDS
                    })*
                    _ => &[],
                }
            }
        }
    };
}

pids! {
    0x01 STATUS "Status since the codes were cleared" [],
    0x02 FREEZE_FRAME_CODE "Fault code of the freeze frame" [field("Fault code", 0, Rule::Code)],
    0x03 FUEL_SYSTEM "Fuel system" [
        field("Fuel system 1", 0, Rule::State(fuel_system)),
        field("Fuel system 2", 1, Rule::State(fuel_system))
    ],
    0x04 ENGINE_LOAD "Engine load" [field("Engine load", 0, PERCENT)],
    0x05 COOLANT_TEMPERATURE "Coolant temperature" [field("Coolant temperature", 0, CELSIUS)],
    0x06 "Short-term fuel trim, bank 1" [
        field("Short-term fuel trim, bank 1", 0, TRIM),
        field("Short-term fuel trim, bank 3", 1, TRIM)
    ],
    0x07 "Long-term fuel trim, bank 1" [
        field("Long-term fuel trim, bank 1", 0, TRIM),
        field("Long-term fuel trim, bank 3", 1, TRIM)
    ],
    0x08 "Short-term fuel trim, bank 2" [
        field("Short-term fuel trim, bank 2", 0, TRIM),
        field("Short-term fuel trim, bank 4", 1, TRIM)
    ],
    0x09 "Long-term fuel trim, bank 2" [
        field("Long-term fuel trim, bank 2", 0, TRIM),
        field("Long-term fuel trim, bank 4", 1, TRIM)
    ],
    0x0A "Fuel pressure" [field("Fuel pressure", 0, linear(1, 3.0, 0.0, "kPa"))],
    0x0B MANIFOLD_PRESSURE "Manifold pressure" [field("Manifold pressure", 0, KILOPASCAL)],
    0x0C ENGINE_SPEED "Engine speed" [field("Engine speed", 0, linear(2, 0.25, 0.0, "/min"))],
    0x0D VEHICLE_SPEED "Vehicle speed" [field("Vehicle speed", 0, linear(1, 1.0, 0.0, "km/h"))],
    0x0E "Ignition advance" [field("Ignition advance", 0, linear(1, 0.5, -64.0, "°"))],
    0x0F INTAKE_TEMPERATURE "Intake air temperature" [
        field("Intake air temperature", 0, CELSIUS)
    ],
    0x10 AIR_FLOW "Air flow" [field("Air flow", 0, linear(2, 0.01, 0.0, "g/s"))],
    0x11 THROTTLE "Throttle position" [field("Throttle position", 0, PERCENT)],
    0x12 "Secondary air" [field("Secondary air", 0, Rule::State(secondary_air))],
    0x13 "Oxygen sensors, two banks" [],
    0x14 "Oxygen sensor 1" [field("Voltage", 0, VOLTAGE_8), field("Fuel trim", 1, TRIM)],
    0x15 "Oxygen sensor 2" [field("Voltage", 0, VOLTAGE_8), field("Fuel trim", 1, TRIM)],
    0x16 "Oxygen sensor 3" [field("Voltage", 0, VOLTAGE_8), field("Fuel trim", 1, TRIM)],
    0x17 "Oxygen sensor 4" [field("Voltage", 0, VOLTAGE_8), field("Fuel trim", 1, TRIM)],
    0x18 "Oxygen sensor 5" [field("Voltage", 0, VOLTAGE_8), field("Fuel trim", 1, TRIM)],
    0x19 "Oxygen sensor 6" [field("Voltage", 0, VOLTAGE_8), field("Fuel trim", 1, TRIM)],
    0x1A "Oxygen sensor 7" [field("Voltage", 0, VOLTAGE_8), field("Fuel trim", 1, TRIM)],
    0x1B "Oxygen sensor 8" [field("Voltage", 0, VOLTAGE_8), field("Fuel trim", 1, TRIM)],
    0x1C OBD_STANDARD "OBD standard" [field("OBD standard", 0, Rule::State(standard))],
    0x1D "Oxygen sensors, four banks" [],
    0x1E "Power take-off" [field("Power take-off", 0, Rule::State(power_take_off))],
    0x1F RUN_TIME "Time since the engine was started" [
        field("Time since the engine was started", 0, linear(2, 1.0, 0.0, "s"))
    ],
    0x21 "Distance with the warning lamp on" [
        field("Distance with the warning lamp on", 0, KILOMETRES)
    ],
    0x22 "Fuel rail pressure above the manifold's" [
        field("Fuel rail pressure above the manifold's", 0, linear(2, 0.079, 0.0, "kPa"))
    ],
    0x23 "Fuel rail pressure" [field("Fuel rail pressure", 0, RAIL)],
    0x24 "Oxygen sensor 1, wide range" [field("Lambda", 0, LAMBDA), field("Voltage", 2, VOLTAGE_16)],
    0x25 "Oxygen sensor 2, wide range" [field("Lambda", 0, LAMBDA), field("Voltage", 2, VOLTAGE_16)],
    0x26 "Oxygen sensor 3, wide range" [field("Lambda", 0, LAMBDA), field("Voltage", 2, VOLTAGE_16)],
    0x27 "Oxygen sensor 4, wide range" [field("Lambda", 0, LAMBDA), field("Voltage", 2, VOLTAGE_16)],
    0x28 "Oxygen sensor 5, wide range" [field("Lambda", 0, LAMBDA), field("Voltage", 2, VOLTAGE_16)],
    0x29 "Oxygen sensor 6, wide range" [field("Lambda", 0, LAMBDA), field("Voltage", 2, VOLTAGE_16)],
    0x2A "Oxygen sensor 7, wide range" [field("Lambda", 0, LAMBDA), field("Voltage", 2, VOLTAGE_16)],
    0x2B "Oxygen sensor 8, wide range" [field("Lambda", 0, LAMBDA), field("Voltage", 2, VOLTAGE_16)],
    0x2C "Exhaust gas recirculation wanted" [
        field("Exhaust gas recirculation wanted", 0, PERCENT)
    ],
    0x2D "Exhaust gas recirculation error" [field("Exhaust gas recirculation error", 0, TRIM)],
    0x2E "Fuel vapour purge wanted" [field("Fuel vapour purge wanted", 0, PERCENT)],
    0x2F FUEL_LEVEL "Fuel level" [field("Fuel level", 0, PERCENT)],
    0x30 "Warm-ups since the codes were cleared" [
        field("Warm-ups since the codes were cleared", 0, COUNT)
    ],
    0x31 "Distance since the codes were cleared" [
        field("Distance since the codes were cleared", 0, KILOMETRES)
    ],
    0x32 "Fuel vapour pressure" [field("Fuel vapour pressure", 0, signed(0.25, "Pa"))],
    0x33 AMBIENT_PRESSURE "Ambient pressure" [field("Ambient pressure", 0, KILOPASCAL)],
    0x34 "Oxygen sensor 1, wide range" [field("Lambda", 0, LAMBDA), field("Current", 2, CURRENT)],
    0x35 "Oxygen sensor 2, wide range" [field("Lambda", 0, LAMBDA), field("Current", 2, CURRENT)],
    0x36 "Oxygen sensor 3, wide range" [field("Lambda", 0, LAMBDA), field("Current", 2, CURRENT)],
    0x37 "Oxygen sensor 4, wide range" [field("Lambda", 0, LAMBDA), field("Current", 2, CURRENT)],
    0x38 "Oxygen sensor 5, wide range" [field("Lambda", 0, LAMBDA), field("Current", 2, CURRENT)],
    0x39 "Oxygen sensor 6, wide range" [field("Lambda", 0, LAMBDA), field("Current", 2, CURRENT)],
    0x3A "Oxygen sensor 7, wide range" [field("Lambda", 0, LAMBDA), field("Current", 2, CURRENT)],
    0x3B "Oxygen sensor 8, wide range" [field("Lambda", 0, LAMBDA), field("Current", 2, CURRENT)],
    0x3C "Catalyst temperature, bank 1, sensor 1" [
        field("Catalyst temperature, bank 1, sensor 1", 0, CATALYST)
    ],
    0x3D "Catalyst temperature, bank 2, sensor 1" [
        field("Catalyst temperature, bank 2, sensor 1", 0, CATALYST)
    ],
    0x3E "Catalyst temperature, bank 1, sensor 2" [
        field("Catalyst temperature, bank 1, sensor 2", 0, CATALYST)
    ],
    0x3F "Catalyst temperature, bank 2, sensor 2" [
        field("Catalyst temperature, bank 2, sensor 2", 0, CATALYST)
    ],
    0x41 STATUS_THIS_TRIP "Status of this trip" [],
    0x42 VOLTAGE "Supply voltage" [field("Supply voltage", 0, linear(2, 0.001, 0.0, "V"))],
    0x43 "Absolute load" [field("Absolute load", 0, linear(2, 100.0 / 255.0, 0.0, "%"))],
    0x44 "Lambda wanted" [field("Lambda wanted", 0, LAMBDA)],
    0x45 "Relative throttle position" [field("Relative throttle position", 0, PERCENT)],
    0x46 AMBIENT_TEMPERATURE "Ambient temperature" [field("Ambient temperature", 0, CELSIUS)],
    0x47 "Throttle position B" [field("Throttle position B", 0, PERCENT)],
    0x48 "Throttle position C" [field("Throttle position C", 0, PERCENT)],
    0x49 "Pedal position D" [field("Pedal position D", 0, PERCENT)],
    0x4A "Pedal position E" [field("Pedal position E", 0, PERCENT)],
    0x4B "Pedal position F" [field("Pedal position F", 0, PERCENT)],
    0x4C "Throttle actuator wanted" [field("Throttle actuator wanted", 0, PERCENT)],
    0x4D "Time with the warning lamp on" [field("Time with the warning lamp on", 0, MINUTES)],
    0x4E "Time since the codes were cleared" [
        field("Time since the codes were cleared", 0, MINUTES)
    ],
    0x4F "Highest values" [
        field("Highest lambda", 0, COUNT),
        field("Highest oxygen sensor voltage", 1, linear(1, 1.0, 0.0, "V")),
        field("Highest oxygen sensor current", 2, linear(1, 1.0, 0.0, "mA")),
        field("Highest manifold pressure", 3, linear(1, 10.0, 0.0, "kPa"))
    ],
    0x50 "Highest air flow" [field("Highest air flow", 0, linear(1, 10.0, 0.0, "g/s"))],
    0x51 FUEL_TYPE "Fuel type" [field("Fuel type", 0, Rule::State(fuel_type))],
    0x52 "Ethanol in the fuel" [field("Ethanol in the fuel", 0, PERCENT)],
    0x53 "Absolute fuel vapour pressure" [
        field("Absolute fuel vapour pressure", 0, linear(2, 0.005, 0.0, "kPa"))
    ],
    0x54 "Fuel vapour pressure, wide range" [
        field("Fuel vapour pressure", 0, signed(1.0, "Pa"))
    ],
    0x55 "Short-term trim of the second oxygen sensor, banks 1 and 3" [
        field("Bank 1", 0, TRIM), field("Bank 3", 1, TRIM)
    ],
    0x56 "Long-term trim of the second oxygen sensor, banks 1 and 3" [
        field("Bank 1", 0, TRIM), field("Bank 3", 1, TRIM)
    ],
    0x57 "Short-term trim of the second oxygen sensor, banks 2 and 4" [
        field("Bank 2", 0, TRIM), field("Bank 4", 1, TRIM)
    ],
    0x58 "Long-term trim of the second oxygen sensor, banks 2 and 4" [
        field("Bank 2", 0, TRIM), field("Bank 4", 1, TRIM)
    ],
    0x59 "Absolute fuel rail pressure" [field("Absolute fuel rail pressure", 0, RAIL)],
    0x5A "Relative pedal position" [field("Relative pedal position", 0, PERCENT)],
    0x5B HYBRID_BATTERY "Charge of the hybrid battery" [
        field("Charge of the hybrid battery", 0, PERCENT)
    ],
    0x5C OIL_TEMPERATURE "Oil temperature" [field("Oil temperature", 0, CELSIUS)],
    0x5D "Injection timing" [field("Injection timing", 0, linear(2, 1.0 / 128.0, -210.0, "°"))],
    0x5E FUEL_RATE "Fuel rate" [field("Fuel rate", 0, linear(2, 0.05, 0.0, "l/h"))],
    0x5F "Emission requirements" [],
    0x61 "Torque wanted by the driver" [field("Torque wanted by the driver", 0, TORQUE)],
    0x62 "Torque" [field("Torque", 0, TORQUE)],
    0x63 "Reference torque" [field("Reference torque", 0, linear(2, 1.0, 0.0, "Nm"))],
    0x64 "Torque at five points" [
        field("Idle", 0, TORQUE),
        field("Point 1", 1, TORQUE),
        field("Point 2", 2, TORQUE),
        field("Point 3", 3, TORQUE),
        field("Point 4", 4, TORQUE)
    ],
    0x66 "Air flow, two sensors" [
        optional("Air flow, sensor A", 1, 1, linear(2, 1.0 / 32.0, 0.0, "g/s")),
        optional("Air flow, sensor B", 3, 2, linear(2, 1.0 / 32.0, 0.0, "g/s"))
    ],
    0x67 "Coolant temperature, two sensors" [
        optional("Coolant temperature, sensor 1", 1, 1, CELSIUS),
        optional("Coolant temperature, sensor 2", 2, 2, CELSIUS)
    ],
    0x8E "Friction torque" [field("Friction torque", 0, TORQUE)],
    0x9D "Fuel rate by mass" [
        field("Engine fuel rate", 0, linear(2, 0.02, 0.0, "g/s")),
        field("Vehicle fuel rate", 2, linear(2, 0.02, 0.0, "g/s"))
    ],
    0xA2 "Fuel per cylinder" [field("Fuel per cylinder", 0, linear(2, 1.0 / 32.0, 0.0, "mg"))],
    0xA6 ODOMETER "Odometer" [field("Odometer", 0, linear(4, 0.1, 0.0, "km"))],
}

const VOLTAGE_8: Rule = linear(1, 0.005, 0.0, "V");
const VOLTAGE_16: Rule = linear(2, 8.0 / 65536.0, 0.0, "V");
const CURRENT: Rule = linear(2, 1.0 / 256.0, -128.0, "mA");

impl Pid {
    /// Whether it only says which others there are.
    #[cfg(feature = "std")]
    pub(super) const fn is_list(self) -> bool {
        self.0 % 0x20 == 0
    }

    /// What its data means. Empty if this crate doesn't know it, and for those that are a list
    /// of bits; [`Status`](super::Status) has two of them. What the data is too short for is
    /// left out.
    pub fn values(self, data: &[u8]) -> Vec<Value> {
        let value = |field: &Field| {
            let flags = data.first()?;
            if field.present != 0 && flags & field.present == 0 {
                return None;
            }
            let rest = data.get(field.at..)?;
            let quantity = match field.rule {
                Rule::Number {
                    bytes,
                    signed,
                    factor,
                    offset,
                    unit,
                } => {
                    let bytes = rest.get(..bytes)?;
                    let raw = bytes.iter().fold(0, |n, b| n << 8 | u32::from(*b));
                    let raw = if signed {
                        f64::from(i16::from_be_bytes([bytes[0], bytes[1]]))
                    } else {
                        f64::from(raw)
                    };
                    Quantity::Number(raw * factor + offset, unit)
                }
                Rule::State(state) => Quantity::State(state(*rest.first()?)),
                Rule::Code => {
                    let code = u16::from_be_bytes([*rest.first()?, *rest.get(1)?]);
                    Quantity::Code(SaeCode(code))
                }
            };
            Some(Value {
                name: field.name,
                quantity,
            })
        };
        self.fields().iter().filter_map(value).collect()
    }
}

impl fmt::Display for Pid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.name() {
            Some(name) => f.write_str(name),
            None => write!(f, "PID {:02X}", self.0),
        }
    }
}

fn fuel_system(byte: u8) -> &'static str {
    match byte {
        0 => "off",
        1 => "open loop, not warm yet",
        2 => "closed loop",
        4 => "open loop, because of the driving",
        8 => "open loop, because of a fault",
        16 => "closed loop, with a fault",
        _ => "unknown",
    }
}

fn secondary_air(byte: u8) -> &'static str {
    match byte {
        1 => "before the catalyst",
        2 => "after the first catalyst",
        4 => "off",
        8 => "on for a test",
        _ => "unknown",
    }
}

fn power_take_off(byte: u8) -> &'static str {
    if byte & 1 == 0 { "off" } else { "on" }
}

fn standard(byte: u8) -> &'static str {
    match byte {
        1 => "OBD-II of California",
        2 => "OBD of the EPA",
        3 => "OBD and OBD-II",
        4 => "OBD-I",
        5 => "none",
        6 => "EOBD",
        7 => "EOBD and OBD-II",
        8 => "EOBD and OBD",
        9 => "EOBD, OBD and OBD-II",
        10 => "JOBD",
        11 => "JOBD and OBD-II",
        12 => "JOBD and EOBD",
        13 => "JOBD, EOBD and OBD-II",
        17 => "EMD",
        18 => "EMD+",
        19 => "HD OBD-C",
        20 => "HD OBD",
        21 => "WWH OBD",
        23 => "HD EOBD-I",
        24 => "HD EOBD-I N",
        25 => "HD EOBD-II",
        26 => "HD EOBD-II N",
        28 => "OBDBr-1",
        29 => "OBDBr-2",
        30 => "KOBD",
        31 => "IOBD I",
        32 => "IOBD II",
        33 => "HD EOBD-VI",
        _ => "unknown",
    }
}

fn fuel_type(byte: u8) -> &'static str {
    match byte {
        1 => "petrol",
        2 => "methanol",
        3 => "ethanol",
        4 => "diesel",
        5 => "LPG",
        6 => "CNG",
        7 => "propane",
        8 => "electric",
        9 => "petrol, two fuels",
        10 => "methanol, two fuels",
        11 => "ethanol, two fuels",
        12 => "LPG, two fuels",
        13 => "CNG, two fuels",
        14 => "propane, two fuels",
        15 => "electric, two fuels",
        16 => "electric and combustion engine",
        17 => "petrol hybrid",
        18 => "ethanol hybrid",
        19 => "diesel hybrid",
        20 => "electric hybrid",
        21 => "electric and combustion hybrid",
        22 => "regenerative hybrid",
        23 => "diesel, two fuels",
        _ => "unknown",
    }
}

/// The scaling of test results: factor, offset and unit. Those from `80` on are signed.
pub(super) fn scaling(id: u8) -> Option<(f64, f64, &'static str)> {
    let plain = |factor, unit| Some((factor, 0.0, unit));
    match id {
        0x01 | 0x81 | 0x24 | 0x2B => plain(1.0, ""),
        0x02 | 0x82 => plain(0.1, ""),
        0x03 | 0x83 => plain(0.01, ""),
        0x04 | 0x84 => plain(0.001, ""),
        0x05 | 0x85 | 0x1E => plain(2.0 / 65536.0, ""),
        0x06 | 0x86 => plain(20.0 / 65536.0, ""),
        0x07 => plain(0.25, "/min"),
        0x08 => plain(0.01, "km/h"),
        0x09 => plain(1.0, "km/h"),
        0x0A | 0x8A => plain(0.122, "mV"),
        0x0B | 0x8B => plain(0.001, "V"),
        0x0C | 0x8C => plain(0.01, "V"),
        0x0D | 0x8D => plain(1.0 / 256.0, "mA"),
        0x0E | 0x8E => plain(0.001, "A"),
        0x0F => plain(0.01, "A"),
        0x10 | 0x90 => plain(1.0, "ms"),
        0x11 => plain(100.0, "ms"),
        0x12 => plain(1.0, "s"),
        0x13 => plain(1.0, "mΩ"),
        0x14 => plain(1.0, "Ω"),
        0x15 => plain(1.0, "kΩ"),
        0x16 => Some((0.1, -40.0, "°C")),
        0x96 => plain(0.1, "°C"),
        0x17 | 0xFC => plain(0.01, "kPa"),
        0x18 => plain(0.0117, "kPa"),
        0x19 => plain(0.079, "kPa"),
        0x1A => plain(1.0, "kPa"),
        0x1B => plain(10.0, "kPa"),
        0x1C | 0x9C => plain(0.01, "°"),
        0x1D | 0x9D => plain(0.5, "°"),
        0x20 => plain(1.0 / 256.0, ""),
        0x21 => plain(1.0, "mHz"),
        0x22 => plain(1.0, "Hz"),
        0x23 => plain(1.0, "kHz"),
        0x25 => plain(1.0, "km"),
        0x27 => plain(0.01, "g/s"),
        0x28 | 0xA8 => plain(1.0, "g/s"),
        0x29 | 0xA9 => plain(0.25, "Pa/s"),
        0x2A => plain(0.001, "kg/h"),
        0x2D => plain(0.01, "mg"),
        0x2F | 0xAF => plain(0.01, "%"),
        0x31 => plain(0.001, "l"),
        0x34 => plain(1.0, "min"),
        0x35 => plain(10.0, "ms"),
        0x2C | 0x36 => plain(0.01, "g"),
        0x37 => plain(0.1, "g"),
        0x38 => plain(1.0, "g"),
        0xFD => plain(0.001, "kPa"),
        0xFE => plain(0.25, "Pa"),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use alloc::string::{String, ToString as _};

    use super::*;

    #[test]
    fn values() {
        let text = |pid, data: &[u8]| -> Vec<String> {
            let values = Pid(pid).values(data);
            values.iter().map(|v| v.quantity.to_string()).collect()
        };
        assert_eq!(text(0x05, &[0x5A]), ["50 °C"]);
        assert_eq!(text(0x04, &[0xFF]), ["100 %"]);
        assert_eq!(text(0x06, &[0x80]), ["0 %"]);
        assert_eq!(text(0x02, &[0x04, 0x20]), ["P0420"]);
        assert_eq!(text(0x03, &[2, 0]), ["closed loop", "off"]);
        assert_eq!(text(0x32, &[0xFF, 0xFC]), ["-1 Pa"]);
        assert_eq!(text(0x34, &[0x80, 0, 0x80, 0]), ["1", "0 mA"]);
        assert_eq!(text(0x67, &[2, 0x50, 0x5A]), ["50 °C"]);
        assert_eq!(text(0xA6, &[0, 1, 0xE2, 0x40]), ["12345.6 km"]);
        assert!(text(0x0C, &[1]).is_empty() && text(0x0C, &[]).is_empty());
        assert!(text(0xFF, &[1, 2]).is_empty());
        assert_eq!(Pid(0xFF).to_string(), "PID FF");
        for pid in 0..=u8::MAX {
            for value in Pid(pid).values(&[0xFF; 8]) {
                assert!(!value.to_string().is_empty());
            }
        }
    }
}
