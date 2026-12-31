//! What the public fault codes mean.

use alloc::format;
use alloc::string::String;

use crate::sae::SaeCode;

const SENSOR: &[&str] = &[
    "circuit fault",
    "implausible value",
    "signal too low",
    "signal too high",
    "signal comes and goes",
];
/// The same without the last one.
const SENSOR_4: &[&str] = &[
    "circuit fault",
    "implausible value",
    "signal too low",
    "signal too high",
];
const OUTPUT: &[&str] = &["circuit fault", "circuit low", "circuit high"];
const DRIVER: &[&str] = &[
    "circuit fault",
    "implausible behaviour",
    "circuit low",
    "circuit high",
];
const LOW_HIGH: &[&str] = &["circuit low", "circuit high"];
const OXYGEN: &[&str] = &[
    "circuit fault",
    "voltage too low",
    "voltage too high",
    "reacts too slowly",
    "no activity",
    "heater circuit fault",
];
const CATALYST: &[&str] = &[
    "efficiency too low",
    "efficiency of the warm-up catalyst too low",
    "efficiency of the main catalyst too low",
    "efficiency of the heated catalyst too low",
    "temperature of the heated catalyst too low",
    "temperature sensor fault",
    "temperature sensor: implausible value",
    "temperature sensor: signal too low",
    "temperature sensor: signal too high",
    "heater circuit fault",
];
const PULSES: &[&str] = &[
    "fault",
    "too many pulses",
    "too few pulses",
    "unsteady pulses",
    "no pulses",
];
const VALVE: &[&str] = &["circuit fault", "circuit open", "circuit shorted"];
const CAMSHAFT: &[&str] = &[
    "actuator circuit fault",
    "timing too far advanced, or poor performance",
    "timing too far retarded",
];
const ONE: &[&str] = &[""];

/// The first code of a series, what it is about, and what each code says.
const SERIES: &[(u16, &str, &[&str])] = &[
    (0x0001, "Fuel volume regulator", DRIVER),
    (0x0005, "Fuel shut-off valve", OUTPUT),
    (
        0x0008,
        "Engine position system, bank 1: poor performance",
        ONE,
    ),
    (
        0x0009,
        "Engine position system, bank 2: poor performance",
        ONE,
    ),
    (0x0010, "Camshaft A, bank 1", CAMSHAFT),
    (0x0013, "Camshaft B, bank 1", CAMSHAFT),
    (
        0x0016,
        "Crankshaft and camshaft A, bank 1, don't match",
        ONE,
    ),
    (
        0x0017,
        "Crankshaft and camshaft B, bank 1, don't match",
        ONE,
    ),
    (
        0x0018,
        "Crankshaft and camshaft A, bank 2, don't match",
        ONE,
    ),
    (
        0x0019,
        "Crankshaft and camshaft B, bank 2, don't match",
        ONE,
    ),
    (0x0020, "Camshaft A, bank 2", CAMSHAFT),
    (0x0023, "Camshaft B, bank 2", CAMSHAFT),
    (0x0030, "Oxygen sensor heater, bank 1, sensor 1", OUTPUT),
    (0x0033, "Turbocharger bypass valve", OUTPUT),
    (0x0036, "Oxygen sensor heater, bank 1, sensor 2", OUTPUT),
    (0x0042, "Oxygen sensor heater, bank 1, sensor 3", OUTPUT),
    (0x0045, "Boost control solenoid", DRIVER),
    (0x0049, "Turbocharger turbine too fast", ONE),
    (0x0050, "Oxygen sensor heater, bank 2, sensor 1", OUTPUT),
    (0x0056, "Oxygen sensor heater, bank 2, sensor 2", OUTPUT),
    (0x0062, "Oxygen sensor heater, bank 2, sensor 3", OUTPUT),
    (
        0x0068,
        "Air pressure or flow doesn't match the throttle position",
        ONE,
    ),
    (0x0069, "Manifold and ambient air pressure don't match", ONE),
    (0x0070, "Ambient air temperature sensor", SENSOR),
    (0x0075, "Intake valve control solenoid, bank 1", OUTPUT),
    (0x0078, "Exhaust valve control solenoid, bank 1", OUTPUT),
    (0x0081, "Intake valve control solenoid, bank 2", OUTPUT),
    (0x0084, "Exhaust valve control solenoid, bank 2", OUTPUT),
    (0x0087, "Fuel pressure too low", ONE),
    (0x0088, "Fuel pressure too high", ONE),
    (0x0089, "Fuel pressure regulator: poor performance", ONE),
    (0x0090, "Fuel pressure regulator", OUTPUT),
    (0x0093, "Large leak in the fuel system", ONE),
    (0x0094, "Small leak in the fuel system", ONE),
    (0x0095, "Intake air temperature sensor 2", SENSOR),
    (0x0100, "Air flow sensor", SENSOR),
    (0x0105, "Manifold pressure sensor", SENSOR),
    (0x0110, "Intake air temperature sensor 1", SENSOR),
    (0x0115, "Engine coolant temperature sensor", SENSOR),
    (0x0120, "Throttle or pedal position sensor A", SENSOR),
    (0x0125, "Coolant too cold for closed-loop fuel control", ONE),
    (0x0126, "Coolant too cold for stable operation", ONE),
    (0x0127, "Intake air too hot", ONE),
    (
        0x0128,
        "Coolant colder than the thermostat should keep it",
        ONE,
    ),
    (0x0129, "Ambient air pressure too low", ONE),
    (0x0130, "Oxygen sensor, bank 1, sensor 1", OXYGEN),
    (0x0136, "Oxygen sensor, bank 1, sensor 2", OXYGEN),
    (0x0142, "Oxygen sensor, bank 1, sensor 3", OXYGEN),
    (0x0148, "Fuel delivery error", ONE),
    (0x0149, "Fuel timing error", ONE),
    (0x0150, "Oxygen sensor, bank 2, sensor 1", OXYGEN),
    (0x0156, "Oxygen sensor, bank 2, sensor 2", OXYGEN),
    (0x0162, "Oxygen sensor, bank 2, sensor 3", OXYGEN),
    (0x0168, "Fuel too hot", ONE),
    (0x0169, "Wrong fuel composition", ONE),
    (0x0170, "Fuel trim fault, bank 1", ONE),
    (0x0171, "Mixture too lean, bank 1", ONE),
    (0x0172, "Mixture too rich, bank 1", ONE),
    (0x0173, "Fuel trim fault, bank 2", ONE),
    (0x0174, "Mixture too lean, bank 2", ONE),
    (0x0175, "Mixture too rich, bank 2", ONE),
    (0x0176, "Fuel composition sensor", SENSOR_4),
    (0x0180, "Fuel temperature sensor A", SENSOR),
    (0x0185, "Fuel temperature sensor B", SENSOR),
    (0x0190, "Fuel rail pressure sensor", SENSOR),
    (0x0195, "Engine oil temperature sensor", SENSOR),
    (0x0200, "Injector circuit fault", ONE),
    (0x0213, "Cold start injector 1", ONE),
    (0x0214, "Cold start injector 2", ONE),
    (0x0215, "Engine shut-off solenoid", ONE),
    (0x0216, "Injection timing control circuit fault", ONE),
    (0x0217, "Engine too hot", ONE),
    (0x0218, "Transmission fluid too hot", ONE),
    (0x0219, "Engine too fast", ONE),
    (0x0220, "Throttle or pedal position sensor B", SENSOR),
    (0x0225, "Throttle or pedal position sensor C", SENSOR),
    (0x0230, "Fuel pump primary circuit fault", ONE),
    (0x0231, "Fuel pump secondary circuit", LOW_HIGH),
    (0x0233, "Fuel pump secondary circuit comes and goes", ONE),
    (0x0234, "Boost pressure too high", ONE),
    (0x0235, "Boost pressure sensor A", SENSOR_4),
    (0x0239, "Boost pressure sensor B", SENSOR_4),
    (0x0243, "Wastegate solenoid A", DRIVER),
    (0x0247, "Wastegate solenoid B", DRIVER),
    (0x0251, "Injection pump metering control A", SENSOR),
    (0x0256, "Injection pump metering control B", SENSOR),
    (0x0297, "Vehicle too fast", ONE),
    (0x0298, "Engine oil too hot", ONE),
    (0x0299, "Boost pressure too low", ONE),
    (0x0300, "Misfires in several cylinders", ONE),
    (0x0313, "Misfires with little fuel in the tank", ONE),
    (
        0x0314,
        "Misfires in one cylinder, without saying which",
        ONE,
    ),
    (0x0315, "Crankshaft variation not learned", ONE),
    (0x0316, "Misfires right after the start", ONE),
    (0x0320, "Ignition speed signal: circuit fault", ONE),
    (0x0321, "Ignition speed signal: implausible value", ONE),
    (0x0322, "Ignition speed signal: no signal", ONE),
    (0x0323, "Ignition speed signal: signal comes and goes", ONE),
    (0x0324, "Knock control error", ONE),
    (0x0325, "Knock sensor 1", SENSOR),
    (0x0330, "Knock sensor 2", SENSOR),
    (0x0335, "Crankshaft position sensor A", SENSOR),
    (0x0340, "Camshaft position sensor A, bank 1", SENSOR),
    (0x0345, "Camshaft position sensor A, bank 2", SENSOR),
    (0x0350, "Ignition coil circuit fault", ONE),
    (0x0365, "Camshaft position sensor B, bank 1", SENSOR),
    (0x0370, "Timing reference signal A", PULSES),
    (0x0375, "Timing reference signal B", PULSES),
    (0x0380, "Glow plugs or heater, circuit A", ONE),
    (0x0381, "Glow plug lamp circuit fault", ONE),
    (0x0382, "Glow plugs or heater, circuit B", ONE),
    (0x0385, "Crankshaft position sensor B", SENSOR),
    (0x0390, "Camshaft position sensor B, bank 2", SENSOR),
    (0x0400, "Exhaust gas recirculation: flow fault", ONE),
    (0x0401, "Exhaust gas recirculation: too little flow", ONE),
    (0x0402, "Exhaust gas recirculation: too much flow", ONE),
    (
        0x0403,
        "Exhaust gas recirculation: control circuit fault",
        ONE,
    ),
    (
        0x0404,
        "Exhaust gas recirculation: control circuit implausible",
        ONE,
    ),
    (0x0405, "Exhaust gas recirculation sensor A", LOW_HIGH),
    (0x0407, "Exhaust gas recirculation sensor B", LOW_HIGH),
    (
        0x0409,
        "Exhaust gas recirculation sensor A: circuit fault",
        ONE,
    ),
    (0x0410, "Secondary air injection fault", ONE),
    (0x0411, "Secondary air injection: wrong flow", ONE),
    (0x0412, "Secondary air switching valve A", VALVE),
    (0x0415, "Secondary air switching valve B", VALVE),
    (
        0x0418,
        "Secondary air injection control A: circuit fault",
        ONE,
    ),
    (
        0x0419,
        "Secondary air injection control B: circuit fault",
        ONE,
    ),
    (0x0420, "Catalyst, bank 1", CATALYST),
    (0x0430, "Catalyst, bank 2", CATALYST),
    (0x0440, "Fuel vapour system fault", ONE),
    (0x0441, "Fuel vapour system: wrong purge flow", ONE),
    (0x0442, "Fuel vapour system: small leak", ONE),
    (0x0443, "Fuel vapour purge valve", VALVE),
    (0x0446, "Fuel vapour vent control", VALVE),
    (0x0449, "Fuel vapour vent valve circuit fault", ONE),
    (0x0450, "Fuel vapour pressure sensor", SENSOR),
    (0x0455, "Fuel vapour system: large leak", ONE),
    (0x0456, "Fuel vapour system: very small leak", ONE),
    (
        0x0457,
        "Fuel vapour system: leak, fuel cap loose or missing",
        ONE,
    ),
    (0x0458, "Fuel vapour purge valve", LOW_HIGH),
    (0x0460, "Fuel level sensor A", SENSOR),
    (0x0465, "Fuel vapour purge flow sensor", SENSOR),
    (0x0470, "Exhaust pressure sensor", SENSOR),
    (0x0475, "Exhaust pressure control valve", SENSOR),
    (0x0480, "Fan 1 control circuit fault", ONE),
    (0x0481, "Fan 2 control circuit fault", ONE),
    (0x0482, "Fan 3 control circuit fault", ONE),
    (0x0489, "Exhaust gas recirculation control", LOW_HIGH),
    (
        0x0491,
        "Secondary air injection: too little flow, bank 1",
        ONE,
    ),
    (
        0x0492,
        "Secondary air injection: too little flow, bank 2",
        ONE,
    ),
    (0x0496, "Fuel vapour system: too much purge flow", ONE),
    (0x0497, "Fuel vapour system: too little purge flow", ONE),
    (0x0498, "Fuel vapour vent valve", LOW_HIGH),
    (0x0500, "Vehicle speed sensor A: fault", ONE),
    (0x0501, "Vehicle speed sensor A: implausible value", ONE),
    (0x0502, "Vehicle speed sensor A: signal too low", ONE),
    (
        0x0503,
        "Vehicle speed sensor A: signal unsteady or too high",
        ONE,
    ),
    (0x0504, "Brake switches A and B don't match", ONE),
    (0x0505, "Idle speed control fault", ONE),
    (0x0506, "Idle speed too low", ONE),
    (0x0507, "Idle speed too high", ONE),
    (0x0508, "Idle speed control", LOW_HIGH),
    (0x0512, "Starter request circuit fault", ONE),
    (0x0513, "Wrong immobilizer key", ONE),
    (0x0520, "Engine oil pressure sensor", SENSOR_4),
    (0x0524, "Engine oil pressure too low", ONE),
    (0x0530, "Air conditioning pressure sensor A", SENSOR_4),
    (0x0534, "Air conditioning has lost refrigerant", ONE),
    (
        0x0544,
        "Exhaust gas temperature sensor, bank 1, sensor 1",
        OUTPUT,
    ),
    (
        0x0547,
        "Exhaust gas temperature sensor, bank 2, sensor 1",
        OUTPUT,
    ),
    (0x0550, "Power steering pressure sensor", SENSOR),
    (0x0555, "Brake booster pressure sensor", SENSOR),
    (0x0560, "System voltage fault", ONE),
    (0x0561, "System voltage unstable", ONE),
    (0x0562, "System voltage too low", ONE),
    (0x0563, "System voltage too high", ONE),
    (0x0571, "Brake switch A", OUTPUT),
    (0x0597, "Thermostat heater", OUTPUT),
    (0x0600, "Serial communication link fault", ONE),
    (0x0601, "Control unit: checksum of the memory is wrong", ONE),
    (0x0602, "Control unit: programming error", ONE),
    (0x0603, "Control unit: error in the memory kept alive", ONE),
    (0x0604, "Control unit: RAM error", ONE),
    (0x0605, "Control unit: ROM error", ONE),
    (0x0606, "Control unit: processor fault", ONE),
    (0x0607, "Control unit: poor performance", ONE),
    (0x0615, "Starter relay", OUTPUT),
    (0x0620, "Generator control circuit fault", ONE),
    (0x0627, "Fuel pump A", OUTPUT),
    (
        0x0630,
        "Vehicle number missing or wrong in the engine control unit",
        ONE,
    ),
    (
        0x0638,
        "Throttle actuator, bank 1: implausible behaviour",
        ONE,
    ),
    (
        0x0639,
        "Throttle actuator, bank 2: implausible behaviour",
        ONE,
    ),
    (0x0641, "Sensor supply voltage A", OUTPUT),
    (0x0645, "Air conditioning clutch relay", OUTPUT),
    (0x0650, "Warning lamp circuit fault", ONE),
    (0x0651, "Sensor supply voltage B", OUTPUT),
    (0x0657, "Actuator supply voltage A", OUTPUT),
    (0x0660, "Intake manifold tuning valve, bank 1", OUTPUT),
    (0x0663, "Intake manifold tuning valve, bank 2", OUTPUT),
    (0x0670, "Glow plug module circuit fault", ONE),
    (0x0685, "Main relay control", OUTPUT),
    (0x0691, "Fan 1", LOW_HIGH),
    (0x0693, "Fan 2", LOW_HIGH),
    (0x0695, "Fan 3", LOW_HIGH),
    (0x0697, "Sensor supply voltage C", OUTPUT),
    (0x0700, "Transmission control fault", ONE),
    (0x0703, "Brake switch B circuit fault", ONE),
    (0x0705, "Gear selector sensor", SENSOR),
    (0x0710, "Transmission fluid temperature sensor", SENSOR),
    (
        0x0715,
        "Transmission input speed sensor: circuit fault",
        ONE,
    ),
    (
        0x0716,
        "Transmission input speed sensor: implausible value",
        ONE,
    ),
    (0x0717, "Transmission input speed sensor: no signal", ONE),
    (
        0x0718,
        "Transmission input speed sensor: signal comes and goes",
        ONE,
    ),
    (
        0x0720,
        "Transmission output speed sensor: circuit fault",
        ONE,
    ),
    (
        0x0721,
        "Transmission output speed sensor: implausible value",
        ONE,
    ),
    (0x0722, "Transmission output speed sensor: no signal", ONE),
    (
        0x0723,
        "Transmission output speed sensor: signal comes and goes",
        ONE,
    ),
    (0x0730, "Wrong gear ratio", ONE),
    (0x0736, "Wrong gear ratio in reverse", ONE),
    (0x0740, "Torque converter clutch fault", ONE),
    (
        0x0741,
        "Torque converter clutch: poor performance or stuck off",
        ONE,
    ),
    (0x0742, "Torque converter clutch: stuck on", ONE),
    (0xC001, "High-speed CAN bus fault", ONE),
    (0xC073, "CAN bus A is off", ONE),
    (
        0xC100,
        "No communication with the engine control unit A",
        ONE,
    ),
    (
        0xC101,
        "No communication with the transmission control unit",
        ONE,
    ),
    (0xC121, "No communication with the brake control unit", ONE),
    (0xC140, "No communication with the body control unit", ONE),
    (0xC155, "No communication with the instruments", ONE),
];

/// What a fault code of SAE J2012 means, in the words of this crate. `None` for those of
/// manufacturers, and standard ones that it doesn't have.
///
/// ```
/// use canbus_uds::obd::describe;
///
/// let text = describe("P0301".parse()?);
/// assert_eq!(text.as_deref(), Some("Misfires in cylinder 1"));
/// assert_eq!(describe("P1234".parse()?), None);
/// # Ok::<(), canbus_uds::obd::ParseSaeCodeError>(())
/// ```
pub fn describe(code: SaeCode) -> Option<String> {
    if let Some(text) = describe_cylinder(code) {
        return Some(text);
    }
    let index = SERIES.partition_point(|(first, ..)| *first <= code.0);
    let (first, subject, endings) = SERIES[index.checked_sub(1)?];
    // Codes are counted in decimal: 0110 follows 0109.
    let distance = decimal(code.0)?.checked_sub(decimal(first)?)?;
    let ending = endings.get(usize::from(distance))?;
    Some(if ending.is_empty() {
        subject.into()
    } else {
        format!("{subject}: {ending}")
    })
}

/// The digits as a number, if there are no letters.
fn decimal(code: u16) -> Option<u16> {
    let digits = [code >> 12, code >> 8 & 0xF, code >> 4 & 0xF, code & 0xF];
    // The first one has the letter.
    if digits[1..].iter().any(|digit| *digit > 9) {
        return None;
    }
    Some(digits.iter().fold(0, |n, digit| n * 10 + digit))
}

/// The codes that count cylinders.
fn describe_cylinder(code: SaeCode) -> Option<String> {
    let number = decimal(code.0)?;
    Some(match number {
        201..=212 => format!("Injector circuit fault, cylinder {}", number - 200),
        261..=296 => {
            let cylinder = (number - 261) / 3 + 1;
            let what = [
                "injector circuit low",
                "injector circuit high",
                "contributes too much or too little",
            ][usize::from((number - 261) % 3)];
            format!("Cylinder {cylinder}: {what}")
        }
        301..=312 => format!("Misfires in cylinder {}", number - 300),
        351..=362 => format!("Ignition coil {} circuit fault", number - 350),
        671..=682 => format!("Glow plug circuit fault, cylinder {}", number - 670),
        731..=735 => format!("Wrong gear ratio in gear {}", number - 730),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn series() {
        assert!(SERIES.windows(2).all(|pair| pair[0].0 < pair[1].0));
        for (index, (first, subject, endings)) in SERIES.iter().enumerate() {
            let last = decimal(*first).unwrap() + u16::try_from(endings.len()).unwrap() - 1;
            if let Some((next, ..)) = SERIES.get(index + 1) {
                assert!(last < decimal(*next).unwrap(), "{subject}");
            }
        }
        for (code, text) in [
            ("P0109", "Manifold pressure sensor: signal comes and goes"),
            ("P0110", "Intake air temperature sensor 1: circuit fault"),
            (
                "P0141",
                "Oxygen sensor, bank 1, sensor 2: heater circuit fault",
            ),
            ("P0212", "Injector circuit fault, cylinder 12"),
            ("P0266", "Cylinder 2: contributes too much or too little"),
            ("P0420", "Catalyst, bank 1: efficiency too low"),
            ("U0100", "No communication with the engine control unit A"),
        ] {
            assert_eq!(describe(code.parse().unwrap()).as_deref(), Some(text));
        }
        for unknown in [
            "P0000", "P0364", "P1234", "P00A0", "P04A5", "B0001", "U3FFF",
        ] {
            assert_eq!(describe(unknown.parse().unwrap()), None, "{unknown}");
        }
    }
}
