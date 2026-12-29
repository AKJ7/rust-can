//! Calculating bit timings. They are lists here: the clock and the segments, with the number
//! of samples for classic CAN, or with the segments of the data phase for CAN FD.

use canbus::{BitTiming, BitTimingError, BitTimingFd, BitrateSegments, Samples, Segments, Timing};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

#[allow(clippy::needless_pass_by_value)] // as `map_err` needs
fn invalid(e: BitTimingError) -> PyErr {
    PyValueError::new_err(e.to_string())
}

fn wrong_count() -> PyErr {
    PyValueError::new_err("a bit timing has 6 or 9 values")
}

fn samples(number: u32) -> PyResult<Samples> {
    match number {
        1 => Ok(Samples::One),
        3 => Ok(Samples::Three),
        _ => Err(PyValueError::new_err(
            "there are either 1 or 3 samples for each bit",
        )),
    }
}

/// The clock and segments of a `BitTiming`, with the number of samples, or of a `BitTimingFd`.
pub(crate) fn to_timing(values: &[u32]) -> PyResult<Timing> {
    let segments = |brp, tseg1, tseg2, sjw| Segments {
        brp,
        tseg1,
        tseg2,
        sjw,
    };
    match *values {
        [clock, brp, tseg1, tseg2, sjw, number] => {
            let timing =
                BitTiming::new(clock, segments(brp, tseg1, tseg2, sjw)).map_err(invalid)?;
            Ok(Timing::Classic(timing.with_samples(samples(number)?)))
        }
        [clock, nb, n1, n2, nj, db, d1, d2, dj] => {
            let timing =
                BitTimingFd::new(clock, segments(nb, n1, n2, nj), segments(db, d1, d2, dj))
                    .map_err(invalid)?;
            Ok(Timing::Fd(timing))
        }
        _ => Err(wrong_count()),
    }
}

pub(crate) fn classic_values(timing: &BitTiming) -> Vec<u32> {
    let samples = if timing.samples() == Samples::Three {
        3
    } else {
        1
    };
    vec![
        timing.f_clock(),
        timing.brp(),
        timing.tseg1(),
        timing.tseg2(),
        timing.sjw(),
        samples,
    ]
}

pub(crate) fn fd_values(timing: &BitTimingFd) -> Vec<u32> {
    let mut values = vec![timing.f_clock()];
    for s in [timing.nominal(), timing.data()] {
        values.extend([s.brp, s.tseg1, s.tseg2, s.sjw]);
    }
    values
}

/// Fails if the values are not possible, or with `strict` not possible in every controller.
#[pyfunction]
#[allow(clippy::needless_pass_by_value)] // which pyo3 needs
pub(crate) fn timing_validate(values: Vec<u32>, strict: bool) -> PyResult<()> {
    match to_timing(&values)? {
        Timing::Classic(timing) if strict => timing.strict().map(drop).map_err(invalid),
        Timing::Fd(timing) if strict => timing.strict().map(drop).map_err(invalid),
        _ => Ok(()),
    }
}

/// The values for bitrates instead of prescalers.
#[pyfunction]
#[allow(clippy::needless_pass_by_value)] // which pyo3 needs
pub(crate) fn timing_from_bitrate(values: Vec<u32>) -> PyResult<Vec<u32>> {
    let segments = |bitrate, tseg1, tseg2, sjw| BitrateSegments {
        bitrate,
        tseg1,
        tseg2,
        sjw,
    };
    match *values {
        [clock, bitrate, tseg1, tseg2, sjw, number] => {
            let segments = segments(bitrate, tseg1, tseg2, sjw);
            let timing = BitTiming::from_bitrate_and_segments(clock, segments).map_err(invalid)?;
            Ok(classic_values(&timing.with_samples(samples(number)?)))
        }
        [clock, nb, n1, n2, nj, db, d1, d2, dj] => {
            let (nominal, data) = (segments(nb, n1, n2, nj), segments(db, d1, d2, dj));
            let timing =
                BitTimingFd::from_bitrate_and_segments(clock, nominal, data).map_err(invalid)?;
            Ok(fd_values(&timing))
        }
        _ => Err(wrong_count()),
    }
}

/// The values from the registers BTR0 and BTR1 of an SJA1000.
#[pyfunction]
pub(crate) fn timing_from_registers(f_clock: u32, btr0: u8, btr1: u8) -> PyResult<Vec<u32>> {
    let timing = BitTiming::from_registers(f_clock, btr0, btr1).map_err(invalid)?;
    Ok(classic_values(&timing))
}

/// The registers BTR0 and BTR1 of an SJA1000.
#[pyfunction]
#[allow(clippy::needless_pass_by_value)] // which pyo3 needs
pub(crate) fn timing_btr(values: Vec<u32>) -> PyResult<(u8, u8)> {
    match to_timing(&values)? {
        Timing::Classic(timing) => Ok((timing.btr0(), timing.btr1())),
        Timing::Fd(_) => Err(wrong_count()),
    }
}

/// Every timing for a bitrate and sample point in percent, or for CAN FD two of each. With
/// `best`, only the best one, or an exception if there is none.
#[pyfunction]
pub(crate) fn timing_from_sample_point(
    f_clock: u32,
    nominal: (u32, f64),
    data: Option<(u32, f64)>,
    best: bool,
) -> PyResult<Vec<Vec<u32>>> {
    let (bitrate, point) = nominal;
    Ok(match (data, best) {
        (None, true) => {
            let timing = BitTiming::from_sample_point(f_clock, bitrate, point).map_err(invalid)?;
            vec![classic_values(&timing)]
        }
        (None, false) => BitTiming::iter_from_sample_point(f_clock, bitrate, point)
            .map_err(invalid)?
            .map(|timing| classic_values(&timing))
            .collect(),
        (Some((data_bitrate, data_point)), true) => {
            let timing =
                BitTimingFd::from_sample_point(f_clock, bitrate, point, data_bitrate, data_point)
                    .map_err(invalid)?;
            vec![fd_values(&timing)]
        }
        (Some((data_bitrate, data_point)), false) => {
            BitTimingFd::iter_from_sample_point(f_clock, bitrate, point, data_bitrate, data_point)
                .map_err(invalid)?
                .map(|timing| fd_values(&timing))
                .collect()
        }
    })
}

/// The same timing for another clock.
#[pyfunction]
#[allow(clippy::needless_pass_by_value)] // which pyo3 needs
pub(crate) fn timing_with_clock(values: Vec<u32>, f_clock: u32) -> PyResult<Vec<u32>> {
    match to_timing(&values)? {
        Timing::Classic(timing) => timing
            .recreate_with_f_clock(f_clock)
            .map(|timing| classic_values(&timing)),
        Timing::Fd(timing) => timing
            .recreate_with_f_clock(f_clock)
            .map(|timing| fd_values(&timing)),
    }
    .map_err(invalid)
}

/// How inexact the clocks may be, in percent.
#[pyfunction]
#[allow(clippy::needless_pass_by_value)] // which pyo3 needs
pub(crate) fn timing_tolerance(values: Vec<u32>, delay_ns: f64, length_m: f64) -> PyResult<f64> {
    Ok(match to_timing(&values)? {
        Timing::Classic(timing) => timing.oscillator_tolerance(delay_ns, length_m),
        Timing::Fd(timing) => timing.oscillator_tolerance(delay_ns, length_m),
    })
}
