//! Bit timing for classic CAN and CAN FD buses.
//!
//! A port of python-can's `can.bit_timing`: [`BitTiming`] and [`BitTimingFd`]
//! hold a clock frequency, prescalers and segment lengths. They can be built from
//! those values, from bitrates and segments, from SJA1000 registers, or by searching
//! for a sample point, and they give the same results as python-can for the same
//! inputs. `tests/bit_timing.rs` checks this against a table generated from
//! python-can.
//!
//! Backends take bit timing in different forms (BTR registers, PCAN's FD string,
//! Kvaser's segment values), and they all convert from these two types.

use alloc::vec::Vec;
use core::cmp::Ordering;
use core::fmt;

/// Why a bit timing is invalid.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum BitTimingError {
    /// A value is outside its allowed range.
    OutOfRange {
        /// The value's name, as in python-can (`brp`, `nom_tseg1`, …).
        name: &'static str,
        /// The value given.
        value: u32,
        /// The least allowed.
        min: u32,
        /// The most allowed.
        max: u32,
    },
    /// A synchronization jump width is larger than its time segment 2.
    SjwAboveTseg2 {
        /// `sjw`, `nom_sjw` or `data_sjw`.
        name: &'static str,
        /// The jump width.
        sjw: u32,
        /// The time segment 2 it must not exceed.
        tseg2: u32,
    },
    /// A sample point is below 50%.
    SamplePointBelow50 {
        /// `sample_point`, `nom_sample_point` or `data_sample_point`.
        name: &'static str,
        /// The sample point, in percent.
        sample_point: f64,
    },
    /// The bitrate these values produce is too far from the one asked for.
    BitrateDiverges {
        /// `bitrate`, `nom_bitrate` or `data_bitrate`.
        name: &'static str,
        /// The bitrate the values produce.
        effective: u32,
        /// The bitrate asked for.
        requested: u32,
    },
    /// A CAN FD data bitrate is below the nominal bitrate.
    DataBitrateBelowNominal {
        /// The data bitrate.
        data: u32,
        /// The nominal bitrate.
        nominal: u32,
    },
    /// A bitrate of 0 was asked for.
    ZeroBitrate,
    /// No bit timing gives the requested bitrate and sample point.
    NoSolution,
    /// Changing the clock frequency would move the sample point by more than 1%.
    SamplePointDiscrepancy,
}

impl fmt::Display for BitTimingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::OutOfRange {
                name,
                value,
                min,
                max,
            } => {
                write!(f, "{name} (={value}) must be in [{min}...{max}]")
            }
            Self::SjwAboveTseg2 { name, sjw, tseg2 } => {
                write!(
                    f,
                    "{name} (={sjw}) must not be greater than tseg2 (={tseg2})"
                )
            }
            Self::SamplePointBelow50 { name, sample_point } => {
                write!(f, "{name} (={sample_point:.2}%) must be at least 50%")
            }
            Self::BitrateDiverges {
                name,
                effective,
                requested,
            } => write!(
                f,
                "the effective {name} (={effective}) diverges from the requested one (={requested})"
            ),
            Self::DataBitrateBelowNominal { data, nominal } => write!(
                f,
                "data bitrate (={data}) must be greater than or equal to the nominal bitrate (={nominal})"
            ),
            Self::ZeroBitrate => f.write_str("the bitrate must not be 0"),
            Self::NoSolution => f.write_str("no suitable bit timings found"),
            Self::SamplePointDiscrepancy => {
                f.write_str("the clock change would move the sample point by more than 1%")
            }
        }
    }
}

impl core::error::Error for BitTimingError {}

type Result<T> = core::result::Result<T, BitTimingError>;

// ---- Arithmetic that matches Python's -------------------------------------------

/// `round(a / b)` for integers, rounding ties to even as Python's `round` does.
fn div_round_even(a: u128, b: u128) -> u128 {
    let (q, r) = (a / b, a % b);
    match (2 * r).cmp(&b) {
        Ordering::Less => q,
        Ordering::Greater => q + 1,
        Ordering::Equal => q + (q & 1),
    }
}

/// Python's `round(x)` for a non-negative float, without `std`.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss,
    clippy::float_cmp // an exact tie is what decides the rounding
)]
fn round_even(x: f64) -> u64 {
    let t = x as u64;
    let frac = x - t as f64;
    if frac > 0.5 || (frac == 0.5 && t % 2 == 1) {
        t + 1
    } else {
        t
    }
}

/// Python's `math.ceil(x)`, without `std`.
#[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
fn ceil(x: f64) -> i64 {
    let t = x as i64;
    if (t as f64) < x { t + 1 } else { t }
}

fn fabs(x: f64) -> f64 {
    if x < 0.0 { -x } else { x }
}

fn fmin(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}

/// `round(f_clock / (bitrate * nbt))`: the prescaler for a bitrate.
fn prescaler(f_clock: u32, bitrate: u32, nbt: u64) -> Result<u32> {
    if bitrate == 0 {
        return Err(BitTimingError::ZeroBitrate);
    }
    let brp = div_round_even(f_clock.into(), u128::from(bitrate) * u128::from(nbt));
    Ok(u32::try_from(brp).unwrap_or(u32::MAX))
}

/// `round(f_clock / (nbt * brp))`: the bitrate of a prescaler and bit time.
fn bitrate_of(f_clock: u32, nbt: u32, brp: u32) -> u32 {
    let br = div_round_even(f_clock.into(), u128::from(nbt) * u128::from(brp));
    // At most f_clock.
    u32::try_from(br).unwrap_or(u32::MAX)
}

/// `round(brp / f_clock * 1e9)`: a time quantum in nanoseconds.
fn tq_of(brp: u32, f_clock: u32) -> u64 {
    round_even(f64::from(brp) / f64::from(f_clock) * 1e9)
}

/// `100 * (1 + tseg1) / (1 + tseg1 + tseg2)`.
fn sample_point_of(tseg1: u32, tseg2: u32) -> f64 {
    100.0 * f64::from(1 + tseg1) / f64::from(1 + tseg1 + tseg2)
}

/// Whether `|f_clock / (nbt * brp) - bitrate| > bitrate / 256`, exactly.
fn diverges_unrounded(f_clock: u32, nbt: u64, brp: u32, bitrate: u32) -> bool {
    let d = u128::from(nbt) * u128::from(brp);
    let lhs = (256 * u128::from(f_clock)).abs_diff(256 * u128::from(bitrate) * d);
    lhs > u128::from(bitrate) * d
}

/// Whether `|effective - requested| > requested / 256`.
fn diverges(effective: u32, requested: u32) -> bool {
    u64::from(effective.abs_diff(requested)) * 256 > u64::from(requested)
}

fn range(name: &'static str, value: u32, min: u32, max: u32) -> Result<()> {
    if (min..=max).contains(&value) {
        Ok(())
    } else {
        Err(BitTimingError::OutOfRange {
            name,
            value,
            min,
            max,
        })
    }
}

/// `tseg1` for a sample point: `round(sample_point / 100 * bit_time) - 1`.
#[allow(clippy::cast_possible_wrap)]
fn tseg1_for(sample_point: f64, bit_time: u64) -> i64 {
    #[allow(clippy::cast_precision_loss)]
    let t = round_even(sample_point / 100.0 * bit_time as f64);
    t as i64 - 1
}

/// Writes an integer with `_` between thousands, as Python's `{:_}`.
fn write_thousands(f: &mut fmt::Formatter<'_>, n: u32) -> fmt::Result {
    if n >= 1000 {
        write_thousands(f, n / 1000)?;
        write!(f, "_{:03}", n % 1000)
    } else {
        write!(f, "{n}")
    }
}

// ---- Shared types --------------------------------------------------------------

/// A prescaler and segment lengths, for one bit timing phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Segments {
    /// The bit rate prescaler.
    pub brp: u32,
    /// Time segment 1: the time quanta from (not including) the sync segment to the
    /// sample point.
    pub tseg1: u32,
    /// Time segment 2: the time quanta from the sample point to the end of the bit.
    pub tseg2: u32,
    /// The synchronization jump width.
    pub sjw: u32,
}

/// A bitrate and segment lengths, for one bit timing phase. The prescaler is
/// computed from them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BitrateSegments {
    /// The bitrate, in bit/s.
    pub bitrate: u32,
    /// Time segment 1.
    pub tseg1: u32,
    /// Time segment 2.
    pub tseg2: u32,
    /// The synchronization jump width.
    pub sjw: u32,
}

/// How many times a classic CAN controller samples each bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Samples {
    /// Once, at the sample point.
    #[default]
    One,
    /// Three times in a row, ending at the sample point. For slow bitrates only.
    Three,
}

// ---- Classic CAN ---------------------------------------------------------------

/// The bit timing of a classic CAN bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BitTiming {
    f_clock: u32,
    brp: u32,
    tseg1: u32,
    tseg2: u32,
    sjw: u32,
    samples: Samples,
}

impl BitTiming {
    /// A bit timing from the CAN clock frequency in Hz and the segments.
    ///
    /// # Errors
    ///
    /// If `brp` is not 1–64, `tseg1` not 1–16, `tseg2` not 1–8, `sjw` not 1–4 or
    /// above `tseg2`, or the sample point is below 50%.
    pub fn new(f_clock: u32, segments: Segments) -> Result<Self> {
        let bt = Self {
            f_clock,
            brp: segments.brp,
            tseg1: segments.tseg1,
            tseg2: segments.tseg2,
            sjw: segments.sjw,
            samples: Samples::One,
        };
        bt.validate()?;
        Ok(bt)
    }

    /// The same timing with a different number of samples per bit.
    #[must_use]
    pub fn with_samples(mut self, samples: Samples) -> Self {
        self.samples = samples;
        self
    }

    /// The same timing, checked against the minimum range ISO 11898 requires of
    /// every controller: a bit time of 8–25 quanta, a prescaler of 1–32 and a
    /// bitrate of 5 kbit/s to 1 Mbit/s. Timings that pass work on most hardware.
    /// python-can calls this `strict`.
    ///
    /// # Errors
    ///
    /// If any of these are out of range.
    pub fn strict(self) -> Result<Self> {
        range("nbt", self.nbt(), 8, 25)?;
        range("brp", self.brp, 1, 32)?;
        range("bitrate", self.bitrate(), 5_000, 1_000_000)?;
        Ok(self)
    }

    fn validate(&self) -> Result<()> {
        range("brp", self.brp, 1, 64)?;
        range("tseg1", self.tseg1, 1, 16)?;
        range("tseg2", self.tseg2, 1, 8)?;
        range("sjw", self.sjw, 1, 4)?;
        if self.sjw > self.tseg2 {
            return Err(BitTimingError::SjwAboveTseg2 {
                name: "sjw",
                sjw: self.sjw,
                tseg2: self.tseg2,
            });
        }
        let sp = self.sample_point();
        if sp < 50.0 {
            return Err(BitTimingError::SamplePointBelow50 {
                name: "sample_point",
                sample_point: sp,
            });
        }
        Ok(())
    }

    /// A bit timing from a bitrate and segments; the prescaler is computed.
    ///
    /// # Errors
    ///
    /// As [`BitTiming::new`], and if the resulting bitrate differs from the one
    /// asked for by more than 1/256.
    pub fn from_bitrate_and_segments(f_clock: u32, segments: BitrateSegments) -> Result<Self> {
        let BitrateSegments {
            bitrate,
            tseg1,
            tseg2,
            sjw,
        } = segments;
        let nbt = 1 + u64::from(tseg1) + u64::from(tseg2);
        let brp = prescaler(f_clock, bitrate, nbt)?;
        let bt = Self::new(
            f_clock,
            Segments {
                brp,
                tseg1,
                tseg2,
                sjw,
            },
        )?;
        if diverges(bt.bitrate(), bitrate) {
            return Err(BitTimingError::BitrateDiverges {
                name: "bitrate",
                effective: bt.bitrate(),
                requested: bitrate,
            });
        }
        Ok(bt)
    }

    /// A bit timing from the SJA1000-style registers BTR0 and BTR1.
    ///
    /// # Errors
    ///
    /// As [`BitTiming::new`].
    pub fn from_registers(f_clock: u32, btr0: u8, btr1: u8) -> Result<Self> {
        let segments = Segments {
            brp: u32::from(btr0 & 0x3F) + 1,
            sjw: u32::from(btr0 >> 6) + 1,
            tseg1: u32::from(btr1 & 0xF) + 1,
            tseg2: u32::from((btr1 >> 4) & 0x7) + 1,
        };
        let samples = if btr1 & 0x80 != 0 {
            Samples::Three
        } else {
            Samples::One
        };
        Ok(Self::new(f_clock, segments)?.with_samples(samples))
    }

    /// Every bit timing for a bitrate and sample point (in percent) that passes
    /// [`BitTiming::strict`], in increasing prescaler order.
    ///
    /// # Errors
    ///
    /// If the sample point is below 50% or the bitrate is 0.
    pub fn iter_from_sample_point(
        f_clock: u32,
        bitrate: u32,
        sample_point: f64,
    ) -> Result<impl Iterator<Item = Self>> {
        if sample_point < 50.0 {
            return Err(BitTimingError::SamplePointBelow50 {
                name: "sample_point",
                sample_point,
            });
        }
        if bitrate == 0 {
            return Err(BitTimingError::ZeroBitrate);
        }
        let candidates = (1..=64u32)
            .map(move |brp| {
                (
                    brp,
                    u64::from(f_clock) / (u64::from(bitrate) * u64::from(brp)),
                )
            })
            .take_while(|&(_, nbt)| nbt >= 8)
            .filter(move |&(brp, nbt)| !diverges_unrounded(f_clock, nbt, brp, bitrate))
            .filter_map(move |(brp, nbt)| {
                let nbt_i = i64::try_from(nbt).ok()?;
                let tseg1 = tseg1_for(sample_point, nbt).min(nbt_i - 2);
                let tseg2 = nbt_i - tseg1 - 1;
                let sjw = tseg2.min(4);
                let segments = Segments {
                    brp,
                    tseg1: u32::try_from(tseg1).ok()?,
                    tseg2: u32::try_from(tseg2).ok()?,
                    sjw: u32::try_from(sjw).ok()?,
                };
                Self::new(f_clock, segments).and_then(Self::strict).ok()
            });
        Ok(candidates)
    }

    /// The bit timing closest to a sample point (in percent), preferring small
    /// prescalers. Physical bus properties are not considered;
    /// [`BitTiming::oscillator_tolerance`] helps to judge the result.
    ///
    /// # Errors
    ///
    /// If the sample point is below 50%, or nothing fits.
    pub fn from_sample_point(f_clock: u32, bitrate: u32, sample_point: f64) -> Result<Self> {
        let mut solutions: Vec<Self> =
            Self::iter_from_sample_point(f_clock, bitrate, sample_point)?.collect();
        // Stable sorts, in python-can's order: the last key wins, earlier ones break ties.
        solutions.sort_by_key(|bt| bt.brp);
        solutions.sort_by(|a, b| {
            fabs(a.sample_point() - sample_point).total_cmp(&fabs(b.sample_point() - sample_point))
        });
        solutions.first().copied().ok_or(BitTimingError::NoSolution)
    }

    /// The same bitrate and sample point at another clock frequency.
    ///
    /// # Errors
    ///
    /// If no timing at `f_clock` keeps the sample point within 1%.
    pub fn recreate_with_f_clock(&self, f_clock: u32) -> Result<Self> {
        let same_segments = Self::from_bitrate_and_segments(
            f_clock,
            BitrateSegments {
                bitrate: self.bitrate(),
                tseg1: self.tseg1,
                tseg2: self.tseg2,
                sjw: self.sjw,
            },
        )
        .map(|bt| bt.with_samples(self.samples))
        .and_then(Self::strict);
        if let Ok(bt) = same_segments {
            return Ok(bt);
        }
        let mut bt = Self::from_sample_point(f_clock, self.bitrate(), self.sample_point())?;
        if fabs(bt.sample_point() - self.sample_point()) > 1.0 {
            return Err(BitTimingError::SamplePointDiscrepancy);
        }
        let sjw = round_even(f64::from(self.sjw) / f64::from(self.nbt()) * f64::from(bt.nbt()));
        bt.sjw = u32::try_from(sjw)
            .unwrap_or(u32::MAX)
            .min(4)
            .min(bt.tseg2)
            .max(1);
        bt.samples = self.samples;
        bt.validate()?;
        Ok(bt)
    }

    /// The CAN clock frequency in Hz.
    pub const fn f_clock(&self) -> u32 {
        self.f_clock
    }

    /// The bitrate in bit/s.
    pub fn bitrate(&self) -> u32 {
        bitrate_of(self.f_clock, self.nbt(), self.brp)
    }

    /// The bit rate prescaler.
    pub const fn brp(&self) -> u32 {
        self.brp
    }

    /// The time quantum in nanoseconds.
    pub fn tq(&self) -> u64 {
        tq_of(self.brp, self.f_clock)
    }

    /// The nominal bit time in time quanta: `1 + tseg1 + tseg2`.
    pub const fn nbt(&self) -> u32 {
        1 + self.tseg1 + self.tseg2
    }

    /// Time segment 1.
    pub const fn tseg1(&self) -> u32 {
        self.tseg1
    }

    /// Time segment 2.
    pub const fn tseg2(&self) -> u32 {
        self.tseg2
    }

    /// The synchronization jump width.
    pub const fn sjw(&self) -> u32 {
        self.sjw
    }

    /// Samples per bit.
    pub const fn samples(&self) -> Samples {
        self.samples
    }

    /// The sample point in percent.
    pub fn sample_point(&self) -> f64 {
        sample_point_of(self.tseg1, self.tseg2)
    }

    /// Bit timing register 0 of the SJA1000.
    #[allow(clippy::cast_possible_truncation)]
    pub const fn btr0(&self) -> u8 {
        // Validated: sjw <= 4, brp <= 64.
        ((self.sjw - 1) << 6 | (self.brp - 1)) as u8
    }

    /// Bit timing register 1 of the SJA1000.
    #[allow(clippy::cast_possible_truncation)]
    pub const fn btr1(&self) -> u8 {
        let sam = match self.samples {
            Samples::One => 0,
            Samples::Three => 1,
        };
        // Validated: tseg2 <= 8, tseg1 <= 16.
        (sam << 7 | (self.tseg2 - 1) << 4 | (self.tseg1 - 1)) as u8
    }

    /// The oscillator tolerance in percent, according to ISO 11898-1, for a
    /// transceiver loop delay (python-can's default: 250 ns) and bus length
    /// (default: 10 m).
    pub fn oscillator_tolerance(&self, node_loop_delay_ns: f64, bus_length_m: f64) -> f64 {
        let ps = Phases::new(
            node_loop_delay_ns,
            bus_length_m,
            self.tq(),
            self.tseg1,
            self.tseg2,
        );
        let tolerance = fmin(
            condition_1(self.sjw, self.nbt()),
            condition_2(self.nbt(), ps.phase_seg1, ps.phase_seg2),
        );
        (tolerance * 100.0).max(0.0)
    }
}

impl fmt::Display for BitTiming {
    /// As python-can: `BR: 500_000 bit/s, SP: 87.50%, BRP: 1, …`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("BR: ")?;
        write_thousands(f, self.bitrate())?;
        write!(
            f,
            " bit/s, SP: {:.2}%, BRP: {}, TSEG1: {}, TSEG2: {}, SJW: {}, BTR: {:02X}{:02X}h, CLK: {:.0}MHz",
            self.sample_point(),
            self.brp,
            self.tseg1,
            self.tseg2,
            self.sjw,
            self.btr0(),
            self.btr1(),
            f64::from(self.f_clock) / 1e6,
        )
    }
}

// ---- Oscillator tolerance (ISO 11898-1) ------------------------------------------

/// The phase segments left after the propagation segment.
struct Phases {
    phase_seg1: i64,
    phase_seg2: i64,
}

impl Phases {
    fn new(node_loop_delay_ns: f64, bus_length_m: f64, tq: u64, tseg1: u32, tseg2: u32) -> Self {
        let delay_per_meter = 5.0;
        let bidirectional_ns = 2.0 * (node_loop_delay_ns + delay_per_meter * bus_length_m);
        #[allow(clippy::cast_precision_loss)]
        let prop_seg = ceil(bidirectional_ns / tq as f64);
        Self {
            phase_seg1: i64::from(tseg1) - prop_seg,
            phase_seg2: i64::from(tseg2),
        }
    }
}

#[allow(clippy::cast_precision_loss)]
fn as_f64(i: i64) -> f64 {
    i as f64
}

fn condition_1(nom_sjw: u32, nbt: u32) -> f64 {
    f64::from(nom_sjw) / f64::from(2 * 10 * nbt)
}

fn condition_2(nbt: u32, phase_seg1: i64, phase_seg2: i64) -> f64 {
    as_f64(phase_seg1.min(phase_seg2)) / as_f64(2 * (13 * i64::from(nbt) - phase_seg2))
}

fn condition_3(data_sjw: u32, dbt: u32) -> f64 {
    f64::from(data_sjw) / f64::from(2 * 10 * dbt)
}

// ---- CAN FD ----------------------------------------------------------------------

/// The bit timing of a CAN FD bus: a nominal (arbitration) phase and a data phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BitTimingFd {
    f_clock: u32,
    nom: Segments,
    data: Segments,
}

impl BitTimingFd {
    /// A bit timing from the CAN clock frequency in Hz and the segments of both
    /// phases.
    ///
    /// # Errors
    ///
    /// If a prescaler is 0, the data bitrate is below the nominal one, a jump width
    /// is above its time segment 2, or a sample point is below 50%.
    pub fn new(f_clock: u32, nominal: Segments, data: Segments) -> Result<Self> {
        let bt = Self {
            f_clock,
            nom: nominal,
            data,
        };
        bt.validate()?;
        Ok(bt)
    }

    fn validate(&self) -> Result<()> {
        if self.nom.brp < 1 {
            return Err(BitTimingError::OutOfRange {
                name: "nom_brp",
                value: self.nom.brp,
                min: 1,
                max: u32::MAX,
            });
        }
        if self.data.brp < 1 {
            return Err(BitTimingError::OutOfRange {
                name: "data_brp",
                value: self.data.brp,
                min: 1,
                max: u32::MAX,
            });
        }
        if self.data_bitrate() < self.nom_bitrate() {
            return Err(BitTimingError::DataBitrateBelowNominal {
                data: self.data_bitrate(),
                nominal: self.nom_bitrate(),
            });
        }
        if self.nom.sjw > self.nom.tseg2 {
            return Err(BitTimingError::SjwAboveTseg2 {
                name: "nom_sjw",
                sjw: self.nom.sjw,
                tseg2: self.nom.tseg2,
            });
        }
        if self.data.sjw > self.data.tseg2 {
            return Err(BitTimingError::SjwAboveTseg2 {
                name: "data_sjw",
                sjw: self.data.sjw,
                tseg2: self.data.tseg2,
            });
        }
        if self.nom_sample_point() < 50.0 {
            return Err(BitTimingError::SamplePointBelow50 {
                name: "nom_sample_point",
                sample_point: self.nom_sample_point(),
            });
        }
        if self.data_sample_point() < 50.0 {
            return Err(BitTimingError::SamplePointBelow50 {
                name: "data_sample_point",
                sample_point: self.data_sample_point(),
            });
        }
        Ok(())
    }

    /// The same timing, checked against the minimum range of ISO 11898: nominal bit
    /// time 8–80 quanta, data bit time 5–25, and segment ranges that depend on
    /// whether both phases use the same prescaler. python-can calls this `strict`.
    ///
    /// # Errors
    ///
    /// If any of these are out of range.
    pub fn strict(self) -> Result<Self> {
        range("nbt", self.nbt(), 8, 80)?;
        range("dbt", self.dbt(), 5, 25)?;
        range("data_tseg1", self.data.tseg1, 1, 16)?;
        range("data_tseg2", self.data.tseg2, 2, 8)?;
        range("data_sjw", self.data.sjw, 1, 8)?;
        let (tseg1_max, tseg2_max, sjw_max) = if self.nom.brp == self.data.brp {
            (128, 32, 32)
        } else {
            (64, 16, 16)
        };
        range("nom_tseg1", self.nom.tseg1, 2, tseg1_max)?;
        range("nom_tseg2", self.nom.tseg2, 2, tseg2_max)?;
        range("nom_sjw", self.nom.sjw, 1, sjw_max)?;
        Ok(self)
    }

    /// A bit timing from the bitrates and segments of both phases; the prescalers
    /// are computed.
    ///
    /// # Errors
    ///
    /// As [`BitTimingFd::new`], and if a resulting bitrate differs from the one asked
    /// for by more than 1/256.
    pub fn from_bitrate_and_segments(
        f_clock: u32,
        nominal: BitrateSegments,
        data: BitrateSegments,
    ) -> Result<Self> {
        let phase = |s: BitrateSegments| -> Result<Segments> {
            let nbt = 1 + u64::from(s.tseg1) + u64::from(s.tseg2);
            Ok(Segments {
                brp: prescaler(f_clock, s.bitrate, nbt)?,
                tseg1: s.tseg1,
                tseg2: s.tseg2,
                sjw: s.sjw,
            })
        };
        let bt = Self::new(f_clock, phase(nominal)?, phase(data)?)?;
        if diverges(bt.nom_bitrate(), nominal.bitrate) {
            return Err(BitTimingError::BitrateDiverges {
                name: "nom_bitrate",
                effective: bt.nom_bitrate(),
                requested: nominal.bitrate,
            });
        }
        if diverges(bt.data_bitrate(), data.bitrate) {
            return Err(BitTimingError::BitrateDiverges {
                name: "data_bitrate",
                effective: bt.data_bitrate(),
                requested: data.bitrate,
            });
        }
        Ok(bt)
    }

    /// Every bit timing for the bitrates and sample points (in percent) that passes
    /// [`BitTimingFd::strict`].
    ///
    /// # Errors
    ///
    /// If a sample point is below 50% or a bitrate is 0.
    pub fn iter_from_sample_point(
        f_clock: u32,
        nom_bitrate: u32,
        nom_sample_point: f64,
        data_bitrate: u32,
        data_sample_point: f64,
    ) -> Result<impl Iterator<Item = Self>> {
        if nom_sample_point < 50.0 {
            return Err(BitTimingError::SamplePointBelow50 {
                name: "nom_sample_point",
                sample_point: nom_sample_point,
            });
        }
        if data_sample_point < 50.0 {
            return Err(BitTimingError::SamplePointBelow50 {
                name: "data_sample_point",
                sample_point: data_sample_point,
            });
        }
        if nom_bitrate == 0 || data_bitrate == 0 {
            return Err(BitTimingError::ZeroBitrate);
        }
        // The segments of one phase for a prescaler, as python-can derives them.
        let phase = move |bitrate: u32,
                          brp: u32,
                          sample_point: f64,
                          sjw_max: i64|
              -> Option<Option<Segments>> {
            let bit_time = u64::from(f_clock) / (u64::from(bitrate) * u64::from(brp));
            if bit_time < 1 {
                return None; // stop: larger prescalers only get shorter
            }
            if diverges_unrounded(f_clock, bit_time, brp, bitrate) {
                return Some(None);
            }
            let bt = i64::try_from(bit_time).ok()?;
            let tseg1 = tseg1_for(sample_point, bit_time).min(bt - 1 - 2);
            let tseg2 = bt - tseg1 - 1;
            let sjw = tseg2.min(sjw_max);
            Some((|| {
                Some(Segments {
                    brp,
                    tseg1: u32::try_from(tseg1).ok()?,
                    tseg2: u32::try_from(tseg2).ok()?,
                    sjw: u32::try_from(sjw).ok()?,
                })
            })())
        };
        let timings = (1..=256u32)
            .map_while(move |brp| phase(nom_bitrate, brp, nom_sample_point, 128))
            .flatten()
            .flat_map(move |nom| {
                (1..=256u32)
                    .map_while(move |brp| phase(data_bitrate, brp, data_sample_point, 16))
                    .flatten()
                    .filter_map(move |data| {
                        Self::new(f_clock, nom, data).and_then(Self::strict).ok()
                    })
            });
        Ok(timings)
    }

    /// The bit timing closest to both sample points (in percent), preferring equal
    /// and small prescalers.
    ///
    /// # Errors
    ///
    /// If a sample point is below 50%, or nothing fits.
    pub fn from_sample_point(
        f_clock: u32,
        nom_bitrate: u32,
        nom_sample_point: f64,
        data_bitrate: u32,
        data_sample_point: f64,
    ) -> Result<Self> {
        let mut solutions: Vec<Self> = Self::iter_from_sample_point(
            f_clock,
            nom_bitrate,
            nom_sample_point,
            data_bitrate,
            data_sample_point,
        )?
        .collect();
        if solutions.iter().any(|bt| bt.nom.brp == bt.data.brp) {
            solutions.retain(|bt| bt.nom.brp == bt.data.brp);
        }
        // Stable sorts, in python-can's order: the last key wins, earlier ones break ties.
        solutions.sort_by_key(|bt| bt.nom.brp + bt.data.brp);
        solutions.sort_by_key(|bt| bt.nom.brp.abs_diff(bt.data.brp));
        let distance = |bt: &Self| {
            fabs(bt.nom_sample_point() - nom_sample_point)
                + fabs(bt.data_sample_point() - data_sample_point)
        };
        solutions.sort_by(|a, b| distance(a).total_cmp(&distance(b)));
        solutions.first().copied().ok_or(BitTimingError::NoSolution)
    }

    /// The same bitrates and sample points at another clock frequency.
    ///
    /// # Errors
    ///
    /// If no timing at `f_clock` keeps both sample points within 1%.
    pub fn recreate_with_f_clock(&self, f_clock: u32) -> Result<Self> {
        let same_segments = Self::from_bitrate_and_segments(
            f_clock,
            BitrateSegments {
                bitrate: self.nom_bitrate(),
                tseg1: self.nom.tseg1,
                tseg2: self.nom.tseg2,
                sjw: self.nom.sjw,
            },
            BitrateSegments {
                bitrate: self.data_bitrate(),
                tseg1: self.data.tseg1,
                tseg2: self.data.tseg2,
                sjw: self.data.sjw,
            },
        )
        .and_then(Self::strict);
        if let Ok(bt) = same_segments {
            return Ok(bt);
        }
        let mut bt = Self::from_sample_point(
            f_clock,
            self.nom_bitrate(),
            self.nom_sample_point(),
            self.data_bitrate(),
            self.data_sample_point(),
        )?;
        if fabs(bt.nom_sample_point() - self.nom_sample_point()) > 1.0
            || fabs(bt.data_sample_point() - self.data_sample_point()) > 1.0
        {
            return Err(BitTimingError::SamplePointDiscrepancy);
        }
        let scale = |sjw: u32, from: u32, to: u32, tseg2: u32| {
            let s = round_even(f64::from(sjw) / f64::from(from) * f64::from(to));
            u32::try_from(s).unwrap_or(u32::MAX).min(tseg2).max(1)
        };
        bt.nom.sjw = scale(self.nom.sjw, self.nbt(), bt.nbt(), bt.nom.tseg2);
        bt.data.sjw = scale(self.data.sjw, self.dbt(), bt.dbt(), bt.data.tseg2);
        bt.validate()?;
        Ok(bt)
    }

    /// The CAN clock frequency in Hz.
    pub const fn f_clock(&self) -> u32 {
        self.f_clock
    }

    /// The nominal (arbitration phase) segments.
    pub const fn nominal(&self) -> Segments {
        self.nom
    }

    /// The data phase segments.
    pub const fn data(&self) -> Segments {
        self.data
    }

    /// The nominal bitrate in bit/s.
    pub fn nom_bitrate(&self) -> u32 {
        bitrate_of(self.f_clock, self.nbt(), self.nom.brp)
    }

    /// The data bitrate in bit/s.
    pub fn data_bitrate(&self) -> u32 {
        bitrate_of(self.f_clock, self.dbt(), self.data.brp)
    }

    /// The nominal time quantum in nanoseconds.
    pub fn nom_tq(&self) -> u64 {
        tq_of(self.nom.brp, self.f_clock)
    }

    /// The data time quantum in nanoseconds.
    pub fn data_tq(&self) -> u64 {
        tq_of(self.data.brp, self.f_clock)
    }

    /// The nominal bit time in time quanta.
    pub const fn nbt(&self) -> u32 {
        1 + self.nom.tseg1 + self.nom.tseg2
    }

    /// The data bit time in time quanta.
    pub const fn dbt(&self) -> u32 {
        1 + self.data.tseg1 + self.data.tseg2
    }

    /// The nominal sample point in percent.
    pub fn nom_sample_point(&self) -> f64 {
        sample_point_of(self.nom.tseg1, self.nom.tseg2)
    }

    /// The data sample point in percent.
    pub fn data_sample_point(&self) -> f64 {
        sample_point_of(self.data.tseg1, self.data.tseg2)
    }

    /// The oscillator tolerance in percent, according to ISO 11898-1, for a
    /// transceiver loop delay (python-can's default: 250 ns) and bus length
    /// (default: 10 m).
    pub fn oscillator_tolerance(&self, node_loop_delay_ns: f64, bus_length_m: f64) -> f64 {
        let ps = Phases::new(
            node_loop_delay_ns,
            bus_length_m,
            self.nom_tq(),
            self.nom.tseg1,
            self.nom.tseg2,
        );
        let (nbt, dbt) = (i64::from(self.nbt()), i64::from(self.dbt()));
        let (nom_brp, data_brp) = (i64::from(self.nom.brp), i64::from(self.data.brp));
        let data_phase_seg2 = i64::from(self.data.tseg2);

        // Each in the same order of operations as python-can, so the floats match.
        let c4 = as_f64(ps.phase_seg1.min(ps.phase_seg2))
            / (2.0
                * (as_f64((6 * dbt - data_phase_seg2) * data_brp) / as_f64(nom_brp)
                    + as_f64(7 * nbt)));
        let max_correctable =
            f64::from(self.data.sjw) - (as_f64(nom_brp) / as_f64(data_brp) - 1.0).max(0.0);
        let between_resync = 2.0
            * (as_f64((2 * nbt - ps.phase_seg2) * nom_brp) / as_f64(data_brp)
                + as_f64(data_phase_seg2)
                + as_f64(4 * dbt));
        let c5 = max_correctable / between_resync;

        let tolerance = [
            condition_1(self.nom.sjw, self.nbt()),
            condition_2(self.nbt(), ps.phase_seg1, ps.phase_seg2),
            condition_3(self.data.sjw, self.dbt()),
            c4,
            c5,
        ]
        .into_iter()
        .fold(f64::INFINITY, fmin);
        (tolerance * 100.0).max(0.0)
    }
}

impl fmt::Display for BitTimingFd {
    /// As python-can: `NBR: 500_000 bit/s, NSP: 80.00%, …`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("NBR: ")?;
        write_thousands(f, self.nom_bitrate())?;
        write!(
            f,
            " bit/s, NSP: {:.2}%, NBRP: {}, NTSEG1: {}, NTSEG2: {}, NSJW: {}, DBR: ",
            self.nom_sample_point(),
            self.nom.brp,
            self.nom.tseg1,
            self.nom.tseg2,
            self.nom.sjw,
        )?;
        write_thousands(f, self.data_bitrate())?;
        write!(
            f,
            " bit/s, DSP: {:.2}%, DBRP: {}, DTSEG1: {}, DTSEG2: {}, DSJW: {}, CLK: {:.0}MHz",
            self.data_sample_point(),
            self.data.brp,
            self.data.tseg1,
            self.data.tseg2,
            self.data.sjw,
            f64::from(self.f_clock) / 1e6,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::string::ToString;

    #[test]
    fn python_rounding() {
        assert_eq!(div_round_even(5, 2), 2);
        assert_eq!(div_round_even(7, 2), 4);
        assert_eq!(div_round_even(7, 3), 2);
        assert_eq!(round_even(0.5), 0);
        assert_eq!(round_even(1.5), 2);
        assert_eq!(round_even(2.5), 2);
        assert_eq!(round_even(2.51), 3);
        assert_eq!(ceil(2.0), 2);
        assert_eq!(ceil(2.1), 3);
    }

    #[test]
    fn registers_round_trip() {
        let bt = BitTiming::from_registers(8_000_000, 0x00, 0x1C).unwrap();
        assert_eq!(bt.bitrate(), 500_000);
        assert_eq!((bt.btr0(), bt.btr1()), (0x00, 0x1C));
    }

    #[test]
    fn display_matches_python() {
        let bt = BitTiming::new(
            8_000_000,
            Segments {
                brp: 1,
                tseg1: 5,
                tseg2: 2,
                sjw: 1,
            },
        )
        .unwrap();
        assert_eq!(
            bt.to_string(),
            "BR: 1_000_000 bit/s, SP: 75.00%, BRP: 1, TSEG1: 5, TSEG2: 2, SJW: 1, BTR: 0014h, CLK: 8MHz"
        );
    }

    #[test]
    fn errors() {
        assert_eq!(
            BitTiming::new(
                8_000_000,
                Segments {
                    brp: 65,
                    tseg1: 5,
                    tseg2: 2,
                    sjw: 1
                }
            ),
            Err(BitTimingError::OutOfRange {
                name: "brp",
                value: 65,
                min: 1,
                max: 64
            })
        );
        assert_eq!(
            BitTiming::from_sample_point(8_000_000, 0, 75.0),
            Err(BitTimingError::ZeroBitrate)
        );
    }
}
