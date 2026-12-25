// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ISO 2631-1 frequency weightings and seat vibration statistics from
//! `src/chrono/utils/ChFilters.cpp`. Use uniformly sampled acceleration in
//! m/s². Chrono's whole-body vibration test uses 1 kHz (dt = 0.001 s).

use crate::{cxx_text::stream, functions::sine_step, math::Vec3};
use std::f64::consts::{FRAC_1_SQRT_2, TAU};

/// Direct-form IIR section, with feedback normalized by the first denominator coefficient.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Section<const N: usize> {
    b: [f64; N],
    a: [f64; N],
    x: [f64; N],
    y: [f64; N],
}

impl<const N: usize> Section<N> {
    pub(crate) fn new(b: [f64; N], a: [f64; N]) -> Option<Self> {
        if !b.iter().chain(&a).all(|v| v.is_finite()) || a[0] == 0.0 {
            return None;
        }
        Some(Self {
            b: b.map(|v| v / a[0]),
            a: a.map(|v| v / a[0]),
            x: [0.; N],
            y: [0.; N],
        })
    }

    pub(crate) fn filter(&mut self, input: f64) -> f64 {
        self.x.rotate_right(1);
        self.y.rotate_right(1);
        self.x[0] = input;
        let mut output = self.b[0] * input;
        for i in 1..N {
            output += self.b[i] * self.x[i] - self.a[i] * self.y[i];
        }
        self.y[0] = output;
        output
    }

    pub(crate) fn reset(&mut self) {
        self.x = [0.; N];
        self.y = [0.; N];
    }

    /// Like [Self::filter], but a nonfinite input or output returns NaN and
    /// leaves the history unchanged.
    pub(crate) fn filter_checked(&mut self, input: f64) -> f64 {
        if !input.is_finite() {
            return f64::NAN;
        }
        let mut next = *self;
        let output = next.filter(input);
        if !output.is_finite() {
            return f64::NAN;
        }
        *self = next;
        output
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Weighting {
    /// Horizontal seat acceleration, 0.4–100 Hz.
    Wd,
    /// Vertical seat acceleration, 0.4–100 Hz.
    Wk,
    /// Low-frequency vertical motion, 0.08–0.63 Hz.
    Wf,
}

#[derive(Clone, Copy, Debug)]
pub struct Filter {
    stages: [Section<3>; 3],
    upward: Option<Section<3>>,
}

impl Filter {
    /// Construct a filter for a fixed sampling interval in seconds.
    /// Sample well above twice the upper band edge to reduce distortion.
    pub fn new(weighting: Weighting, dt: f64) -> Option<Self> {
        if !dt.is_finite() || dt <= 0.0 {
            return None;
        }
        // Standard bilinear transform of s² + (w/Q)s + w², scaled by dt².
        let coefficients = |f: f64, q: f64| {
            let x = TAU * f * dt;
            [
                x * x + 2.0 * x / q + 4.0,
                2.0 * x * x - 8.0,
                x * x - 2.0 * x / q + 4.0,
            ]
        };
        let (f1, f2, f4, q4) = match weighting {
            Weighting::Wd => (0.4, 100.0, 2.0, 0.63),
            Weighting::Wk => (0.4, 100.0, 12.5, 0.63),
            Weighting::Wf => (0.08, 0.63, 0.25, 0.86),
        };
        let hp = Section::new([4., -8., 4.], coefficients(f1, FRAC_1_SQRT_2))?;
        let low = (TAU * f2 * dt).powi(2);
        let lp = Section::new([low, 2.0 * low, low], coefficients(f2, FRAC_1_SQRT_2))?;
        // Acceleration-velocity transition. Wd and Wk use f3=f4, Wf omits f3.
        let x = TAU * f4 * dt;
        let offset = if weighting == Weighting::Wf {
            0.
        } else {
            2.0 * x
        };
        let av = Section::new(
            [x * x + offset, 2.0 * x * x, x * x - offset],
            coefficients(f4, q4),
        )?;
        let upward = match weighting {
            Weighting::Wd => None,
            Weighting::Wk => Some(Section::new(
                coefficients(2.37, 0.91),
                coefficients(3.35, 0.91),
            )?),
            Weighting::Wf => Some(Section::new(
                coefficients(0.0625, 0.8),
                coefficients(0.1, 0.8),
            )?),
        };
        Some(Self {
            stages: [hp, lp, av],
            upward,
        })
    }

    /// A nonfinite input returns NaN without affecting the filter history.
    pub fn filter(&mut self, input: f64) -> f64 {
        if !input.is_finite() {
            return f64::NAN;
        }
        let mut value = input;
        for stage in &mut self.stages {
            value = stage.filter(value);
        }
        if let Some(upward) = &mut self.upward {
            value = upward.filter(value);
        }
        value
    }

    pub fn reset(&mut self) {
        for stage in self.stages.iter_mut().chain(&mut self.upward) {
            stage.x = [0.; 3];
            stage.y = [0.; 3];
        }
    }
}

// ChAbsorbedPowerVertical, third-order filter applied to vertical ft/s².
pub(crate) fn power_filter(dt: f64) -> Option<Section<4>> {
    let b0 = 29. * dt * (22. * dt + 1.);
    let b1 = 29. * dt * (22. * dt - 1.);
    let p = 63. * dt + 2.;
    let q = 63. * dt - 2.;
    let a = 375. * dt * dt + 24. * dt + 2.;
    let b = 750. * dt * dt - 4.;
    let c = 375. * dt * dt - 24. * dt + 2.;
    Section::new(
        [b0, b1, -b0, -b1],
        [p * a, q * a + p * b, p * c + q * b, q * c],
    )
}

/// ChFilterI trapezoid rule with unit integration time.
#[derive(Clone, Copy, Debug, Default)]
struct Integral {
    previous: f64,
    total: f64,
}

impl Integral {
    fn add(&mut self, x: f64, dt: f64) {
        self.total += (x + self.previous) * dt * 0.5;
        self.previous = x;
    }
}

#[derive(Clone, Copy, Debug)]
struct Axis {
    weighting: Filter,
    mean: f64,
    m2: f64,
    squared: Integral,
    fourth: Integral,
}

impl Axis {
    fn new(weighting: Weighting, dt: f64) -> Option<Self> {
        Some(Self {
            weighting: Filter::new(weighting, dt)?,
            mean: 0.,
            m2: 0.,
            squared: Integral::default(),
            fourth: Integral::default(),
        })
    }

    fn add(&mut self, x: f64, dt: f64, count: f64) -> Option<f64> {
        // Chrono subtracts the input mean before computing its RMS.
        let delta = x - self.mean;
        self.mean += delta / count;
        self.m2 += delta * (x - self.mean);
        let y = self.weighting.filter(x);
        self.squared.add(y * y, dt);
        self.fourth.add(y.powi(4), dt);
        (self.m2.is_finite() && self.squared.total.is_finite() && self.fourth.total.is_finite())
            .then_some(y)
    }
}

/// Statistics following ChISO2631_Vibration_SeatCushionLogger. Ratios are
/// reported as zero for an empty or stationary signal.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Metrics {
    pub duration: f64,
    pub mean_speed: f64,
    /// Unweighted, mean-subtracted acceleration after startup ramp.
    pub input_rms: Vec3,
    pub weighted_rms: Vec3,
    /// Quadrature combination using axis multipliers 1.4, 1.4 and 1.
    pub combined_rms: f64,
    /// Peak positive vertical input divided by its mean-subtracted RMS.
    pub crest_factor: f64,
    /// Chrono GetVDV, computed from time-averaged fourth powers.
    /// This quantity differs from an unnormalized accumulated vibration dose.
    pub vdv: f64,
    pub severity: f64,
    pub absorbed_power: f64,
}

/// Streaming seat logger. Memory consumption is independent of duration.
#[derive(Clone, Debug)]
pub struct SeatLogger {
    dt: f64,
    count: u64,
    mean_speed: f64,
    peak_z: f64,
    axes: [Axis; 3],
    power: Section<4>,
    power_integral: Integral,
}

impl SeatLogger {
    pub fn new(dt: f64) -> Option<Self> {
        let horizontal = Axis::new(Weighting::Wd, dt)?;
        Some(Self {
            dt,
            count: 0,
            mean_speed: 0.,
            peak_z: 0.,
            axes: [horizontal, horizontal, Axis::new(Weighting::Wk, dt)?],
            power: power_filter(dt)?,
            power_integral: Integral::default(),
        })
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.dt).expect("validated sample interval");
    }

    /// Add a sample of speed (m/s) and seat acceleration (m/s²). The
    /// acceleration ramps in from 0.2 to 0.5 seconds as in Chrono.
    /// Returns the weighted acceleration, or None without updating on error.
    pub fn add(&mut self, speed: f64, acceleration: Vec3) -> Option<Vec3> {
        self.sample(speed, acceleration).map(|s| s.weighted)
    }

    fn sample(&mut self, speed: f64, acceleration: Vec3) -> Option<Sample> {
        if !speed.is_finite() || !acceleration.is_finite() {
            return None;
        }
        let mut next = self.clone();
        let dt = self.dt;
        let time = self.count as f64 * dt;
        let a = acceleration * sine_step(time, 0.2, 0., 0.5, 1.)[0];
        next.count = self.count.checked_add(1)?;
        let count = next.count as f64;
        next.mean_speed += (speed - self.mean_speed) / count;
        next.peak_z = self.peak_z.max(a.z);
        let ap = next.power.filter(a.z * 3.280839895);
        next.power_integral.add(ap * ap, dt);
        if !next.power_integral.total.is_finite() || !next.mean_speed.is_finite() {
            return None;
        }
        let weighted = Vec3::new(
            next.axes[0].add(a.x, dt, count)?,
            next.axes[1].add(a.y, dt, count)?,
            next.axes[2].add(a.z, dt, count)?,
        );
        *self = next;
        let squares = [0, 1, 2].map(|i| self.axes[i].squared.total);
        Some(Sample {
            time,
            ramped: a,
            weighted,
            integrals: squares,
            // C++ sets the first average to zero instead of dividing by no time.
            averages: squares.map(|s| if time > 0. { (s / time).sqrt() } else { 0. }),
        })
    }

    pub fn metrics(&self) -> Metrics {
        if self.count == 0 {
            return Metrics::default();
        }
        let count = self.count as f64;
        let duration = count * self.dt;
        // Integrals span the time between first and latest samples.
        let span = (count - 1.0).max(1.0) * self.dt;
        let vector = |f: &dyn Fn(&Axis) -> f64| {
            Vec3::new(f(&self.axes[0]), f(&self.axes[1]), f(&self.axes[2]))
        };
        let combine = |v: Vec3| Vec3::new(1.4 * v.x, 1.4 * v.y, v.z).norm();
        let input_rms = vector(&|a| (a.m2 / count).sqrt());
        let weighted_rms = vector(&|a| (a.squared.total / span).sqrt());
        let combined_rms = combine(weighted_rms);
        let vdv = combine(vector(&|a| (a.fourth.total / span).sqrt().sqrt()));
        Metrics {
            duration,
            mean_speed: self.mean_speed,
            input_rms,
            weighted_rms,
            combined_rms,
            crest_factor: if input_rms.z > 0.0 {
                self.peak_z / input_rms.z
            } else {
                0.0
            },
            vdv,
            severity: if combined_rms > 0.0 {
                vdv / (combined_rms * duration.sqrt().sqrt())
            } else {
                0.0
            },
            absorbed_power: self.power_integral.total / duration,
        }
    }
}

/// The series of one sample that `GeneratePlotFile` writes, by axis: the
/// ramped input, the weighted acceleration, the integral of its square and
/// the running RMS value.
#[derive(Clone, Copy, Debug)]
struct Sample {
    time: f64,
    ramped: Vec3,
    weighted: Vec3,
    integrals: [f64; 3],
    averages: [f64; 3],
}

/// A [SeatLogger] that keeps the series of every sample for
/// `ChISO2631_Vibration_SeatCushionLogger::GeneratePlotFile`.
#[derive(Clone, Debug)]
pub struct SeatPlot {
    logger: SeatLogger,
    samples: Vec<Sample>,
}

impl SeatPlot {
    /// Most samples of one plot (131 s at 1 kHz).
    pub const MAX_SAMPLES: usize = 1 << 17;
    /// Longest title in bytes.
    pub const MAX_TITLE: usize = 4096;

    /// A plot of samples `dt` seconds apart; None as for [SeatLogger::new].
    pub fn new(dt: f64) -> Option<Self> {
        Some(Self {
            logger: SeatLogger::new(dt)?,
            samples: Vec::new(),
        })
    }

    /// `Reset`: drop the samples and restart the filters.
    pub fn reset(&mut self) {
        self.logger.reset();
        self.samples.clear();
    }

    /// `AddData`, as [SeatLogger::add]. None, unchanged, also past
    /// [Self::MAX_SAMPLES].
    pub fn add(&mut self, speed: f64, acceleration: Vec3) -> Option<Vec3> {
        if self.samples.len() >= Self::MAX_SAMPLES {
            return None;
        }
        self.samples.try_reserve(1).ok()?;
        let sample = self.logger.sample(speed, acceleration)?;
        self.samples.push(sample);
        Some(sample.weighted)
    }

    /// The logger with the metrics of the samples.
    pub fn logger(&self) -> &SeatLogger {
        &self.logger
    }

    /// `GeneratePlotFile(fName, testInfo)`: the text of the gnuplot script
    /// that C++ writes to `fName`, a data block of 13 columns (time in s,
    /// accelerations in m/s²) and four plots titled with `test_info`. None
    /// for a title above [Self::MAX_TITLE] bytes, with a quote or with a
    /// control character, which would end the quoted gnuplot text.
    pub fn generate_plot_file(&self, test_info: &str) -> Option<String> {
        if test_info.len() > Self::MAX_TITLE
            || test_info.contains('\'')
            || test_info.chars().any(char::is_control)
        {
            return None;
        }
        let mut out = String::from("$ALLDATA << EOD\n");
        // At most 13 numbers of 12 characters with a separator.
        out.try_reserve_exact(self.samples.len() * 13 * 13 + 4 * test_info.len() + 2048)
            .ok()?;
        for s in &self.samples {
            out.push_str(&stream(s.time));
            let axes = [s.ramped, s.weighted].map(|v| [v.x, v.y, v.z]);
            for x in axes.iter().chain([&s.integrals, &s.averages]).flatten() {
                out.push('\t');
                out.push_str(&stream(*x));
            }
            out.push('\n');
        }
        out.push_str("EOD\n");
        // The last name is spelled "AWzavz" in C++.
        for (label, column, names) in [
            ("A", 2, ["Ax", "Ay", "Az"]),
            ("AW", 5, ["AWx", "AWy", "AWz"]),
            ("AWi", 8, ["AWxi", "AWyi", "AWzi"]),
            ("AWavg", 11, ["AWxavg", "AWyavg", "AWzavz"]),
        ] {
            if column > 2 {
                out.push_str("pause -1\n");
            }
            out.push_str(&format!(
                "set title 'ISO2631 Vibration Test: {test_info}'\nset xlabel 'Time [s]'\nset ylabel '{label} [m/s^2]'\n"
            ));
            for (i, name) in names.iter().enumerate() {
                let lead = if i == 0 { "plot" } else { "    " };
                let tail = if i < 2 { ", \\" } else { "" };
                out.push_str(&format!(
                    "{lead} $ALLDATA u 1:{}  t '{name}' with lines{tail}\n",
                    column + i
                ));
            }
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Reproduce the ISO 8041 sawtooth tests and 10% limits from
    // src/tests/unit_tests/core/utest_CH_ISO2631.cpp.
    #[test]
    fn whole_body_sawtooth_bursts() {
        for (teeth, wk_reference, wd_reference) in [
            (1, 0.0299, 0.00669),
            (2, 0.0411, 0.00906),
            (4, 0.0577, 0.0116),
            (8, 0.0814, 0.0148),
            (16, 0.115, 0.0197),
            (0, 0.362, 0.059),
        ] {
            let mut wk = Filter::new(Weighting::Wk, 0.001).unwrap();
            let mut wd = Filter::new(Weighting::Wd, 0.001).unwrap();
            let mut z = 0.;
            let mut x = 0.;
            for i in 0..=60000 {
                let t = i as f64 / 1000. - 1.;
                let local = if teeth == 0 { t } else { t % 10. };
                let cycles = local / (TAU / 100.);
                let u = if teeth == 0 || (0.0..=teeth as f64).contains(&cycles) {
                    2. * (cycles - (cycles + 0.5).floor())
                } else {
                    0.
                };
                z += wk.filter(u).powi(2);
                x += wd.filter(u).powi(2);
            }
            for (total, reference) in [(z, wk_reference), (x, wd_reference)] {
                let rms = (total / 60001.).sqrt();
                assert!(
                    (rms / reference - 1.0).abs() < 0.1,
                    "{teeth} teeth, {rms} vs {reference}"
                );
            }
        }
    }

    #[test]
    fn motion_weighting_and_reset() {
        let mut wf = Filter::new(Weighting::Wf, 0.01).unwrap();
        let mut energy = 0.;
        for i in 0..6000 {
            let y = wf.filter((TAU * 0.2 * i as f64 * 0.01).sin());
            if i >= 3000 {
                energy += y * y;
            }
        }
        assert!((0.6..0.8).contains(&(energy / 3000.).sqrt()));
        wf.reset();
        assert!(wf.filter(f64::NAN).is_nan());
        assert_eq!(wf.filter(0.), 0.);
        assert!(Filter::new(Weighting::Wf, 0.).is_none());
    }

    #[test]
    fn seat_logger_matches_batch_integrals() {
        let dt = 0.001;
        let mut logger = SeatLogger::new(dt).unwrap();
        let mut zz = 0.;
        let mut zzzz = 0.;
        for i in 0..=4000 {
            let a = (TAU * 5. * i as f64 * dt).sin();
            let weighted = logger.add(10., Vec3::Z * a).unwrap();
            if i <= 200 {
                assert_eq!(weighted, Vec3::ZERO);
            }
            let factor = if i == 0 || i == 4000 { 0.5 } else { 1. };
            zz += factor * weighted.z.powi(2);
            zzzz += factor * weighted.z.powi(4);
        }
        let m = logger.metrics();
        assert_eq!(m.mean_speed, 10.);
        assert!((m.duration - 4.001).abs() < 1e-12);
        assert_eq!(m.weighted_rms.z, m.combined_rms);
        assert!((m.combined_rms - (zz / 4000.).sqrt()).abs() < 1e-12);
        assert!((m.vdv - (zzzz / 4000.).powf(0.25)).abs() < 1e-12);
        assert!((0.6..0.8).contains(&m.input_rms.z));
        assert!(m.absorbed_power > 0. && m.severity > 0.);
        assert!((m.crest_factor * m.input_rms.z - 1.).abs() < 1e-12);
        assert!(logger.add(f64::NAN, Vec3::ZERO).is_none());
        assert_eq!(logger.metrics(), m);
        logger.reset();
        assert_eq!(logger.metrics(), Metrics::default());
    }

    #[test]
    fn horizontal_axes_have_identical_weight_and_gain() {
        let mut logger = SeatLogger::new(0.001).unwrap();
        for i in 0..1000 {
            logger
                .add(
                    i as f64,
                    (Vec3::X + Vec3::Y) * (TAU * i as f64 / 500.).sin(),
                )
                .unwrap();
        }
        let m = logger.metrics();
        assert_eq!(m.mean_speed, 499.5);
        assert_eq!(m.weighted_rms.x, m.weighted_rms.y);
        assert!((m.combined_rms / m.weighted_rms.x - 1.4 * 2_f64.sqrt()).abs() < 1e-12);
        assert_eq!(m.crest_factor, 0.);
    }
}
