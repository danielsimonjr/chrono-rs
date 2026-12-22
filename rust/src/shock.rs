// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ISO 2631-5 shock weighting and the seat-cushion shock logger of
//! `src/chrono/utils/ChFilters.cpp` (`ChISO2631_5_Wxy`, `ChISO2631_5_Wz`,
//! `ChISO2631_Shock_SeatCushionLogger`). Accelerations are in m/s² and times
//! in seconds. The weighting filters are defined for 160 Hz data only.

use crate::{
    filters::{Butterworth, Response},
    functions::sine_step,
    vibration::Section,
};

/// Sample interval of the weighting filters, in seconds.
pub const WEIGHTING_STEP: f64 = 1.0 / 160.0;

/// `ChISO2631_5_Wxy`: horizontal shock weighting, 160 Hz only.
#[derive(Clone, Copy, Debug)]
pub struct HorizontalWeighting(Section<3>);

impl Default for HorizontalWeighting {
    fn default() -> Self {
        Self::new()
    }
}

impl HorizontalWeighting {
    pub fn new() -> Self {
        Self(
            Section::new(
                [0.0192752, 0.00433451, -0.0167763],
                [1.0, -1.957115, 0.963949],
            )
            .expect("constant coefficients"),
        )
    }
    pub fn reset(&mut self) {
        self.0.reset();
    }
    /// A nonfinite input returns NaN and leaves the history unchanged.
    pub fn filter(&mut self, u: f64) -> f64 {
        self.0.filter_checked(u)
    }
}

const W: [[f64; 7]; 13] = [
    [
        0.00130, 0.01841, -0.00336, 0.01471, 0.00174, 0.00137, 0.00145,
    ],
    [
        -0.00646, -0.00565, -0.00539, 0.01544, -0.00542, 0.00381, 0.00497,
    ],
    [
        -0.00091, -0.02073, 0.00708, -0.00091, 0.00255, -0.00216, 0.01001,
    ],
    [
        0.00898, -0.02626, 0.00438, -0.00595, -0.00774, -0.00034, 0.0128,
    ],
    [
        0.00201, 0.00579, 0.00330, -0.00065, -0.00459, -0.00417, -0.00468,
    ],
    [
        0.00158, 0.00859, 0.00166, 0.00490, -0.00546, 0.00057, -0.00797,
    ],
    [
        0.00361, 0.00490, 0.00452, 0.00079, -0.00604, -0.00638, -0.00529,
    ],
    [
        0.00167, -0.00098, 0.00743, 0.00795, -0.01095, 0.00627, -0.00341,
    ],
    [
        -0.00078, -0.00261, 0.00771, 0.00600, -0.00908, 0.00504, 0.00135,
    ],
    [
        -0.00405, -0.00210, 0.00520, 0.00176, -0.00465, -0.00198, 0.00451,
    ],
    [
        -0.00563, 0.00218, -0.00105, 0.00195, 0.00296, -0.00190, 0.00306,
    ],
    [
        -0.00372, 0.00037, -0.00045, -0.00197, 0.00289, -0.00448, 0.00216,
    ],
    [
        -0.31088, -0.95883, -0.67105, 0.14423, 0.04063, 0.07029, 1.03300,
    ],
];
const OUTPUT: [f64; 8] = [
    57.96539, 52.32773, 49.78227, 53.16885, 56.02619, -27.79550, 72.34446, 21.51959,
];

/// `ChISO2631_5_Wz`: the nonlinear vertical shock weighting, a recurrent
/// network with 7 tanh units. The input is a 160 Hz series. The output has
/// the same length. Returns None for a nonfinite sample.
pub fn weight_vertical(u: &[f64]) -> Option<Vec<f64>> {
    if !u.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut asz = vec![0.0; 8];
    asz.extend_from_slice(u);
    let mut y = vec![0.0; asz.len()];
    for t in 9..=asz.len() {
        let mut y_t = 0.0;
        for (j, out_weight) in OUTPUT.iter().take(7).enumerate() {
            let mut s1 = 0.0;
            for k in 1..=4 {
                s1 += y[t - k - 1] * W[k - 1][j];
            }
            let mut s2 = 0.0;
            for (kk, k) in (5..=12).enumerate() {
                s2 += asz[t - (kk + 1) - 1] * W[k - 1][j];
            }
            y_t += out_weight * (s1 + s2 + W[12][j]).tanh();
        }
        y[t - 1] = y_t + OUTPUT[7];
    }
    if !y.iter().all(|v| v.is_finite()) {
        return None;
    }
    y.drain(..8);
    Some(y)
}

/// Piecewise-linear table that holds the end values outside its range, as
/// `ChFunctionInterp` without extrapolation.
#[derive(Clone, Debug, Default)]
struct Table {
    x: Vec<f64>,
    y: Vec<f64>,
}

impl Table {
    fn value(&self, x: f64) -> f64 {
        let (Some(&first), Some(&last)) = (self.x.first(), self.x.last()) else {
            return 0.;
        };
        if x <= first {
            return self.y[0];
        }
        if x >= last {
            return self.y[self.y.len() - 1];
        }
        let next = self.x.partition_point(|&v| v <= x);
        let (x0, y0) = (self.x[next - 1], self.y[next - 1]);
        y0 + (self.y[next] - y0) * (x - x0) / (self.x[next] - x0)
    }
}

/// `ChISO2631_Shock_SeatCushionLogger`. Input samples are low-passed at 75 Hz
/// and resampled to 160 Hz on demand.
#[derive(Clone, Debug)]
pub struct ShockLogger {
    step: f64,
    time: f64,
    antialias: [Butterworth; 3],
    legacy: Butterworth,
    raw: [Table; 3],
}

const START: [f64; 2] = [0.2, 0.5];
const MASS: [f64; 3] = [0.015, 0.035, 0.032];

impl ShockLogger {
    /// `step` is the input interval in seconds. Chrono asks for 250 Hz or more.
    pub fn new(step: f64) -> Option<Self> {
        let lp = |fc| Butterworth::new(Response::Lowpass, 4, step, fc);
        Some(Self {
            step,
            time: 0.,
            antialias: [lp(75.)?, lp(75.)?, lp(75.)?],
            legacy: lp(30.)?,
            raw: Default::default(),
        })
    }

    pub fn reset(&mut self) {
        self.time = 0.;
        for f in &mut self.antialias {
            f.reset();
        }
        self.legacy.reset();
        self.raw = Default::default();
    }

    /// Logged time in seconds.
    pub fn duration(&self) -> f64 {
        self.time
    }

    /// Add one seat acceleration sample. The input ramps in from 0.2 s to
    /// 0.5 s of logging time. A nonfinite sample is rejected unchanged.
    pub fn add(&mut self, acceleration: [f64; 3]) -> Option<()> {
        if !acceleration.iter().all(|v| v.is_finite()) {
            return None;
        }
        let start = sine_step(self.time, START[0], 0., START[1], 1.)[0];
        let mut filters = self.antialias.clone();
        let mut out = [0.; 3];
        for ((o, f), a) in out.iter_mut().zip(&mut filters).zip(acceleration) {
            *o = f.filter(start * a);
        }
        if !out.iter().all(|v| v.is_finite()) {
            return None;
        }
        self.antialias = filters;
        for (table, y) in self.raw.iter_mut().zip(out) {
            table.x.push(self.time);
            table.y.push(y);
        }
        self.time += self.step;
        Some(())
    }

    fn resampled(&self) -> Option<[Vec<f64>; 3]> {
        let count = (self.time / WEIGHTING_STEP).floor() as usize;
        (count > 0).then(|| {
            std::array::from_fn(|axis| {
                (0..count)
                    .map(|i| self.raw[axis].value(WEIGHTING_STEP * i as f64))
                    .collect()
            })
        })
    }

    /// Weighted horizontal and vertical 160 Hz series, or None when fewer
    /// than one weighting interval has been logged.
    pub fn weighted(&self) -> Option<[Vec<f64>; 3]> {
        let [x, y, z] = self.resampled()?;
        let mut wx = HorizontalWeighting::new();
        let mut wy = HorizontalWeighting::new();
        Some([
            x.iter().map(|&v| wx.filter(v)).collect(),
            y.iter().map(|&v| wy.filter(v)).collect(),
            weight_vertical(&z)?,
        ])
    }

    /// Equivalent static spine compressive stress in MPa; 0 before one
    /// 160 Hz sample has been logged. As in the C++ code the peaks are taken
    /// from the resampled input series, not from [Self::weighted].
    pub fn se(&self) -> f64 {
        let Some([x, y, z]) = self.resampled() else {
            return 0.;
        };
        let dk = [peaks(&x, false), peaks(&y, false), peaks(&z, true)];
        dk.iter()
            .zip(MASS)
            .map(|(d, m)| (m * d).powf(6.0))
            .sum::<f64>()
            .powf(1.0 / 6.0)
    }

    /// Largest vertical acceleration in g after a 30 Hz low-pass. The filter
    /// starts from rest on every call, so repeated calls agree.
    pub fn legacy_az(&self) -> f64 {
        const TO_G: f64 = 0.1019716213;
        let mut filter = self.legacy.clone();
        filter.reset();
        let count = (self.time / self.step).floor() as usize;
        let mut max = 0.0_f64;
        for i in 0..count {
            let az = filter.filter(self.raw[2].value(self.step * i as f64) * TO_G);
            if az > max {
                max = az;
            }
        }
        max
    }
}

/// Sixth-power dose of the extremes between zero crossings of `v`.
fn peaks(v: &[f64], vertical: bool) -> f64 {
    let mut d = 0.0;
    let mut start = 0;
    for i in 0..v.len().saturating_sub(1) {
        if (v[i] > 0. && v[i + 1] < 0.) || (v[i] < 0. && v[i + 1] > 0.) {
            let window = &v[start..=i];
            let mut mx = 0.0_f64;
            if v[i] < 0. && !vertical {
                for &x in window {
                    if x < mx {
                        mx = x;
                    }
                }
            } else {
                for &x in window {
                    if x > mx {
                        mx = x;
                    }
                }
            }
            d += mx.powf(6.0);
            start = i;
        }
    }
    d.powf(1.0 / 6.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn horizontal_weighting_has_the_published_dc_gain() {
        let mut w = HorizontalWeighting::new();
        let mut y = 0.;
        for _ in 0..20000 {
            y = w.filter(1.);
        }
        // Sum of numerator over sum of denominator at z = 1.
        let gain = (0.0192752 + 0.00433451 - 0.0167763) / (1.0 - 1.957115 + 0.963949);
        assert!((y - gain).abs() < 1e-9);
        assert!(w.filter(f64::NAN).is_nan());
    }

    #[test]
    fn vertical_weighting_is_causal_and_bounded() {
        let input: Vec<f64> = (0..400)
            .map(|i| (f64::from(i) * 0.05).sin() * 20.)
            .collect();
        let out = weight_vertical(&input).unwrap();
        assert_eq!(out.len(), input.len());
        // The first output only sees the constant network bias.
        assert!(out[0].is_finite());
        let again = weight_vertical(&input[..200]).unwrap();
        assert_eq!(again[..], out[..200]);
        assert!(weight_vertical(&[0., f64::INFINITY]).is_none());
        assert!(weight_vertical(&[]).unwrap().is_empty());
    }

    #[test]
    fn peaks_sum_extremes_between_zero_crossings() {
        // Crossings after indices 2 and 5. The tail after the last one is ignored.
        // Horizontal: the maximum 2 of [0.5, 2, 1], then the minimum -3 of [1, -1, -3, -1].
        // Vertical: the maxima 2 and 1.
        let v = [0.5, 2., 1., -1., -3., -1., 4., 1.];
        assert!((peaks(&v, false) - (64f64 + 729.).powf(1. / 6.)).abs() < 1e-12);
        assert!((peaks(&v, true) - 65f64.powf(1. / 6.)).abs() < 1e-12);
        assert_eq!(peaks(&[1.], true), 0.);
        assert_eq!(peaks(&[], true), 0.);
    }

    #[test]
    fn logger_lifecycle_and_repeatable_getters() {
        let step = 0.002;
        let mut log = ShockLogger::new(step).unwrap();
        assert_eq!(log.se(), 0.);
        assert!(log.weighted().is_none());
        for i in 0..1500 {
            let t = f64::from(i) * step;
            let a = 40. * (-(((t - 1.5) / 0.05).powi(2))).exp();
            log.add([a * 0.3, -a * 0.2, 9.81 + a]).unwrap();
        }
        assert!(log.add([f64::NAN, 0., 0.]).is_none());
        assert!((log.duration() - 3.).abs() < 1e-9);
        let (se, az) = (log.se(), log.legacy_az());
        assert!(se > 0. && az > 0.);
        assert_eq!((se, az), (log.se(), log.legacy_az()));
        let [wx, wy, wz] = log.weighted().unwrap();
        assert!([wx.len(), wy.len(), wz.len()]
            .iter()
            .all(|n| (479..=480).contains(n)));
        log.reset();
        assert_eq!((log.duration(), log.se(), log.legacy_az()), (0., 0., 0.));
        assert!(ShockLogger::new(0.).is_none());
    }
}
