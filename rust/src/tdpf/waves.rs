//! Linear Airy waves of SEA-Stack's hydro library, as `ChFsiFluidSystemTDPF` builds
//! them from a `ChTdpfSeaState` ([SeaState]): `ComponentSampler` (regular waves,
//! Pierson-Moskowitz and JONSWAP spectra, cos-2s spreading, seeded phases, the DFT of an
//! elevation record), the dispersion relation of `ComputeWaveNumber` and the elevation,
//! velocity and acceleration of `LinearDirectionalWaveField`.
//!
//! Lengths are in metres, times in seconds, angular frequencies in rad/s and directions
//! in radians, zero along +X. Phases follow the convention `k·x - omega·t + phase`.
use crate::distribution::Random;
use crate::math::Vec3;
use crate::mbs_yaml::tdpf::SeaState;
use std::f64::consts::{PI, TAU};

/// Largest number of wave components (`n_omega × n_theta`, summed over partitions) and of
/// frequency bins of an elevation record. The C++ has no limit; one component costs
/// about 100 bytes here and more in every excitation table.
pub const MAX_COMPONENTS: usize = 65_536;
/// Largest number of samples of an elevation record (`eta_file_path`).
pub const MAX_ETA_SAMPLES: usize = 1_000_000;

/// `seastack::hydro::WaveComponent`: one sinusoid of the sea state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WaveComponent {
    /// Angular frequency (rad/s) and wave number (rad/m).
    pub omega: f64,
    pub k: f64,
    /// Propagation direction (rad) and amplitude (m).
    pub direction: f64,
    pub amplitude: f64,
    /// Phase (rad).
    pub phase: f64,
}

/// `ComputeWaveNumber`: the root `k` of `omega² = g k tanh(k h)` by Newton iteration from
/// the deep-water value (tolerance 1e-6 on the step, 100 iterations), or `omega²/g` for a
/// depth of zero, above 1000 m or infinite. `None` where the C++ throws.
pub fn wave_number(omega: f64, depth: f64, g: f64) -> Option<f64> {
    const TOLERANCE: f64 = 1e-6;
    if !(omega > 0. && depth >= 0. && g > 0.) {
        return None;
    }
    if depth == 0. || depth > 1000. || depth.is_infinite() {
        return Some(omega * omega / g);
    }
    let mut k = omega * omega / g;
    let mut error = 1.;
    let mut iterations = 0;
    while error > TOLERANCE && iterations < 100 {
        let tanh_kh = (k * depth).tanh();
        let f = omega * omega - g * k * tanh_kh;
        let df = -g * tanh_kh - g * k * depth * (1. - tanh_kh * tanh_kh);
        if df.abs() < TOLERANCE {
            return None;
        }
        let delta = f / df;
        k -= delta;
        error = delta.abs();
        iterations += 1;
    }
    (iterations < 100 && k.is_finite()).then_some(k)
}

/// `PiersonMoskowitzSpectrumHz`: one-sided density (m²/Hz) at frequency `f` (Hz).
pub fn pierson_moskowitz(f: f64, hs: f64, tp: f64) -> f64 {
    1.25 * (1. / tp).powi(4)
        * (hs / 2.).powi(2)
        * f.powf(-5.)
        * (-1.25 * (1. / tp).powi(4) * f.powf(-4.)).exp()
}

/// `JONSWAPSpectrumHz` with its default normalization `1 - 0.287 ln(gamma)`.
pub fn jonswap(f: f64, hs: f64, tp: f64, gamma: f64) -> f64 {
    let sigma = if f <= 1. / tp { 0.07 } else { 0.09 };
    let peak = gamma.powf((-(1. / (2. * sigma * sigma)) * (f * tp - 1.).powi(2)).exp());
    pierson_moskowitz(f, hs, tp) * peak * (1. - 0.287 * gamma.ln())
}

/// Lanczos approximation (g = 7, nine terms) of the gamma function for `x > 0`; relative
/// error below 1e-15, against the `std::tgamma` of the C++.
fn gamma(x: f64) -> f64 {
    const C: [f64; 9] = [
        0.999_999_999_999_809_9,
        676.520_368_121_885_1,
        -1_259.139_216_722_402_8,
        771.323_428_777_653_1,
        -176.615_029_162_140_6,
        12.507_343_278_686_905,
        -0.138_571_095_265_720_12,
        9.984_369_578_019_572e-6,
        1.505_632_735_149_311_6e-7,
    ];
    if x < 0.5 {
        return PI / ((PI * x).sin() * gamma(1. - x));
    }
    let x = x - 1.;
    let t = x + 7.5;
    let sum = C[1..]
        .iter()
        .enumerate()
        .fold(C[0], |s, (i, c)| s + c / (x + (i + 1) as f64));
    (TAU).sqrt() * t.powf(x + 0.5) * (-t).exp() * sum
}

/// `Cos2sSpreading`: the normalized cos-2s directional density (1/rad) at `theta` around
/// `theta_mean`; Stirling's `sqrt(s/pi)` normalization above `s = 169`.
pub fn cos2s_spreading(theta: f64, theta_mean: f64, s: f64) -> f64 {
    // std::remainder(x, pi): the remainder of the quotient rounded to nearest.
    let x = 0.5 * (theta - theta_mean);
    let mut half = x % PI;
    if half > 0.5 * PI {
        half -= PI;
    } else if half < -0.5 * PI {
        half += PI;
    }
    let c = half.cos();
    if c <= 0. {
        return 0.;
    }
    let norm = if s + 1. > 170. {
        (s / PI).sqrt()
    } else {
        gamma(s + 1.) / (2. * PI.sqrt() * gamma(s + 0.5))
    };
    norm * c.powf(2. * s)
}

/// `GetWidthArray`: trapezoid widths of a grid.
pub(crate) fn widths(x: &[f64]) -> Vec<f64> {
    (0..x.len())
        .map(|i| {
            let mut w = 0.;
            if i + 1 < x.len() {
                w += 0.5 * (x[i + 1] - x[i]).abs();
            }
            if i > 0 {
                w += 0.5 * (x[i] - x[i - 1]).abs();
            }
            w
        })
        .collect()
}

/// `Eigen::VectorXd::LinSpaced(n, low, high)` of Eigen 3.4 for `0 < low < high`:
/// `low + i·step` with the last value `high`; `low` alone for `n = 1`.
fn lin_spaced(n: usize, low: f64, high: f64) -> Vec<f64> {
    if n <= 1 {
        return vec![low; n];
    }
    let step = (high - low) / (n - 1) as f64;
    (0..n)
        .map(|i| {
            if i == n - 1 {
                high
            } else {
                low + i as f64 * step
            }
        })
        .collect()
}

/// `ComponentSampler::PruneComponents`: drop components below 1e-6 of the largest
/// amplitude.
fn prune(components: &mut Vec<WaveComponent>) {
    let Some(max) = components.iter().map(|c| c.amplitude).reduce(f64::max) else {
        return;
    };
    if max > 0. {
        let threshold = 1e-6 * max;
        components.retain(|c| c.amplitude >= threshold);
    }
}

fn spectrum_name(name: &str) -> String {
    name.to_ascii_lowercase()
}

/// `ComponentSampler::Build` for a regular or irregular sea state whose depth and
/// gravity are already resolved. An `eta_file_path` needs [sample_eta]. `Err` carries
/// the reason where the C++ throws.
pub fn sample(def: &SeaState, depth: f64, g: f64) -> Result<Vec<WaveComponent>, String> {
    let kind = def.kind.to_ascii_lowercase();
    let k = |omega| wave_number(omega, depth, g).ok_or("no wave number for the depth and gravity");
    if kind == "regular" {
        if def.omega.is_nan() || def.omega <= 0. {
            return Err("regular wave requires omega > 0".into());
        }
        if def.amplitude.is_nan() || def.amplitude <= 0. {
            return Err("regular wave requires amplitude > 0".into());
        }
        return Ok(vec![WaveComponent {
            omega: def.omega,
            k: k(def.omega)?,
            direction: def.direction_deg * (PI / 180.),
            amplitude: def.amplitude,
            phase: def.phase_rad,
        }]);
    }
    if kind != "irregular" {
        return Err(format!("unsupported sea state type '{}'", def.kind));
    }
    if def.partitions.is_empty() {
        return Err("irregular sea state requires at least one partition".into());
    }
    let n_omega = usize::try_from(def.n_omega).map_err(|_| "n_omega must not be negative")?;
    let (mut omega_min, mut omega_max) = (def.omega_min, def.omega_max);
    if omega_min <= 0. || omega_max <= 0. {
        let peaks = def
            .partitions
            .iter()
            .filter(|p| p.tp > 0.)
            .map(|p| TAU / p.tp);
        let low = peaks.clone().fold(f64::MAX, f64::min);
        let high = peaks.fold(0., f64::max);
        if high <= 0. {
            return Err("cannot derive a frequency range without a positive Tp".into());
        }
        if omega_min <= 0. {
            omega_min = 0.25 * low;
        }
        if omega_max <= 0. {
            omega_max = 4. * high;
        }
    }
    if omega_min.is_nan() || omega_max.is_nan() || omega_min >= omega_max {
        return Err("omega_min must be below omega_max".into());
    }
    let mut rng = Random::new(def.seed as u32);
    let mut all = Vec::new();
    for p in &def.partitions {
        if !(p.hs > 0. && p.tp > 0.) {
            return Err("partition requires Hs > 0 and Tp > 0".into());
        }
        let spread = spectrum_name(&p.spreading);
        if !matches!(spread.as_str(), "none" | "cos2s" | "") {
            return Err(format!("unsupported spreading type '{}'", p.spreading));
        }
        if spread == "cos2s" && (p.s.is_nan() || p.s <= 0.) {
            return Err("cos2s spreading requires s > 0".into());
        }
        let long_crested = spread != "cos2s" || def.n_theta <= 1;
        let n_theta = if long_crested {
            1
        } else {
            def.n_theta as usize
        };
        if n_omega.saturating_mul(n_theta).saturating_add(all.len()) > MAX_COMPONENTS {
            return Err(format!("more than {MAX_COMPONENTS} wave components"));
        }
        let freqs = lin_spaced(n_omega, omega_min / TAU, omega_max / TAU);
        let density: Vec<f64> = match spectrum_name(&p.spectrum).as_str() {
            "jonswap" => freqs
                .iter()
                .map(|&f| jonswap(f, p.hs, p.tp, p.gamma))
                .collect(),
            "pierson_moskowitz" | "pm" => freqs
                .iter()
                .map(|&f| pierson_moskowitz(f, p.hs, p.tp))
                .collect(),
            _ => return Err(format!("unsupported spectrum type '{}'", p.spectrum)),
        };
        let df = widths(&freqs);
        let mean = p.mean_direction_deg * (PI / 180.);
        let (thetas, d_theta, spreading): (Vec<f64>, f64, Vec<f64>) = if long_crested {
            (vec![mean], 1., vec![1.])
        } else {
            let d = TAU / n_theta as f64;
            let thetas: Vec<f64> = (0..n_theta)
                .map(|j| mean - PI + (j as f64 + 0.5) * d)
                .collect();
            let spreading = thetas
                .iter()
                .map(|&t| cos2s_spreading(t, mean, p.s))
                .collect();
            (thetas, d, spreading)
        };
        for i in 0..n_omega {
            let omega = TAU * freqs[i];
            let k = k(omega)?;
            for (&theta, &d) in thetas.iter().zip(&spreading) {
                let amplitude = (2. * density[i] * df[i] * d * d_theta).sqrt();
                // uniform_real_distribution(0, 2 pi) draws for every bin, also empty ones.
                let phase = rng.get() * TAU;
                if amplitude > 0. {
                    all.push(WaveComponent {
                        omega,
                        k,
                        direction: theta,
                        amplitude,
                        phase,
                    });
                }
            }
        }
    }
    prune(&mut all);
    Ok(all)
}

/// The `time : elevation` lines of an elevation record (`eta_file_path`), as
/// `ComponentSampler::BuildFromEtaFile` reads them.
pub fn parse_eta(text: &str) -> Result<Vec<[f64; 2]>, String> {
    let mut record = Vec::new();
    for line in text.lines() {
        if record.len() == MAX_ETA_SAMPLES {
            return Err(format!("more than {MAX_ETA_SAMPLES} elevation samples"));
        }
        let (t, eta) = line
            .split_once(':')
            .ok_or("an elevation line needs 'time : value'")?;
        let parse = |s: &str| {
            s.trim()
                .parse::<f64>()
                .map_err(|_| "malformed elevation line".to_string())
        };
        record.push([parse(t)?, parse(eta)?]);
    }
    Ok(record)
}

/// `ComponentSampler::BuildFromEtaFile` on an elevation record (time, elevation): the
/// DFT amplitudes and phases at the multiples of `1/(N dt)` between `omega_min` and
/// `omega_max` of `def` (0.001 Hz and 1 Hz when zero), thinned to at most `n_omega` bins
/// (1000 when zero), along `direction_deg`.
pub fn sample_eta(
    record: &[[f64; 2]],
    def: &SeaState,
    depth: f64,
    g: f64,
) -> Result<Vec<WaveComponent>, String> {
    if record.len() > MAX_ETA_SAMPLES {
        return Err(format!("more than {MAX_ETA_SAMPLES} elevation samples"));
    }
    let times: Vec<f64> = record.iter().map(|r| r[0]).collect();
    let etas: Vec<f64> = record.iter().map(|r| r[1]).collect();
    let n = etas.len();
    if n < 2 {
        return Err("an elevation record needs at least two samples".into());
    }
    let f_min = if def.omega_min > 0. {
        def.omega_min / TAU
    } else {
        0.001
    };
    let f_max = if def.omega_max > 0. {
        def.omega_max / TAU
    } else {
        1.
    };
    let nf = if def.n_omega > 0 {
        def.n_omega as i64
    } else {
        1000
    };
    let dt = (times[n - 1] - times[0]) / (n - 1) as f64;
    let t0 = times[0];
    let df = 1. / (n as f64 * dt);
    let k_min = ((f_min / df).ceil() as i64).max(1);
    let k_max = (f_max / df).floor() as i64;
    if !(df.is_finite() && df > 0.) || k_max < k_min {
        return Err("no frequency bin in the requested range".into());
    }
    let full = k_max - k_min + 1;
    let stride = if full > nf {
        ((full + nf - 1) / nf).max(1)
    } else {
        1
    };
    if (full / stride + 1) as usize > MAX_COMPONENTS {
        return Err(format!("more than {MAX_COMPONENTS} frequency bins"));
    }
    if (full / stride + 1).saturating_mul(n as i64) > 400_000_000 {
        return Err("the DFT of the elevation record is too large".into());
    }
    let direction = def.direction_deg * (PI / 180.);
    let mut components = Vec::new();
    let mut bin = k_min;
    while bin <= k_max {
        let omega = TAU * (bin as f64 * df);
        let (mut re, mut im) = (0., 0.);
        for (j, &eta) in etas.iter().enumerate() {
            let angle = omega * (t0 + j as f64 * dt);
            re += eta * angle.cos();
            im += eta * angle.sin();
        }
        let amplitude = 2. * (re * re + im * im).sqrt() / n as f64;
        if amplitude > 0. {
            components.push(WaveComponent {
                omega,
                k: wave_number(omega, depth, g)
                    .ok_or("no wave number for the depth and gravity")?,
                direction,
                amplitude,
                phase: im.atan2(re),
            });
        }
        bin += stride;
    }
    prune(&mut components);
    Ok(components)
}

/// `LinearDirectionalWaveField` (or `NoWave` without components): the superposition of
/// the components on water of depth `depth` (deep water at 0, above 1000 m or infinite),
/// mean water level 0, with Wheeler stretching of the kinematics as in SEA-Stack.
#[derive(Clone, Debug, PartialEq)]
pub struct WaveField {
    pub components: Vec<WaveComponent>,
    pub depth: f64,
}

/// `DepthAttenuation`: the horizontal and vertical depth factors.
fn attenuation(k: f64, z: f64, depth: f64) -> (f64, f64) {
    if depth <= 0. || depth > 1000. || depth.is_infinite() || k * depth > 89.4 {
        let e = (k * z).exp();
        return (e, e);
    }
    let kh = k * depth;
    if kh < 1e-8 {
        return (1. / kh, (z + depth) / depth);
    }
    let s = kh.sinh();
    ((k * (z + depth)).cosh() / s, (k * (z + depth)).sinh() / s)
}

impl WaveField {
    /// `GetWaveMode() == kRegular`: exactly one component.
    pub fn is_regular(&self) -> bool {
        self.components.len() == 1
    }

    fn phases(&self, p: Vec3, time: f64) -> impl Iterator<Item = (&WaveComponent, f64)> {
        self.components.iter().map(move |c| {
            let (s, co) = c.direction.sin_cos();
            (c, c.k * co * p.x + c.k * s * p.y - c.omega * time + c.phase)
        })
    }

    /// `GetElevation`: free-surface elevation (m) at the horizontal position of `p`.
    pub fn elevation(&self, p: Vec3, time: f64) -> f64 {
        self.phases(p, time)
            .map(|(c, arg)| c.amplitude * arg.cos())
            .sum()
    }

    /// `GetWheelerStretchedPosition` with mean water level 0.
    fn stretched(&self, p: Vec3, eta: f64) -> Vec3 {
        let h = self.depth;
        if h <= 0. || h.is_infinite() {
            return p;
        }
        let denom = h + eta;
        let scale = h.abs().max(1.);
        if denom.abs() < (1e-12 * scale).max(100. * f64::EPSILON * scale) {
            return p;
        }
        Vec3::new(p.x, p.y, h * (p.z - eta) / denom)
    }

    /// `GetVelocity(position, time)`: water velocity (m/s), with the stretching
    /// elevation of [Self::elevation].
    pub fn velocity(&self, p: Vec3, time: f64) -> Vec3 {
        self.kinematics(p, time, false)
    }

    /// `GetAcceleration(position, time)`: water acceleration (m/s²).
    pub fn acceleration(&self, p: Vec3, time: f64) -> Vec3 {
        self.kinematics(p, time, true)
    }

    fn kinematics(&self, p: Vec3, time: f64, acceleration: bool) -> Vec3 {
        let q = self.stretched(p, self.elevation(p, time));
        let mut out = Vec3::new(0., 0., 0.);
        for (c, arg) in self.phases(q, time) {
            let k = c.k.abs();
            if k == 0. || c.omega == 0. || c.amplitude == 0. {
                continue;
            }
            let (hc, hs) = attenuation(k, q.z, self.depth);
            let (s, co) = arg.sin_cos();
            let (horizontal, vertical) = if acceleration {
                let w2 = c.omega * c.omega;
                (w2 * c.amplitude * hc * s, -w2 * c.amplitude * hs * co)
            } else {
                (
                    c.omega * c.amplitude * hc * co,
                    c.omega * c.amplitude * hs * s,
                )
            };
            out.x += horizontal * c.direction.cos();
            out.y += horizontal * c.direction.sin();
            out.z += vertical;
        }
        out
    }
}
