//! Hydrodynamic loads of `ChFsiFluidSystemTDPF` (with `ChFsiFluidSystemTDPF_impl`) on
//! any number of rigid bodies in six degrees of freedom: SEA-Stack's `HydroModel` as
//! `HydroModelBuilder::Build` assembles it from a BEMIO file ([BemioData]), with linear
//! hydrostatics, radiation by convolution of the impulse response functions (with
//! truncation, smoothing and taper of the kernels) and wave excitation in the frequency
//! domain or by convolution of the excitation impulse response.
//!
//! Units: forces in N, moments in N·m about the body reference point, lengths in m,
//! angles in rad, velocities in m/s and rad/s, times in s. Each body is described by its
//! position, its Cardan angles XYZ (`ChQuaternion::GetCardanAnglesXYZ`) and its linear and
//! angular velocity in the absolute frame, as `ChFsiInterfaceTDPF::ExchangeSolidStates`
//! passes them. The state-space radiation method (`STATE_SPACE`) fits every kernel with
//! [super::state_space::StateSpace]. Nonlinear hydrostatics (SEA-Stack's mesh-based
//! `NonlinearHydrostaticsComponent`) are not ported; `ChFsiFluidSystemTDPF` gives no way to
//! select them, so no input requests them.
use super::bemio::{BemioBody, BemioData};
use super::state_space::StateSpace;
use super::waves::{self, WaveComponent, WaveField};
use crate::math::{Quat, Vec3};
use crate::mbs_yaml::tdpf::{
    ExcitationInterpolation, ExcitationMethod, Radiation, RadiationMethod, SeaState,
    TdpfDescription,
};
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

/// Largest number of bodies of one model.
pub const MAX_BODIES: usize = 64;
/// Largest number of values of the radiation kernels (6N × 6N × samples), of the
/// radiation history (6N + 4 per sample), of the two excitation IRF tables (samples ×
/// components each) and of the two frequency-domain transfer tables (6N × components
/// each): 16 MB each.
pub const MAX_TABLE: usize = 2_000_000;
/// Largest number of additions of the moving-average smoothing of all kernels (steps ×
/// window values for each kernel series), which costs as much in the C++.
pub const MAX_SMOOTHING_WORK: usize = 200_000_000;

/// Settings of `ChFsiFluidSystemTDPF` that the model reads at `Initialize`.
#[derive(Clone, Debug, PartialEq)]
pub struct HydroOptions {
    pub sea_state: SeaState,
    /// The elevation record (time s, elevation m) that `sea_state.eta_file_path` names,
    /// if any (see [waves::parse_eta]).
    pub eta_record: Option<Vec<[f64; 2]>>,
    pub radiation: Radiation,
    pub excitation_method: ExcitationMethod,
    pub excitation_interpolation: ExcitationInterpolation,
    /// Excitation ramp (s); 0 for none.
    pub ramp_duration: f64,
    /// Excitation IRF truncation (s); 0 for none.
    pub excitation_truncation_time: f64,
    /// `SetGravitationalAcceleration` of the fluid system (m/s²), (0, 0, -9.8) by default.
    pub gravity: Vec3,
    /// Wave numbers with the gravity that the compiled C++ uses: the gravity of the file
    /// whenever it differs from 9.81 m/s², also when the sea state gives another (see
    /// [HydroModel::new]). By default a nonzero `sea_state.g` is used, as documented.
    pub compiled_quirks: bool,
}

impl Default for HydroOptions {
    fn default() -> Self {
        let d = TdpfDescription::default();
        Self::from_description(&d)
    }
}

impl HydroOptions {
    /// The settings that `ChParserTdpfYAML::CreateFluidSystem` gives the fluid system.
    pub fn from_description(d: &TdpfDescription) -> Self {
        Self {
            sea_state: d.sea_state.clone(),
            eta_record: None,
            radiation: d.radiation.clone(),
            excitation_method: d.excitation_method,
            excitation_interpolation: d.excitation_interpolation,
            ramp_duration: d.ramp_duration,
            excitation_truncation_time: d.excitation_truncation_time,
            gravity: d.gravity,
            compiled_quirks: false,
        }
    }
}

/// `FsiBodyState` as the TDPF exchange reads it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyState {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    /// Angular velocity in the absolute frame (`GetAngVelParent`).
    pub angular_velocity: Vec3,
}

/// `FsiBodyForce`: force at the body reference point and moment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyForce {
    pub force: Vec3,
    pub torque: Vec3,
}

/// Sum of `a(j)·x[j]` as the column-major matrix-vector kernel of Eigen 3.4 adds it for
/// one row: sequentially within blocks of `block` columns, the block sums then added to
/// the result (blocks of all columns below 128, of 16 when a column is under 32,000
/// bytes and of 4 otherwise).
fn eigen_gemv(n: usize, rows: usize, a: impl Fn(usize) -> f64, x: &[f64]) -> f64 {
    let block = if n < 128 {
        n.max(1)
    } else if rows * 8 < 32_000 {
        16
    } else {
        4
    };
    let mut result = 0.;
    for start in (0..n).step_by(block) {
        let c = (start..(start + block).min(n)).fold(0., |c, j| c + a(j) * x[j]);
        result += c;
    }
    result
}

/// The radiation memory of `RadiationRirfConvolution` (SEA-Stack) for any number of
/// coupled degrees of freedom: the six of each body of [HydroModel], the heave of
/// [super::Heave] and the two heaves of [super::rm3::Rm3]. The kernels are those of
/// `RadiationComponent` (truncated, then smoothed and tapered by `ProcessRirfKernels`).
#[derive(Clone, Debug)]
pub(crate) struct RadiationMemory {
    /// Kernel time and trapezoid width (s).
    times: Vec<f64>,
    widths: Vec<f64>,
    /// Kernel `[row][column][step]` flattened, in N/(m/s)·s⁻¹ or the angular analogue.
    kernel: Vec<f64>,
    dofs: usize,
    /// Newest first: time and the velocities of the degrees of freedom.
    history: VecDeque<(f64, Vec<f64>)>,
    /// Largest number of samples, the new one included.
    limit: usize,
}

impl RadiationMemory {
    /// `None` unless the kernel holds `dofs × dofs × times.len()` values, the widths match
    /// the times and the limit keeps two samples.
    pub(crate) fn new(
        times: Vec<f64>,
        widths: Vec<f64>,
        kernel: Vec<f64>,
        dofs: usize,
        limit: usize,
    ) -> Option<Self> {
        let size = dofs.checked_mul(dofs)?.checked_mul(times.len())?;
        (dofs > 0 && kernel.len() == size && widths.len() == times.len() && limit >= 2).then(|| {
            Self {
                times,
                widths,
                kernel,
                dofs,
                history: VecDeque::new(),
                limit,
            }
        })
    }

    fn kernel(&self, row: usize, col: usize, step: usize) -> f64 {
        self.kernel[(row * self.dofs + col) * self.times.len() + step]
    }

    /// `RecordVelocities` with `PruneHistory`, then `ComputeForces`, on a copy: returns the
    /// number of older samples kept and the convolution `Σ K·v·width` of each row (the
    /// radiation force is its negative).
    pub(crate) fn compute(&self, time: f64, velocities: &[f64]) -> Option<(usize, Vec<f64>)> {
        let mut out = vec![0.; self.dofs];
        let keep = self.convolve(time, velocities, |row, _, term| out[row] += term)?;
        Some((keep, out))
    }

    /// [Self::compute] with, for each row, the part due to the other columns.
    pub(crate) fn compute_split(
        &self,
        time: f64,
        velocities: &[f64],
    ) -> Option<(usize, Vec<f64>, Vec<f64>)> {
        let mut out = vec![0.; self.dofs];
        let mut cross = vec![0.; self.dofs];
        let keep = self.convolve(time, velocities, |row, col, term| {
            out[row] += term;
            if row != col {
                cross[row] += term;
            }
        })?;
        Some((keep, out, cross))
    }

    /// Calls `add(row, column, term)` in the order of the C++ loops (step, column, row).
    fn convolve(
        &self,
        time: f64,
        velocities: &[f64],
        mut add: impl FnMut(usize, usize, f64),
    ) -> Option<usize> {
        if velocities.len() != self.dofs {
            return None;
        }
        let min_time = time - self.times.last().copied().unwrap_or(0.);
        // Entry 0 is the new sample, entry i > 0 the older sample i - 1.
        let mut len = self.history.len() + 1;
        let at = |i: usize| -> (f64, &[f64]) {
            if i == 0 {
                (time, velocities)
            } else {
                let (t, v) = &self.history[i - 1];
                (*t, v.as_slice())
            }
        };
        while len > 1 && at(len - 2).0 < min_time {
            len -= 1;
        }
        if len > self.limit {
            return None;
        }
        if len <= 1 {
            return Some(len - 1);
        }
        let mut index = 0;
        for (step, (&lag, &width)) in self.times.iter().zip(&self.widths).enumerate() {
            let query = time - lag;
            while index + 1 < len && at(index + 1).0 > query {
                index += 1;
            }
            if index + 1 >= len {
                break;
            }
            if width == 0. {
                continue;
            }
            let (newer_time, newer) = at(index);
            let (older_time, older) = at(index + 1);
            for col in 0..self.dofs {
                let (o, n) = (older[col], newer[col]);
                // InterpolateVelocity6D
                let v = if query == older_time {
                    o
                } else if query == newer_time {
                    n
                } else if query > older_time && query < newer_time {
                    let delta = newer_time - older_time;
                    let w = if delta != 0. {
                        (newer_time - query) / delta
                    } else {
                        0.
                    };
                    w * o + (1. - w) * n
                } else {
                    // InterpolateVelocity6D throws: the query is not bracketed (a kernel
                    // time before zero asks for a velocity after the newest sample).
                    return None;
                };
                let scale = v * width;
                if scale == 0. {
                    continue;
                }
                for row in 0..self.dofs {
                    add(row, col, self.kernel(row, col, step) * scale);
                }
            }
        }
        Some(len - 1)
    }

    /// Records the sample of a successful [Self::compute] that kept `keep` older samples.
    pub(crate) fn commit(&mut self, time: f64, velocities: Vec<f64>, keep: usize) {
        self.history.truncate(keep);
        self.history.push_front((time, velocities));
    }

    pub(crate) fn clear(&mut self) {
        self.history.clear();
    }

    #[cfg(test)]
    pub(crate) fn len(&self) -> usize {
        self.history.len()
    }
}

/// `ProcessRirfKernels` on one kernel series.
fn process_kernel(raw: &[f64], options: &Radiation) -> Vec<f64> {
    let n = raw.len();
    let smoothed = match options.smoothing_type.as_str() {
        "none" => raw.to_vec(),
        "moving_average" => {
            let half = (options.smoothing_window.max(3) / 2) as usize;
            (0..n)
                .map(|s| {
                    let (a, b) = (s.saturating_sub(half), (s + half).min(n - 1));
                    raw[a..=b].iter().fold(0., |sum, v| sum + v) / (b - a + 1) as f64
                })
                .collect()
        }
        // Any other name selects the 5-point Savitzky-Golay filter, as in the C++.
        _ if n >= 5 => {
            const SG5: [f64; 5] = [-3. / 35., 12. / 35., 17. / 35., 12. / 35., -3. / 35.];
            let mut k = raw.to_vec();
            for s in 2..n - 2 {
                k[s] = SG5[0] * raw[s - 2]
                    + SG5[1] * raw[s - 1]
                    + SG5[2] * raw[s]
                    + SG5[3] * raw[s + 1]
                    + SG5[4] * raw[s + 2];
            }
            k
        }
        _ => raw.to_vec(),
    };
    if !options.taper_enabled {
        return smoothed;
    }
    let clamp = |f: f64, lo: i64| ((f * n as f64).floor() as i64).clamp(lo, n as i64);
    let start = clamp(options.taper_start_fraction, 0);
    let end = clamp(options.taper_end_fraction, start);
    let len = end - start;
    let a = options.taper_final_amplitude;
    smoothed
        .iter()
        .enumerate()
        .map(|(s, &v)| {
            let s = s as i64;
            if s >= start && s < end && len > 0 {
                let frac = (s - start) as f64 / len as f64;
                v * (a + (1. - a) * 0.5 * (1. + (PI * frac).cos()))
            } else if s >= end {
                0.
            } else {
                v
            }
        })
        .collect()
}

/// Frequency-domain excitation (`ExcitationComponent`) or IRF convolution
/// (`ExcitationIrfComponent`).
#[derive(Clone, Debug)]
enum Excitation {
    None,
    Frequency {
        /// Per body: 6 × components, row-major.
        re: Vec<Vec<f64>>,
        im: Vec<Vec<f64>>,
        ramp: f64,
    },
    Impulse {
        times: Vec<f64>,
        /// Per body: kernel 6 × steps row-major (N/m/s) and widths (s).
        kernel: Vec<Vec<f64>>,
        widths: Vec<Vec<f64>>,
        /// cos and sin of omega·tau, steps × components row-major.
        cos: Vec<f64>,
        sin: Vec<f64>,
        ramp: f64,
    },
}

/// The hydrodynamic model of `ChFsiFluidSystemTDPF`.
#[derive(Clone, Debug)]
pub struct HydroModel {
    bodies: usize,
    rho: f64,
    /// Per body: equilibrium (cg of the file), cg to cb, stiffness 6×6 (non-dimensional),
    /// buoyancy force.
    equilibrium: Vec<Vec3>,
    cg_to_cb: Vec<Vec3>,
    stiffness: Vec<[[f64; 6]; 6]>,
    buoyancy: Vec<Vec3>,
    rho_g: f64,
    added_mass: Vec<Vec<f64>>,
    wave: WaveField,
    radiation: Option<RadiationMemory>,
    /// `RadiationStateSpaceComponent`, in place of `radiation` with `STATE_SPACE`.
    state_space: Option<StateSpace>,
    /// Interval of the first state-space evaluation (s): the step of [Self::set_step], or
    /// `kFallbackDt` with `compiled_quirks` or without a step.
    first_step: Option<f64>,
    compiled_quirks: bool,
    excitation: Excitation,
    /// True after the first evaluation of the current exchange (`m_state_refreshed`).
    time: f64,
}

/// The six excitation transfer functions of every body for each component:
/// `InterpolateExcitationTransfer`.
fn transfer(
    data: &BemioData,
    files: &[BemioBody],
    components: &[WaveComponent],
    polar: bool,
) -> (Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let n = components.len();
    let freq = files
        .first()
        .map(|b| b.frequencies.as_slice())
        .unwrap_or(&[]);
    let dirs = &data.wave_directions;
    let nd = dirs.len();
    let mut re_all = Vec::new();
    let mut im_all = Vec::new();
    for b in files {
        let mut re = vec![0.; 6 * n];
        let mut im = vec![0.; 6 * n];
        for (ci, c) in components.iter().enumerate() {
            let (f_lo, f_hi, f_frac) = frequency_bracket(freq, c.omega);
            let (mut h_lo, mut h_hi, mut h_frac) = (0, 0, 0.);
            if nd > 1 {
                let mut dir = c.direction % TAU;
                if dir < 0. {
                    dir += TAU;
                }
                let pos = dirs.partition_point(|&d| d < dir);
                if pos == 0 || pos == nd {
                    h_lo = nd - 1;
                    h_hi = 0;
                    let gap = (dirs[0] + TAU) - dirs[h_lo];
                    if gap > 1e-12 {
                        let mut dist = dir - dirs[h_lo];
                        if dist < 0. {
                            dist += TAU;
                        }
                        h_frac = (dist / gap).clamp(0., 1.);
                    }
                } else {
                    h_lo = pos - 1;
                    h_hi = pos;
                    if (dirs[h_hi] - dirs[h_lo]).abs() > 1e-12 {
                        h_frac = ((dir - dirs[h_lo]) / (dirs[h_hi] - dirs[h_lo])).clamp(0., 1.);
                    }
                }
            }
            for dof in 0..6 {
                let at = |h: usize, f: usize| {
                    let m = b.excitation_mag.get([dof, h, f]).unwrap_or(0.);
                    let p = b.excitation_phase.get([dof, h, f]).unwrap_or(0.);
                    (m, p)
                };
                let (r, i) = if polar {
                    let freq_interp = |h| {
                        let ((m0, p0), (m1, p1)) = (at(h, f_lo), at(h, f_hi));
                        (m0 + f_frac * (m1 - m0), p0 + f_frac * (p1 - p0))
                    };
                    let (m_lo, p_lo) = freq_interp(h_lo);
                    let (m, p) = if h_lo == h_hi {
                        (m_lo, p_lo)
                    } else {
                        let (m_hi, p_hi) = freq_interp(h_hi);
                        (m_lo + h_frac * (m_hi - m_lo), p_lo + h_frac * (p_hi - p_lo))
                    };
                    (m * p.cos(), -m * p.sin())
                } else {
                    let freq_interp = |h| {
                        let ((m0, p0), (m1, p1)) = (at(h, f_lo), at(h, f_hi));
                        let (r0, i0) = (m0 * p0.cos(), -m0 * p0.sin());
                        let (r1, i1) = (m1 * p1.cos(), -m1 * p1.sin());
                        (r0 + f_frac * (r1 - r0), i0 + f_frac * (i1 - i0))
                    };
                    let (r_lo, i_lo) = freq_interp(h_lo);
                    if h_lo == h_hi {
                        (r_lo, i_lo)
                    } else {
                        let (r_hi, i_hi) = freq_interp(h_hi);
                        (r_lo + h_frac * (r_hi - r_lo), i_lo + h_frac * (i_hi - i_lo))
                    }
                };
                re[dof * n + ci] = r;
                im[dof * n + ci] = i;
            }
        }
        re_all.push(re);
        im_all.push(im);
    }
    (re_all, im_all)
}

/// The frequency interval and fraction of `InterpolateExcitationTransfer` on an evenly
/// spaced grid: the index from the end frequencies and the sample count, clamped to the
/// grid, so that values outside it take the end samples. One sample is constant.
pub(crate) fn frequency_bracket(freq: &[f64], omega: f64) -> (usize, usize, f64) {
    let nf = freq.len();
    if nf < 2 {
        return (0, 0, 0.);
    }
    let range = freq[nf - 1] - freq[0];
    let idx = if range > 0. {
        (omega - freq[0]) / range * (nf - 1) as f64
    } else {
        0.
    };
    let lo = (idx.floor() as i64).clamp(0, nf as i64 - 2) as usize;
    (lo, lo + 1, (idx - lo as f64).clamp(0., 1.))
}

/// True if the components have two headings whose cosine or sine differ by more than
/// 1e-5 (`WaveComponentsHaveMultipleDistinctHeadings`).
fn multi_heading(components: &[WaveComponent]) -> bool {
    let Some(first) = components.first() else {
        return false;
    };
    let (s0, c0) = first.direction.sin_cos();
    components.iter().skip(1).any(|c| {
        let (s1, c1) = c.direction.sin_cos();
        (c1 - c0).abs() > 1e-5 || (s1 - s0).abs() > 1e-5
    })
}

impl HydroModel {
    /// `ChFsiFluidSystemTDPF::Initialize` with `bodies` FSI bodies on the hydrodynamic data
    /// of a BEMIO file read for (at least) that many bodies. `Err` carries the reason where
    /// the C++ throws, for an unported option or above the limits of this module.
    pub fn new(data: &BemioData, bodies: usize, options: &HydroOptions) -> Result<Self, String> {
        if bodies == 0 || bodies > MAX_BODIES || data.bodies.len() < bodies {
            return Err(format!(
                "expected 1 to {MAX_BODIES} bodies, at most the {} of the file",
                data.bodies.len()
            ));
        }
        let files = &data.bodies[..bodies];
        let g = options.gravity;
        if !g.is_finite() || !data.rho.is_finite() || !data.g.is_finite() {
            return Err("gravity and density must be finite".into());
        }
        let n6 = 6 * bodies;
        let mut equilibrium = Vec::new();
        let mut cg_to_cb = Vec::new();
        let mut stiffness = Vec::new();
        let mut buoyancy = Vec::new();
        let mut added_mass = Vec::new();
        for b in files {
            let v3 = |v: &[f64]| (v.len() >= 3).then(|| Vec3::new(v[0], v[1], v[2]));
            let (Some(cg), Some(cb)) = (v3(&b.cg), v3(&b.cb)) else {
                return Err("cg and cb need three components".into());
            };
            if b.lin_matrix.dims != [6, 6]
                || b.inf_added_mass.dims[0] != 6
                || ![6, n6].contains(&b.inf_added_mass.dims[1])
            {
                return Err("hydrostatic stiffness must be 6×6 and added mass 6×6 or 6×6N".into());
            }
            equilibrium.push(cg);
            cg_to_cb.push(cb - cg);
            stiffness.push(std::array::from_fn(|i| {
                std::array::from_fn(|j| b.lin_matrix.values[6 * i + j])
            }));
            buoyancy.push(data.rho * b.disp_vol * Vec3::new(-g.x, -g.y, -g.z));
            added_mass.push(b.inf_added_mass.values.clone());
        }
        let rho_g = data.rho * g.norm();
        // Sea state: ComponentSampler::Build and LinearDirectionalWaveField.
        let def = &options.sea_state;
        let still = matches!(def.kind.as_str(), "" | "none" | "no_wave");
        let mut wave = WaveField {
            components: Vec::new(),
            depth: 0.,
        };
        if !still {
            let mut def = def.clone();
            if def.depth == 0. {
                def.depth = data.water_depth;
            }
            // ChTdpfSeaState::g documents 0 as "take the value of the file". The compiled
            // builder also replaces 9.81 (hydro_model_builder.cpp:319), and
            // LinearDirectionalWaveField::ApplySimulationEnvironment then recomputes the
            // wave numbers with the gravity of the file unless it equals the 9.81 m/s² of
            // WaveBase (linear_directional_wave_field.cpp:283-292).
            let g_wave = if options.compiled_quirks {
                if def.g == 0. || def.g == 9.81 {
                    def.g = data.g;
                }
                if (data.g - 9.81).abs() > 1e-12 {
                    data.g
                } else {
                    def.g
                }
            } else {
                if def.g == 0. {
                    def.g = data.g;
                }
                def.g
            };
            let components = match (&options.eta_record, def.eta_file_path.is_empty()) {
                (_, true) => waves::sample(&def, def.depth, g_wave)?,
                (Some(record), false) => waves::sample_eta(record, &def, def.depth, g_wave)?,
                (None, false) => {
                    return Err("the elevation record of eta_file_path is missing".into())
                }
            };
            wave = WaveField {
                components,
                depth: def.depth,
            };
        }
        let state_space_method = options.radiation.method == RadiationMethod::StateSpace;
        if state_space_method
            && (options.radiation.smoothing_type != "none" || options.radiation.taper_enabled)
        {
            // HydroModelBuilder::Build throws.
            return Err("kernel smoothing and taper apply only to RIRF convolution".into());
        }
        // Radiation: kernels truncated at the first time above the truncation time.
        let times = files[0].rirf_time.clone();
        if times.is_empty() {
            return Err("radiation is enabled but the RIRF data is empty".into());
        }
        for b in &files[1..] {
            if b.rirf_time
                .iter()
                .zip(&times)
                .any(|(a, t)| (a - t).abs() > 1e-10)
            {
                return Err("RIRF time vectors differ between bodies".into());
            }
        }
        let mut widths = waves::widths(&times);
        let mut times = times;
        let truncation = options.radiation.truncation_time;
        if truncation > 0. && !state_space_method {
            if let Some(keep) = times.iter().position(|&t| t > truncation) {
                times.truncate(keep);
                widths.truncate(keep);
            }
        }
        let steps = times.len();
        if n6.saturating_mul(n6).saturating_mul(steps) > MAX_TABLE {
            return Err(format!("the radiation kernels exceed {MAX_TABLE} values"));
        }
        if options.radiation.smoothing_type == "moving_average" {
            let window = 2 * (options.radiation.smoothing_window.max(3) / 2) as usize + 1;
            let work = (n6 * n6).saturating_mul(steps.saturating_mul(window.min(steps)));
            if work > MAX_SMOOTHING_WORK {
                return Err(format!(
                    "the moving-average smoothing exceeds {MAX_SMOOTHING_WORK} additions"
                ));
            }
        }
        let process = options.radiation.smoothing_type != "none" || options.radiation.taper_enabled;
        let mut kernel = vec![0.; n6 * n6 * steps];
        for (body, b) in files.iter().enumerate() {
            if b.rirf.dims[0] != 6 || b.rirf.dims[1] < n6 || b.rirf.dims[2] < steps {
                return Err("RIRF tensor must be 6 × 6N × steps".into());
            }
            for row in 0..6 {
                for col in 0..n6 {
                    let raw: Vec<f64> = (0..steps)
                        .map(|s| b.rirf.get([row, col, s]).unwrap_or(0.) * data.rho)
                        .collect();
                    let k = if process {
                        process_kernel(&raw, &options.radiation)
                    } else {
                        raw
                    };
                    let at = ((6 * body + row) * n6 + col) * steps;
                    kernel[at..at + steps].copy_from_slice(&k);
                }
            }
        }
        let (radiation, state_space) = if state_space_method {
            let fitted = StateSpace::new(&kernel, n6, &times, &options.radiation)?;
            (None, Some(fitted))
        } else {
            let memory =
                RadiationMemory::new(times, widths, kernel, n6, (MAX_TABLE / (n6 + 4)).max(2));
            if memory.is_none() {
                return Err("the radiation kernels do not match the RIRF times".into());
            }
            (memory, None)
        };
        // Excitation method (HydroModelBuilder::Build).
        let mut excitation = Excitation::None;
        if !still {
            let comps = &wave.components;
            let ramp = options.ramp_duration;
            let resolved = match options.excitation_method {
                ExcitationMethod::Auto if !wave.is_regular() && !multi_heading(comps) => {
                    ExcitationMethod::IrfConvolution
                }
                ExcitationMethod::Auto => ExcitationMethod::FrequencyDomain,
                m => m,
            };
            if resolved == ExcitationMethod::IrfConvolution {
                let mut times = files[0].excitation_irf_time.clone();
                let cut = options.excitation_truncation_time;
                let keep = (cut > 0.)
                    .then(|| times.iter().position(|&t| t > cut))
                    .flatten()
                    .unwrap_or(times.len());
                times.truncate(keep);
                let nt = times.len();
                if nt.saturating_mul(comps.len()) > MAX_TABLE {
                    return Err(format!("the excitation tables exceed {MAX_TABLE} values"));
                }
                let mut kernel = Vec::new();
                let mut widths_all = Vec::new();
                for b in files {
                    let t = &b.excitation_irf_time[..keep.min(b.excitation_irf_time.len())];
                    let w = match t.len() {
                        0 => Vec::new(),
                        1 => vec![0.],
                        n => (0..n)
                            .map(|i| match i {
                                0 => 0.5 * (t[1] - t[0]),
                                _ if i == n - 1 => 0.5 * (t[n - 1] - t[n - 2]),
                                _ => 0.5 * (t[i + 1] - t[i - 1]),
                            })
                            .collect(),
                    };
                    if t.len() < nt || b.excitation_irf.dims[0] < 6 || b.excitation_irf.dims[1] < nt
                    {
                        return Err("excitation IRF shorter than that of the first body".into());
                    }
                    kernel.push(
                        (0..6 * nt)
                            .map(|i| b.excitation_irf.get([i / nt, i % nt]).unwrap_or(0.))
                            .collect(),
                    );
                    widths_all.push(w);
                }
                let mut cos = Vec::with_capacity(nt * comps.len());
                let mut sin = Vec::with_capacity(nt * comps.len());
                for &tau in &times {
                    for c in comps {
                        let (s, co) = (c.omega * tau).sin_cos();
                        cos.push(co);
                        sin.push(s);
                    }
                }
                excitation = Excitation::Impulse {
                    times,
                    kernel,
                    widths: widths_all,
                    cos,
                    sin,
                    ramp,
                };
            } else {
                if comps.is_empty() || files[0].frequencies.is_empty() {
                    return Err(
                        "frequency-domain excitation needs wave components and excitation data"
                            .into(),
                    );
                }
                if (6 * bodies).saturating_mul(comps.len()) > MAX_TABLE {
                    return Err(format!("the excitation tables exceed {MAX_TABLE} values"));
                }
                let polar = options.excitation_interpolation == ExcitationInterpolation::Polar;
                let (re, im) = transfer(data, files, comps, polar);
                excitation = Excitation::Frequency { re, im, ramp };
            }
        }
        Ok(Self {
            bodies,
            rho: data.rho,
            equilibrium,
            cg_to_cb,
            stiffness,
            buoyancy,
            rho_g,
            added_mass,
            wave,
            radiation,
            state_space,
            first_step: None,
            compiled_quirks: options.compiled_quirks,
            excitation,
            time: f64::NEG_INFINITY,
        })
    }

    pub fn bodies(&self) -> usize {
        self.bodies
    }

    /// Center of gravity of `body` in the file (m): the position of zero hydrostatic
    /// restoring force besides buoyancy.
    pub fn equilibrium(&self, body: usize) -> Option<Vec3> {
        self.equilibrium.get(body).copied()
    }

    /// Water density of the file (kg/m³).
    pub fn rho(&self) -> f64 {
        self.rho
    }

    /// The wave field (no component in still water).
    pub fn wave(&self) -> &WaveField {
        &self.wave
    }

    /// The co-simulation step (s) of `OnDoStepDynamics(time, step)`: the state-space radiation
    /// integrates its first evaluation after a reset over it (radiation_ss_component.cpp:189
    /// uses 0.001 s whatever the step; `compiled_quirks` keeps that). `false`, with the model
    /// unchanged, for a step that is not positive and finite.
    pub fn set_step(&mut self, step: f64) -> bool {
        if !(step > 0. && step.is_finite()) {
            return false;
        }
        self.first_step = Some(step);
        true
    }

    /// The fitted state-space radiation (`STATE_SPACE`), if selected.
    pub fn state_space(&self) -> Option<&StateSpace> {
        self.state_space.as_ref()
    }

    /// True if the excitation is the convolution of the excitation IRF.
    pub fn excitation_by_impulse_response(&self) -> bool {
        matches!(self.excitation, Excitation::Impulse { .. })
    }

    /// Infinite-frequency added mass of `body`, 6 × 6N row-major (kg, kg·m, kg·m²), as
    /// `ChFsiSystemTDPF::Initialize` passes it to `ChLoadHydrodynamics`.
    pub fn added_mass_row(&self, body: usize) -> Option<&[f64]> {
        self.added_mass.get(body).map(Vec::as_slice)
    }

    /// `GetInfiniteFrequencyAddedMass`: the diagonal 6×6 block of `body`.
    pub fn added_mass(&self, body: usize) -> Option<[[f64; 6]; 6]> {
        let m = self.added_mass.get(body)?;
        let cols = m.len() / 6;
        let col0 = if cols == 6 { 0 } else { 6 * body };
        Some(std::array::from_fn(|i| {
            std::array::from_fn(|j| m[i * cols + col0 + j])
        }))
    }

    /// Resets the radiation history and the exchange time.
    pub fn reset(&mut self) {
        if let Some(r) = &mut self.radiation {
            r.clear();
        }
        if let Some(r) = &mut self.state_space {
            r.reset();
        }
        self.time = f64::NEG_INFINITY;
    }

    /// `ChFsiFluidSystemTDPF::OnDoStepDynamics(time)` after `LoadSolidStates(states)`: the
    /// hydrodynamic loads at `time`. `None` (with the model unchanged) for a wrong body
    /// count, nonfinite input, a time not after the previous one (the C++ throws for an
    /// equal time) or a radiation history above [MAX_TABLE] values.
    pub fn evaluate(&mut self, states: &[BodyState], time: f64) -> Option<Vec<BodyForce>> {
        let (forces, pending) = self.prepare(states, time, self.first_step)?;
        self.commit(pending);
        Some(forces)
    }

    /// Records the radiation sample of a successful [Self::prepare].
    pub(crate) fn commit(&mut self, pending: Pending) {
        if let (Some(memory), Some((keep, velocities))) = (&mut self.radiation, pending.history) {
            memory.commit(pending.time, velocities, keep);
        }
        if let (Some(ss), Some(states)) = (&mut self.state_space, pending.modes) {
            ss.commit(pending.time, states);
        }
        self.time = pending.time;
    }

    /// [Self::evaluate] without changing the model: the loads and the sample to commit.
    /// `step` is the co-simulation step (s) of `OnDoStepDynamics(time, step)`.
    pub(crate) fn prepare(
        &self,
        states: &[BodyState],
        time: f64,
        step: Option<f64>,
    ) -> Option<(Vec<BodyForce>, Pending)> {
        if states.len() != self.bodies || !time.is_finite() || time <= self.time {
            return None;
        }
        if !states.iter().all(|s| {
            s.position.is_finite()
                && s.rotation.is_finite()
                && s.velocity.is_finite()
                && s.angular_velocity.is_finite()
        }) {
            return None;
        }
        let mut out = vec![BodyForce::default(); self.bodies];
        // Hydrostatics.
        for (b, (s, f)) in states.iter().zip(out.iter_mut()).enumerate() {
            let e = self.equilibrium[b];
            let r = s.rotation.cardan_xyz()?;
            let d = [
                s.position.x - e.x,
                s.position.y - e.y,
                s.position.z - e.z,
                r.x,
                r.y,
                r.z,
            ];
            let k = &self.stiffness[b];
            let row = |i: usize| -self.rho_g * (0..6).fold(0., |sum, j| sum + k[i][j] * d[j]);
            f.force = Vec3::new(row(0), row(1), row(2)) + self.buoyancy[b];
            f.torque = Vec3::new(row(3), row(4), row(5)) + self.cg_to_cb[b].cross(self.buoyancy[b]);
        }
        // Radiation.
        let mut history = None;
        if let Some(memory) = &self.radiation {
            let velocities: Vec<f64> = states
                .iter()
                .flat_map(|s| {
                    [
                        s.velocity.x,
                        s.velocity.y,
                        s.velocity.z,
                        s.angular_velocity.x,
                        s.angular_velocity.y,
                        s.angular_velocity.z,
                    ]
                })
                .collect();
            let (keep, forces) = memory.compute(time, &velocities)?;
            for (b, f) in out.iter_mut().enumerate() {
                f.force -= Vec3::new(forces[6 * b], forces[6 * b + 1], forces[6 * b + 2]);
                f.torque -= Vec3::new(forces[6 * b + 3], forces[6 * b + 4], forces[6 * b + 5]);
            }
            history = Some((keep, velocities));
        }
        let mut modes = None;
        if let Some(ss) = &self.state_space {
            let velocities: Vec<f64> = states
                .iter()
                .flat_map(|s| {
                    [
                        s.velocity.x,
                        s.velocity.y,
                        s.velocity.z,
                        s.angular_velocity.x,
                        s.angular_velocity.y,
                        s.angular_velocity.z,
                    ]
                })
                .collect();
            let first = match step {
                Some(h) if !self.compiled_quirks && h > 0. && h.is_finite() => h,
                _ => super::state_space::FALLBACK_DT,
            };
            let (forces, next) = ss.compute(time, &velocities, first);
            for (b, f) in out.iter_mut().enumerate() {
                f.force -= Vec3::new(forces[6 * b], forces[6 * b + 1], forces[6 * b + 2]);
                f.torque -= Vec3::new(forces[6 * b + 3], forces[6 * b + 4], forces[6 * b + 5]);
            }
            modes = Some(next);
        }
        // Excitation.
        let comps = &self.wave.components;
        let n = comps.len();
        match &self.excitation {
            Excitation::None => {}
            Excitation::Frequency { re, im, ramp } => {
                let theta: Vec<f64> = comps.iter().map(|c| c.phase - c.omega * time).collect();
                let wc: Vec<f64> = comps
                    .iter()
                    .zip(&theta)
                    .map(|(c, t)| c.amplitude * t.cos())
                    .collect();
                let ws: Vec<f64> = comps
                    .iter()
                    .zip(&theta)
                    .map(|(c, t)| c.amplitude * t.sin())
                    .collect();
                let factor = if *ramp > 0. && time < *ramp {
                    if time <= 0. {
                        0.
                    } else {
                        0.5 * (1. - (PI * time / ramp).cos())
                    }
                } else {
                    1.
                };
                for (b, f) in out.iter_mut().enumerate() {
                    for dof in 0..6 {
                        let fr = eigen_gemv(n, 6, |j| re[b][dof * n + j], &wc);
                        let fi = eigen_gemv(n, 6, |j| im[b][dof * n + j], &ws);
                        add_dof(f, dof, (fr - fi) * factor);
                    }
                }
            }
            Excitation::Impulse {
                times,
                kernel,
                widths,
                cos,
                sin,
                ramp,
            } => {
                let nt = times.len();
                if nt > 0 {
                    let theta: Vec<f64> = comps.iter().map(|c| c.phase - c.omega * time).collect();
                    let ac: Vec<f64> = comps
                        .iter()
                        .zip(&theta)
                        .map(|(c, t)| c.amplitude * t.cos())
                        .collect();
                    let as_: Vec<f64> = comps
                        .iter()
                        .zip(&theta)
                        .map(|(c, t)| c.amplitude * t.sin())
                        .collect();
                    let eta: Vec<f64> = (0..nt)
                        .map(|s| {
                            let e = eigen_gemv(n, nt, |j| cos[s * n + j], &ac);
                            let e = eigen_sub(n, nt, e, |j| sin[s * n + j], &as_);
                            let t = time - times[s];
                            let r = if *ramp <= 0. || t >= *ramp {
                                1.
                            } else if t <= 0. {
                                0.
                            } else {
                                t / ramp
                            };
                            if *ramp > 0. {
                                e * r
                            } else {
                                e
                            }
                        })
                        .collect();
                    for (b, f) in out.iter_mut().enumerate() {
                        for dof in 0..6 {
                            let mut sum = 0.;
                            for (s, &e) in eta.iter().enumerate() {
                                let w = widths[b][s];
                                if w != 0. {
                                    sum += kernel[b][dof * nt + s] * e * w;
                                }
                            }
                            add_dof(f, dof, sum);
                        }
                    }
                }
            }
        }
        if !out
            .iter()
            .all(|f| f.force.is_finite() && f.torque.is_finite())
        {
            return None;
        }
        Some((
            out,
            Pending {
                time,
                history,
                modes,
            },
        ))
    }
}

/// The radiation sample of one evaluation, recorded by [HydroModel::commit].
pub(crate) struct Pending {
    time: f64,
    history: Option<(usize, Vec<f64>)>,
    modes: Option<Vec<f64>>,
}

/// `result - Σ a(j)·x[j]` with the blocking of [eigen_gemv] (Eigen's `-=` of a product).
fn eigen_sub(n: usize, rows: usize, mut result: f64, a: impl Fn(usize) -> f64, x: &[f64]) -> f64 {
    let block = if n < 128 {
        n.max(1)
    } else if rows * 8 < 32_000 {
        16
    } else {
        4
    };
    for start in (0..n).step_by(block) {
        let c = (start..(start + block).min(n)).fold(0., |c, j| c + a(j) * x[j]);
        result -= c;
    }
    result
}

fn add_dof(f: &mut BodyForce, dof: usize, v: f64) {
    match dof {
        0 => f.force.x += v,
        1 => f.force.y += v,
        2 => f.force.z += v,
        3 => f.torque.x += v,
        4 => f.torque.y += v,
        _ => f.torque.z += v,
    }
}
