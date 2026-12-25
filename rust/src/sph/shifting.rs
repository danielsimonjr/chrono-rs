//! Particle shifting and density re-initialisation of
//! `src/chrono_fsi/sph/physics/SphForceWCSPH.cu`: `Calc_Shifting_D` with
//! `ShiftingAccumulateNeighborContrib` for the five shifting methods, and the
//! Shepard density of `calcRho_kernel`.
//!
//! Every function takes plain slices and a neighbor list in the layout of the
//! upstream kernels: `start` holds n + 1 offsets into `list`, and the first
//! entry of each list is the marker itself (the shifting loop skips it by
//! position, the density loop by index). Units are SI. The upstream code
//! writes several constants as `float` literals (`0.05f`, `1e-9f`, `-0.1f`),
//! and the port keeps their single-precision values.
//!
//! `calcRho_kernel` writes the new density only when its argument
//! `density_reinit` is zero, but `SphForceWCSPH::ForceSPH` passes its step
//! counter after the test `counter >= density_reinit_steps`, so the kernel is
//! a no-op unless `density_reinit_steps` is zero, and then only at the first
//! step. [reinitialized_density] gives the value that the kernel writes when
//! the argument is zero. An SPH marker without fluid neighbors gets the density
//! zero there (0 / 1e-7), as in the C++ code.
//!
//! `DIFFUSION_XSPH` is documented as the sum of the diffusion and the XSPH
//! velocities (fsi_sph_parameter_selection.md), but the XSPH sum of
//! ShiftingAccumulateNeighborContrib (SphForceWCSPH.cu:1650) only runs for `XSPH`
//! and `PPST_XSPH`, so the compiled method adds a zero XSPH term. The documented
//! sum is the default: the diffusion part reads all neighbors and the XSPH part
//! the fluid neighbors, as each method does alone. [Params::compiled_quirks]
//! gives the compiled result.

use super::{crm::Error, grid::periodic_distance, is_fluid, length, Kernel};
use crate::math::Vec3;

/// Shifting methods in the order of `ShiftingMethod` (without `NONE`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    Ppst,
    Xsph,
    PpstXsph,
    Diffusion,
    DiffusionXsph,
}

impl Method {
    fn xsph(self) -> bool {
        matches!(self, Self::Xsph | Self::PpstXsph | Self::DiffusionXsph)
    }

    fn ppst(self) -> bool {
        matches!(self, Self::Ppst | Self::PpstXsph)
    }

    fn diffusion(self) -> bool {
        matches!(self, Self::Diffusion | Self::DiffusionXsph)
    }
}

/// Parameters read by the shifting and density functions, from `ChFsiParamsSPH`.
#[derive(Clone, Copy, Debug)]
pub struct Params {
    pub method: Method,
    pub kernel: Kernel,
    /// Kernel length h (m).
    pub h: f64,
    /// Support radius over h.
    pub h_multiplier: f64,
    /// Initial spacing d0 (m).
    pub d0: f64,
    pub marker_mass: f64,
    /// `epsMinMarkersDis`: minimum marker distance over h.
    pub eps_min_dis: f64,
    pub xsph_eps: f64,
    pub ppst_push: f64,
    pub ppst_pull: f64,
    /// Fickian coefficient A of the diffusion method.
    pub diffusion_a: f64,
    /// Upper (AFSM) and lower (AFST) anchor of the free-surface taper.
    pub afsm: f64,
    pub afst: f64,
    /// Step size dT (s).
    pub dt: f64,
    /// Box length of each periodic axis, zero for the others.
    pub periods: Vec3,
    /// Reproduce the compiled `DIFFUSION_XSPH`, which drops the XSPH term.
    pub compiled_quirks: bool,
}

impl Params {
    /// Number of values in the flat layout of [Params::from_values].
    pub const VALUES: usize = 18;

    /// Decode the flat layout: method (1 PPST, 2 XSPH, 3 PPST_XSPH, 4
    /// DIFFUSION, 5 DIFFUSION_XSPH), kernel (0..3), h, h multiplier, d0, marker
    /// mass, eps, XSPH eps, PPST push, PPST pull, diffusion A, AFSM, AFST, dT
    /// the periods (3) and the compiled-quirks flag (0 or 1). Returns `None`
    /// for a wrong length, a non-finite value, an unknown code, or a
    /// non-positive h, h multiplier, d0, mass or dT.
    pub fn from_values(v: &[f64]) -> Option<Self> {
        let v: &[f64; Self::VALUES] = v.try_into().ok()?;
        let code =
            |x: f64, n: usize| (x.fract() == 0.0 && x >= 0.0 && x < n as f64).then_some(x as usize);
        let method = [
            Method::Ppst,
            Method::Xsph,
            Method::PpstXsph,
            Method::Diffusion,
            Method::DiffusionXsph,
        ][code(v[0], 6)?.checked_sub(1)?];
        let params = Self {
            method,
            kernel: [
                Kernel::Quadratic,
                Kernel::CubicSpline,
                Kernel::QuinticSpline,
                Kernel::Wendland,
            ][code(v[1], 4)?],
            h: v[2],
            h_multiplier: v[3],
            d0: v[4],
            marker_mass: v[5],
            eps_min_dis: v[6],
            xsph_eps: v[7],
            ppst_push: v[8],
            ppst_pull: v[9],
            diffusion_a: v[10],
            afsm: v[11],
            afst: v[12],
            dt: v[13],
            periods: Vec3::new(v[14], v[15], v[16]),
            compiled_quirks: code(v[17], 2)? == 1,
        };
        params.valid().then_some(params)
    }

    pub(super) fn valid(&self) -> bool {
        let positive = [
            self.h,
            self.h_multiplier,
            self.d0,
            self.marker_mass,
            self.dt,
        ];
        let finite = [
            self.eps_min_dis,
            self.xsph_eps,
            self.ppst_push,
            self.ppst_pull,
            self.diffusion_a,
            self.afsm,
            self.afst,
        ];
        positive.iter().all(|x| x.is_finite() && *x > 0.0)
            && finite.iter().all(|x| x.is_finite())
            && self.periods.is_finite()
    }
}

/// The state of all markers, one entry per marker.
#[derive(Clone, Copy, Debug)]
pub struct State<'a> {
    pub position: &'a [Vec3],
    pub velocity: &'a [Vec3],
    /// Density, pressure, viscosity, marker code.
    pub rho_pres_mu: &'a [[f64; 4]],
}

/// The PPST push of a neighbor at distance `d` along `dist3` (a - b): the
/// fictitious sphere has the diameter 1.241 d0, and neighbors beyond 1.25 of
/// it give zero. `push` applies to an overlap, `pull` to a gap, and the gap is
/// cut at -0.1 (`-0.1f`).
pub fn ppst_pair(d0: f64, push: f64, pull: f64, dist3: Vec3, d: f64) -> Vec3 {
    let fictitious = d0 * 1.241;
    if d < 1.25 * fictitious {
        let delta = (fictitious - d) * (1. / fictitious);
        let beta = if delta > 0. { push } else { pull };
        (beta * delta.max(f64::from(-0.1_f32))) * (dist3 / d)
    } else {
        Vec3::ZERO
    }
}

/// The PPST post-processing of Calc_Shifting_D: the sum scaled by the travel
/// |v| dT, cut to 0.05 (`0.05f`) of the travel, and returned as a velocity.
pub fn ppst_limit(sum: Vec3, speed: f64, dt: f64) -> Vec3 {
    let travel = speed * dt;
    let mut shift = sum * travel;
    let upper = f64::from(0.05_f32) * travel;
    let current = length(shift);
    if current > upper {
        shift *= upper / (current + f64::from(1e-9_f32));
    }
    shift / dt
}

/// The free-surface taper of the diffusion methods: zero at or below `afst`,
/// one at or above `afsm`, linear between. Equal anchors give a step at the
/// anchor and NaN gives zero, as with `fmin(fmax(ramp, 0), 1)`.
pub fn diffusion_taper(nabla_r: f64, afst: f64, afsm: f64) -> f64 {
    let ramp = (nabla_r - afst) / (afsm - afst);
    if ramp.is_nan() {
        0.
    } else {
        ramp.clamp(0., 1.)
    }
}

fn neighbors<'a>(
    s: &State,
    start: &[u32],
    list: &'a [u32],
    index: usize,
) -> Result<&'a [u32], Error> {
    let n = s.position.len();
    if s.velocity.len() != n || s.rho_pres_mu.len() != n || start.len() != n + 1 || index >= n {
        return Err(Error::InvalidInput);
    }
    let (first, last) = (start[index] as usize, start[index + 1] as usize);
    let range = list.get(first..last).ok_or(Error::InvalidInput)?;
    if range.iter().any(|&j| j as usize >= n) {
        return Err(Error::InvalidInput);
    }
    Ok(range)
}

/// Calc_Shifting_D for the marker `index`: the shifting velocity (m/s) of a
/// fluid marker, zero for the others. `divergence` holds the position
/// divergence of each marker (CfdCalcRHS_D), which the diffusion methods taper
/// with. The first entry of the neighbor list is skipped.
pub fn velocity(
    p: &Params,
    s: &State,
    divergence: &[f64],
    start: &[u32],
    list: &[u32],
    index: usize,
) -> Result<Vec3, Error> {
    let range = neighbors(s, start, list, index)?;
    if divergence.len() != s.position.len() || !p.valid() {
        return Err(Error::InvalidInput);
    }
    let rho_a = s.rho_pres_mu[index];
    if !is_fluid(rho_a[3]) {
        return Ok(Vec3::ZERO);
    }
    let (pos_a, vel_a) = (s.position[index], s.velocity[index]);
    let radius = p.h_multiplier * p.h;
    let consider_bce = p.method.diffusion();
    let xsph = p.method.xsph() && !(p.compiled_quirks && p.method == Method::DiffusionXsph);
    let mut delta_v = Vec3::ZERO;
    let mut inner = Vec3::ZERO;
    for &j in range.iter().skip(1) {
        let j = j as usize;
        let rho_b = s.rho_pres_mu[j];
        let fluid = is_fluid(rho_b[3]);
        if !fluid && !consider_bce {
            continue;
        }
        let (dist3, _) = periodic_distance(pos_a, s.position[j], p.periods, p.eps_min_dis * p.h);
        let dd = dist3.dot(dist3);
        if dd > radius * radius {
            continue;
        }
        let d = dd.sqrt();
        if xsph && fluid {
            let rho_bar = 0.5 * (rho_a[0] + rho_b[0]);
            delta_v += (s.velocity[j] - vel_a) * p.kernel.value(d, p.h) / rho_bar;
        }
        if p.method.ppst() {
            inner += ppst_pair(p.d0, p.ppst_push, p.ppst_pull, dist3, d);
        }
        if p.method.diffusion() {
            inner += (p.marker_mass / rho_b[0]) * p.kernel.gradient(dist3, p.h);
        }
    }
    let speed = length(vel_a);
    let diffusion = || {
        let shift = -p.diffusion_a * p.h * inner * speed;
        shift * diffusion_taper(divergence[index], p.afst, p.afsm)
    };
    let result = match p.method {
        Method::Xsph => p.marker_mass * p.xsph_eps * delta_v,
        Method::Ppst => ppst_limit(inner, speed, p.dt),
        Method::PpstXsph => p.xsph_eps * p.marker_mass * delta_v + ppst_limit(inner, speed, p.dt),
        Method::Diffusion => diffusion(),
        Method::DiffusionXsph => p.xsph_eps * p.marker_mass * delta_v + diffusion(),
    };
    if !result.is_finite() {
        return Err(Error::NotFinite);
    }
    Ok(result)
}

/// The sums of `collideCellDensityReInit` for the marker `index` over all markers inside the support,
/// itself and every kind of marker: `sum(m W)`, the density (kg/m^3) that `ReCalcDensityD_F1` writes,
/// and `sum(m W / rho)`, the filled volume fraction by which the C++ does not divide, although its
/// comment names a normalization (SphFluidDynamics.cu:1099). No step of the C++ launches the kernel;
/// the re-initialisation of a step is [reinitialized_density].
pub fn density_sums(
    p: &Params,
    s: &State,
    start: &[u32],
    list: &[u32],
    index: usize,
) -> Result<(f64, f64), Error> {
    let range = neighbors(s, start, list, index)?;
    if !p.valid() {
        return Err(Error::InvalidInput);
    }
    let pos_a = s.position[index];
    let (mut density, mut volume) = (0., 0.);
    for &j in range {
        let j = j as usize;
        let (dist3, _) = periodic_distance(pos_a, s.position[j], p.periods, p.eps_min_dis * p.h);
        let d = length(dist3);
        if d > p.h_multiplier * p.h {
            continue;
        }
        let w = p.kernel.value(d, p.h);
        density += p.marker_mass * w;
        volume += p.marker_mass / s.rho_pres_mu[j][0] * w;
    }
    if density.is_finite() && volume.is_finite() {
        Ok((density, volume))
    } else {
        Err(Error::NotFinite)
    }
}

/// The density that calcRho_kernel writes for the marker `index` when its
/// argument `density_reinit` is zero: sum(m W) / (1e-7 + sum(m W / rho)) over
/// the other SPH markers inside the support (kg/m^3). `None` for markers that
/// are not SPH markers (code outside (-1.5, -0.5)), whose density the kernel
/// leaves unchanged. Only the kernel, h, h multiplier, marker mass, eps and
/// periods of `p` enter. See the module documentation for the upstream schedule.
pub fn reinitialized_density(
    p: &Params,
    s: &State,
    start: &[u32],
    list: &[u32],
    index: usize,
) -> Result<Option<f64>, Error> {
    let range = neighbors(s, start, list, index)?;
    if !p.valid() {
        return Err(Error::InvalidInput);
    }
    let sph = |code: f64| code > -1.5 && code < -0.5;
    if !sph(s.rho_pres_mu[index][3]) {
        return Ok(None);
    }
    let radius = p.h_multiplier * p.h;
    let pos_a = s.position[index];
    let (mut sum_mw, mut sum_mw_rho) = (0., 0.000_000_1);
    for &j in range {
        let j = j as usize;
        if j == index {
            continue;
        }
        let (dist3, _) = periodic_distance(pos_a, s.position[j], p.periods, p.eps_min_dis * p.h);
        let dd = dist3.x * dist3.x + dist3.y * dist3.y + dist3.z * dist3.z;
        if dd > radius * radius || !sph(s.rho_pres_mu[j][3]) {
            continue;
        }
        let w = p.kernel.value(length(dist3), p.h);
        sum_mw += p.marker_mass * w;
        sum_mw_rho += p.marker_mass * w / s.rho_pres_mu[j][0];
    }
    let rho = sum_mw / sum_mw_rho;
    if rho.is_finite() {
        Ok(Some(rho))
    } else {
        Err(Error::NotFinite)
    }
}
