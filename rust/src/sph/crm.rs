//! Granular continuum (CRM) SPH of `src/chrono_fsi/sph`: the pair acceleration
//! `CrmCalcDvDt_D` and the per-particle rate kernel `CrmCalcRHS_D` of
//! SphForceWCSPH.cu, the stress update `TauEulerStep` of SphFluidDynamics.cu
//! and the rheology helpers of SphGeneral.cuh (mu(I), Herschel-Bulkley).
//!
//! Every function takes plain values or slices, so a GPU port can compare
//! against it one kernel at a time. Units are SI: m, s, kg, Pa. Stresses are
//! Cauchy stresses with tension positive, the pressure is `-trace / 3`.
//!
//! The upstream code writes some constants as `float` literals inside 64-bit
//! code (`1.0e-9f`, `1.0f / 3.0f`, `0.333333333f`) and takes two square roots
//! with `sqrtf`. Those values carry single-precision rounding, and this port
//! keeps them: [FLOAT_1E9], [FLOAT_THIRD], [FLOAT_THIRD_LITERAL].

use super::{grid::periodic_distance, is_bce, is_fluid, length, Kernel};
use crate::math::Vec3;

/// `1.0e-9f` of CrmCalcRHS_D: the nearest `float` to 1e-9.
pub const FLOAT_1E9: f64 = 1.0e-9_f32 as f64;
/// `1.0f / 3.0f` of CrmCalcRHS_D.
pub const FLOAT_THIRD: f64 = (1.0_f32 / 3.0_f32) as f64;
/// `0.333333333f` of CrmCalcDvDt_D.
pub const FLOAT_THIRD_LITERAL: f64 = 0.333_333_34_f32 as f64;
/// `CH_1_3` of ChConstants.h.
const THIRD: f64 = 1.0 / 3.0;
/// `EPSILON` of SphGeneral.cuh.
const EPSILON: f64 = 1e-8;

/// Viscosity treatments in the order of `ViscosityMethod`. CRM has no
/// viscous term for `Laminar`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Viscosity {
    Laminar,
    ArtificialUnilateral,
    ArtificialBilateral,
}

/// Stress models in the order of `RheologyCRM`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rheology {
    /// Rate dependent friction mu(I) with Drucker-Prager yield.
    MuOfI,
    /// Modified Cam-Clay with hardening.
    Mcc,
}

/// Friction laws mu(I) in the order of `FrictionLaw`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrictionLaw {
    Constant,
    /// The saturating law mu_s + (mu_2 - mu_s) I / (I0 + I) (the C++ `else` branch).
    Linear,
    /// The law mu_s + b I (the C++ `NONLINEAR` branch).
    Nonlinear,
}

/// Parameters read by the CRM functions, from `ChFsiParamsSPH`.
#[derive(Clone, Copy, Debug)]
pub struct Params {
    pub rheology: Rheology,
    pub viscosity: Viscosity,
    pub kernel: Kernel,
    pub use_delta_sph: bool,
    /// Initial particle spacing d0 (m).
    pub d0: f64,
    /// Kernel length h (m).
    pub h: f64,
    /// Support radius over h (2, or 3 for the quintic kernel).
    pub h_multiplier: f64,
    pub marker_mass: f64,
    pub rho0: f64,
    pub sound_speed: f64,
    pub density_delta: f64,
    /// `epsMinMarkersDis`: minimum marker distance over h.
    pub eps_min_dis: f64,
    pub artificial_viscosity: f64,
    pub g_shear: f64,
    pub k_bulk: f64,
    pub poisson: f64,
    pub mu_fric_s: f64,
    pub mu_fric_2: f64,
    pub mu_i0: f64,
    pub ave_diam: f64,
    pub cohesion: f64,
    pub mcc_m: f64,
    pub mcc_kappa: f64,
    pub mcc_lambda: f64,
    pub free_surface_threshold: f64,
    pub gravity: Vec3,
    pub body_force: Vec3,
    /// Box length of each periodic axis, zero for the others.
    pub periods: Vec3,
}

impl Params {
    /// Number of values in the flat layout of [Params::from_values].
    pub const VALUES: usize = 34;

    /// Decode the flat layout: rheology (0 mu(I), 1 MCC), viscosity (0..2),
    /// kernel (0..3), delta-SPH flag, d0, h, h multiplier, marker mass, rho0,
    /// sound speed, delta, eps, artificial viscosity, G, K, Poisson ratio,
    /// mu_s, mu_2, I0, diameter, cohesion, M, kappa, lambda, free-surface
    /// threshold, gravity (3), body force (3) and the periods (3).
    /// Returns `None` for a wrong length, a non-finite value, an unknown
    /// code, a non-positive h, d0, rho0, mass, shear modulus or bulk modulus, or Cam-Clay
    /// parameters outside 0 < kappa < lambda and M > 0.
    pub fn from_values(v: &[f64]) -> Option<Self> {
        let v: &[f64; Self::VALUES] = v.try_into().ok()?;
        let code =
            |x: f64, n: usize| (x.fract() == 0.0 && x >= 0.0 && x < n as f64).then_some(x as usize);
        let params = Self {
            rheology: [Rheology::MuOfI, Rheology::Mcc][code(v[0], 2)?],
            viscosity: [
                Viscosity::Laminar,
                Viscosity::ArtificialUnilateral,
                Viscosity::ArtificialBilateral,
            ][code(v[1], 3)?],
            kernel: [
                Kernel::Quadratic,
                Kernel::CubicSpline,
                Kernel::QuinticSpline,
                Kernel::Wendland,
            ][code(v[2], 4)?],
            use_delta_sph: v[3] != 0.0,
            d0: v[4],
            h: v[5],
            h_multiplier: v[6],
            marker_mass: v[7],
            rho0: v[8],
            sound_speed: v[9],
            density_delta: v[10],
            eps_min_dis: v[11],
            artificial_viscosity: v[12],
            g_shear: v[13],
            k_bulk: v[14],
            poisson: v[15],
            mu_fric_s: v[16],
            mu_fric_2: v[17],
            mu_i0: v[18],
            ave_diam: v[19],
            cohesion: v[20],
            mcc_m: v[21],
            mcc_kappa: v[22],
            mcc_lambda: v[23],
            free_surface_threshold: v[24],
            gravity: Vec3::new(v[25], v[26], v[27]),
            body_force: Vec3::new(v[28], v[29], v[30]),
            periods: Vec3::new(v[31], v[32], v[33]),
        };
        let positive = [
            params.d0,
            params.h,
            params.rho0,
            params.marker_mass,
            params.g_shear,
            params.k_bulk,
        ];
        let cam_clay = params.rheology != Rheology::Mcc
            || (params.mcc_kappa > 0.0
                && params.mcc_lambda > params.mcc_kappa
                && params.mcc_m > 0.0);
        (v.iter().all(|x| x.is_finite()) && positive.iter().all(|&x| x > 0.0) && cam_clay)
            .then_some(params)
    }
}

fn square(a: f64) -> f64 {
    a * a
}

/// CrmCalcDvDt_D: the rate of velocity (m/s^2) and density (kg/m^3/s) of
/// marker A from marker B. `rho_pres_mu` holds density, pressure, viscosity and
/// the marker code. `tau` holds the diagonal (xx, yy, zz) and the off-diagonal
/// (xy, xz, yz) stress of a marker. `grad_w` is GradW3h, `dist3` the
/// separation a - b, `d` its length, `w_ab` W3h(d) and `w_ini_inv` the inverse
/// of W3h(d0). `max_vel_diff` receives the largest `|h v_ab . r_ab / r^2|`
/// over fluid markers B (the Courant estimate). Two boundary markers give zero.
///
/// Where the viscosity method is `Laminar`, the upstream switch has no case
/// and the viscous term is zero.
#[allow(clippy::too_many_arguments)]
pub fn pair_rate(
    p: &Params,
    w_ini_inv: f64,
    w_ab: f64,
    grad_w: Vec3,
    dist3: Vec3,
    d: f64,
    vel_a: Vec3,
    vel_b: Vec3,
    rho_pres_mu_a: [f64; 4],
    rho_pres_mu_b: [f64; 4],
    tau_a: (Vec3, Vec3),
    tau_b: (Vec3, Vec3),
    max_vel_diff: &mut f64,
) -> [f64; 4] {
    if is_bce(rho_pres_mu_a[3]) && is_bce(rho_pres_mu_b[3]) {
        return [0.0; 4];
    }
    let (rho_a, rho_b) = (rho_pres_mu_a[0], rho_pres_mu_b[0]);
    let mut deriv_rho = p.marker_mass * (vel_a - vel_b).dot(grad_w);
    if p.use_delta_sph {
        let psi =
            p.density_delta * p.h * p.sound_speed * p.marker_mass / rho_b * 2. * (rho_a - rho_b)
                / (d * d + p.eps_min_dis * p.h * p.h);
        deriv_rho += psi * dist3.dot(grad_w);
    }
    let mass = p.marker_mass;
    let inv_rho_a_sq = 1. / (rho_a * rho_a);
    let inv_rho_b_sq = 1. / (rho_b * rho_b);
    let (diag_a, off_a) = tau_a;
    let (diag_b, off_b) = tau_b;
    let ma = Vec3::new(grad_w.x * mass, grad_w.y * mass, grad_w.z * mass);
    let mix = |a: f64, b: f64| a * inv_rho_a_sq + b * inv_rho_b_sq;
    let mut deriv_vx = mix(diag_a.x, diag_b.x) * ma.x
        + mix(off_a.x, off_b.x) * ma.y
        + mix(off_a.y, off_b.y) * ma.z;
    let mut deriv_vy = mix(off_a.x, off_b.x) * ma.x
        + mix(diag_a.y, diag_b.y) * ma.y
        + mix(off_a.z, off_b.z) * ma.z;
    let mut deriv_vz = mix(off_a.y, off_b.y) * ma.x
        + mix(off_a.z, off_b.z) * ma.y
        + mix(diag_a.z, diag_b.z) * ma.z;
    let mut deriv_m1 = 0.;
    let v_ab_r_ab = (vel_a - vel_b).dot(dist3);
    let intermediate = v_ab_r_ab / (d * d + p.eps_min_dis * p.h * p.h);
    if is_fluid(rho_pres_mu_b[3]) {
        *max_vel_diff = max_vel_diff.max((p.h * intermediate).abs());
    }
    let nu = -p.artificial_viscosity * p.h * p.sound_speed * 2. / (rho_a + rho_b);
    match p.viscosity {
        Viscosity::ArtificialUnilateral => {
            if v_ab_r_ab < 0. {
                deriv_m1 = -mass * (nu * intermediate);
            }
        }
        Viscosity::ArtificialBilateral => deriv_m1 = -mass * (nu * intermediate),
        Viscosity::Laminar => {}
    }
    deriv_vx += deriv_m1 * grad_w.x;
    deriv_vy += deriv_m1 * grad_w.y;
    deriv_vz += deriv_m1 * grad_w.z;

    // Artificial pressure against the tensile instability.
    let pa = -FLOAT_THIRD_LITERAL * (diag_a.x + diag_a.y + diag_a.z);
    if pa < 0. {
        let pb = -FLOAT_THIRD_LITERAL * (diag_b.x + diag_b.y + diag_b.z);
        let epsi = 0.9;
        let ra = pa * epsi * inv_rho_a_sq;
        let rb = pb * epsi * inv_rho_b_sq;
        let f_ab = w_ab * w_ini_inv;
        let small_f = mass * f_ab.powf(2.55) * (ra + rb);
        deriv_vx += small_f * grad_w.x;
        deriv_vy += small_f * grad_w.y;
        deriv_vz += small_f * grad_w.z;
    }
    [deriv_vx, deriv_vy, deriv_vz, deriv_rho]
}

/// The state of all markers, one entry per marker. Walls have code 0, rigid
/// body markers 1, granular markers -1 in `rho_pres_mu[i][3]`.
#[derive(Clone, Copy, Debug)]
pub struct State<'a> {
    pub position: &'a [Vec3],
    pub velocity: &'a [Vec3],
    /// Density, pressure, viscosity, marker code.
    pub rho_pres_mu: &'a [[f64; 4]],
    pub tau_diag: &'a [Vec3],
    pub tau_off: &'a [Vec3],
    /// MCC state: consolidation pressure, volumetric strain rate, specific volume.
    pub pc_ev_sv: &'a [Vec3],
}

/// The rates of one marker from [rhs].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rates {
    /// Acceleration (m/s^2) and density rate, with gravity and body force.
    pub deriv_vel_rho: [f64; 4],
    pub d_tau_diag: Vec3,
    pub d_tau_off: Vec3,
    /// Volumetric strain rate -tr(D) for MCC. `None` leaves the stored value unchanged.
    pub volumetric_rate: Option<f64>,
    /// The divergence of the position field is below the threshold.
    pub free_surface: bool,
    /// Divergence of the position field.
    pub nabla_r: f64,
    /// h / (c + max |h v.r / r^2|), for granular markers.
    pub courant_dt: f64,
    /// sqrt(h / |a|) in single precision, for granular markers.
    pub acceleration_dt: f64,
}

/// Failure of [rhs].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A slice length, a neighbor index or a parameter is invalid.
    InvalidInput,
    /// The acceleration is not finite.
    NotFinite,
}

/// CrmCalcRHS_D for the marker `index`. `start` holds the n + 1 offsets of the
/// neighbor lists in `list`. The first entry of each list is the marker itself.
/// Wall markers give the default (zero) rates. The result holds the pair rates
/// summed over the neighbors, the stress rates from the velocity gradient with
/// the Jaumann terms, the free-surface flag and the two time-step estimates.
pub fn rhs(
    p: &Params,
    s: &State,
    start: &[u32],
    list: &[u32],
    index: usize,
) -> Result<Rates, Error> {
    let n = s.position.len();
    let sizes = [
        s.velocity.len(),
        s.rho_pres_mu.len(),
        s.tau_diag.len(),
        s.tau_off.len(),
        s.pc_ev_sv.len(),
    ];
    if sizes.iter().any(|&m| m != n) || start.len() != n + 1 || index >= n {
        return Err(Error::InvalidInput);
    }
    let (first, last) = (start[index] as usize, start[index + 1] as usize);
    let range = list.get(first..last).ok_or(Error::InvalidInput)?;
    if first > last || range.iter().any(|&j| j as usize >= n) {
        return Err(Error::InvalidInput);
    }
    let rho_a = s.rho_pres_mu[index];
    // IsBceWallMarker
    if rho_a[3] > -0.5 && rho_a[3] < 0.5 {
        return Ok(Rates::default());
    }
    let pos_a = s.position[index];
    let vel_a = s.velocity[index];
    let tau_a = (s.tau_diag[index], s.tau_off[index]);
    let is_sph = rho_a[3] < -0.5 && rho_a[3] > -1.5;
    let fluid = is_fluid(rho_a[3]);
    let w_ini_inv = 1. / p.kernel.value(p.d0, p.h);
    let min_distance = p.eps_min_dis * p.h;
    let mut deriv = [0.; 4];
    let mut l = [[0.; 3]; 3];
    let mut nabla_r = 0.;
    let mut max_vel_diff = 0.;
    for &j in range.iter().skip(1) {
        let j = j as usize;
        let rho_b = s.rho_pres_mu[j];
        let volume_j = p.marker_mass / rho_b[0];
        if is_bce(rho_a[3]) && is_bce(rho_b[3]) {
            continue;
        }
        let (dist3, _) = periodic_distance(pos_a, s.position[j], p.periods, min_distance);
        let d = length(dist3);
        let vel_b = s.velocity[j];
        let w_ab = p.kernel.value(d, p.h);
        let grad_w = p.kernel.gradient(dist3, p.h);
        if d > p.h * FLOAT_1E9 {
            nabla_r += volume_j * (-dist3).dot(grad_w);
        }
        let rate = pair_rate(
            p,
            w_ini_inv,
            w_ab,
            grad_w,
            dist3,
            d,
            vel_a,
            vel_b,
            rho_a,
            rho_b,
            tau_a,
            (s.tau_diag[j], s.tau_off[j]),
            &mut max_vel_diff,
        );
        for (sum, r) in deriv.iter_mut().zip(rate) {
            *sum += r;
        }
        if fluid {
            let v_ba = [vel_b.x - vel_a.x, vel_b.y - vel_a.y, vel_b.z - vel_a.z];
            let g = [grad_w.x, grad_w.y, grad_w.z];
            for (row, v) in l.iter_mut().zip(v_ba) {
                for (entry, g) in row.iter_mut().zip(g) {
                    *entry += volume_j * v * g;
                }
            }
        }
    }
    let [[lxx, lxy, lxz], [lyx, lyy, lyz], [lzx, lzy, lzz]] = l;
    let (dxx, dyy, dzz) = (lxx, lyy, lzz);
    let dxy = 0.5 * (lxy + lyx);
    let dxz = 0.5 * (lxz + lzx);
    let dyz = 0.5 * (lyz + lzy);
    let wxy = 0.5 * (lxy - lyx);
    let wxz = 0.5 * (lxz - lzx);
    let wyz = 0.5 * (lyz - lzy);
    let tr_d = dxx + dyy + dzz;
    let edia = FLOAT_THIRD * tr_d;
    let (tauxx, tauyy, tauzz) = (tau_a.0.x, tau_a.0.y, tau_a.0.z);
    let (tauxy, tauxz, tauyz) = (tau_a.1.x, tau_a.1.y, tau_a.1.z);
    let (volumetric_rate, two_g, three_k);
    if p.rheology == Rheology::Mcc {
        volumetric_rate = Some(-tr_d);
        let p_n = -THIRD * (tauxx + tauyy + tauzz);
        let k_cand = s.pc_ev_sv[index].z * p_n / p.mcc_kappa;
        let k = (k_cand.max(0.1 * p.k_bulk)).min(1.0 * p.k_bulk);
        let g_cand = (3.0 * k * (1.0 - 2.0 * p.poisson)) / (2.0 * (1.0 + p.poisson));
        let g = (g_cand.max(0.1 * p.g_shear)).min(1.0 * p.g_shear);
        two_g = 2. * g;
        three_k = 3. * k;
    } else {
        volumetric_rate = None;
        two_g = 2. * p.g_shear;
        three_k = 3. * p.k_bulk;
    }
    let d_tauxx = two_g * (dxx - edia) + 2.0 * (tauxy * wxy + tauxz * wxz) + three_k * edia;
    let d_tauyy = two_g * (dyy - edia) - 2.0 * (tauxy * wxy - tauyz * wyz) + three_k * edia;
    let d_tauzz = two_g * (dzz - edia) - 2.0 * (tauxz * wxz + tauyz * wyz) + three_k * edia;
    let d_tauxy = two_g * dxy - (tauxx * wxy - tauxz * wyz) + (wxy * tauyy + wxz * tauyz);
    let d_tauxz = two_g * dxz - (tauxx * wxz + tauxy * wyz) + (wxy * tauyz + wxz * tauzz);
    let d_tauyz = two_g * dyz - (tauxy * wxz + tauyy * wyz) - (wxy * tauxz - wyz * tauzz);
    if deriv.iter().any(|x| !x.is_finite()) {
        return Err(Error::NotFinite);
    }
    if is_sph {
        let body = p.body_force + p.gravity;
        deriv[0] += body.x;
        deriv[1] += body.y;
        deriv[2] += body.z;
    }
    let (mut courant_dt, mut acceleration_dt) = (0., 0.);
    if fluid {
        courant_dt = p.h / (p.sound_speed + max_vel_diff);
        // sqrtf of a double argument: single-precision square roots.
        let intermediate = f64::from(
            ((deriv[0] * deriv[0] + deriv[1] * deriv[1] + deriv[2] * deriv[2]) as f32).sqrt(),
        );
        acceleration_dt = f64::from(((p.h / intermediate) as f32).sqrt());
    }
    Ok(Rates {
        deriv_vel_rho: deriv,
        d_tau_diag: Vec3::new(d_tauxx, d_tauyy, d_tauzz),
        d_tau_off: Vec3::new(d_tauxy, d_tauxz, d_tauyz),
        volumetric_rate,
        free_surface: nabla_r < p.free_surface_threshold,
        nabla_r,
        courant_dt,
        acceleration_dt,
    })
}

/// The stress state of one marker for [tau_euler_step].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stress {
    pub tau_diag: Vec3,
    pub tau_off: Vec3,
    /// Density and pressure (`rhoPresMu.x`, `.y`).
    pub rho_pressure: [f64; 2],
    /// MCC consolidation pressure, volumetric strain rate and specific volume.
    pub pc_ev_sv: Vec3,
}

fn scaled(a: Vec3, s: f64) -> Vec3 {
    Vec3::new(a.x * s, a.y * s, a.z * s)
}

fn plus_all(a: Vec3, s: f64) -> Vec3 {
    Vec3::new(a.x + s, a.y + s, a.z + s)
}

fn finite3(a: Vec3) -> bool {
    a.x.is_finite() && a.y.is_finite() && a.z.is_finite()
}

/// TauEulerStep: one explicit step of the granular stress (Pa) and pressure.
/// `deriv_*` are the stress rates of [rhs], `deriv_rho` the density rate and
/// `close_to_surface` the free-surface flag. Returns the new state and the
/// failure flag of the upstream code (a non-finite stress, pressure or MCC
/// state). With `Rheology::MuOfI` the density returns to rho0 and the pressure
/// is the clamped trial pressure. With `Rheology::Mcc` the density advances and
/// the pressure comes from the return mapping onto the Cam-Clay yield surface.
/// Returns `None` for a non-finite input or `dt <= 0`.
pub fn tau_euler_step(
    p: &Params,
    dt: f64,
    deriv_diag: Vec3,
    deriv_off: Vec3,
    deriv_rho: f64,
    close_to_surface: bool,
    state: Stress,
) -> Option<(Stress, bool)> {
    let inputs = [dt, deriv_rho, state.rho_pressure[0], state.rho_pressure[1]];
    if dt.is_nan()
        || dt <= 0.0
        || !inputs.iter().all(|x| x.is_finite())
        || ![
            deriv_diag,
            deriv_off,
            state.tau_diag,
            state.tau_off,
            state.pc_ev_sv,
        ]
        .into_iter()
        .all(finite3)
    {
        return None;
    }
    let Stress {
        mut tau_diag,
        mut tau_off,
        rho_pressure: mut rho_p,
        pc_ev_sv: mut pc,
    } = state;
    if p.rheology == Rheology::MuOfI {
        let mut new_diag = tau_diag + scaled(deriv_diag, dt);
        let mut new_off = tau_off + scaled(deriv_off, dt);
        let p_n = -THIRD * (tau_diag.x + tau_diag.y + tau_diag.z);
        let mut p_tr = -THIRD * (new_diag.x + new_diag.y + new_diag.z);
        tau_diag = plus_all(tau_diag, p_n);
        new_diag = plus_all(new_diag, p_tr);
        let norm = |d: Vec3, o: Vec3| {
            square(d.x) + square(d.y) + square(d.z) + 2. * (square(o.x) + square(o.y) + square(o.z))
        };
        let tau_n = (0.5 * norm(tau_diag, tau_off)).sqrt();
        let tau_tr = (0.5 * norm(new_diag, new_off)).sqrt();
        let chi = (tau_tr - tau_n).abs() * (1.0 / p.g_shear) / dt;
        if p_tr < 0. {
            p_tr = 0.;
        }
        let i = chi * p.ave_diam * (p.rho0 / (p_tr + 1.0e-9)).sqrt();
        let mu = p.mu_fric_s + (p.mu_fric_2 - p.mu_fric_s) * (i + 1.0e-9) / (p.mu_i0 + i + 1.0e-9);
        let tau_max = p_tr * mu + p.cohesion;
        if tau_tr > tau_max {
            let coeff = tau_max / (tau_tr + 1e-9);
            new_diag = scaled(new_diag, coeff);
            new_off = scaled(new_off, coeff);
        }
        if close_to_surface {
            new_diag = Vec3::ZERO;
            new_off = Vec3::ZERO;
            p_tr = 0.;
        }
        tau_diag = plus_all(new_diag, -p_tr);
        tau_off = new_off;
        rho_p[1] = p_tr;
        rho_p[0] = p.rho0;
    } else {
        let (m, lambda, kappa) = (p.mcc_m, p.mcc_lambda, p.mcc_kappa);
        let p_c = pc.x;
        let v_n = pc.z;
        let p_n = -THIRD * (tau_diag.x + tau_diag.y + tau_diag.z);
        let k_cand = v_n * p_n / kappa;
        let k_n = (k_cand.max(0.1 * p.k_bulk)).min(1.0 * p.k_bulk);
        let g_cand = (3.0 * k_n * (1.0 - 2.0 * p.poisson)) / (2.0 * (1.0 + p.poisson));
        let g_n = (g_cand.max(0.1 * p.g_shear)).min(1.0 * p.g_shear);
        let sig_diag = tau_diag + scaled(deriv_diag, dt);
        let sig_off = tau_off + scaled(deriv_off, dt);
        let p_tr = -THIRD * (sig_diag.x + sig_diag.y + sig_diag.z);
        let dev_diag = plus_all(sig_diag, p_tr);
        let dev_off = sig_off;
        let inner = square(dev_diag.x)
            + square(dev_diag.y)
            + square(dev_diag.z)
            + 2. * (square(dev_off.x) + square(dev_off.y) + square(dev_off.z));
        let j2 = inner * 0.5;
        let q_tr = (3.0 * j2).sqrt();
        let f_n = square(q_tr) + square(m) * p_tr * (p_tr - p_c);
        let f_scale = square(q_tr) + square(m) * square(p_tr);
        let f_tol = 1e-12_f64.max(1e-6 * f_scale);
        let q_eps = 1e-9_f64.max(1e-6 * (p_tr.abs() + q_tr));
        if p_tr < 0. {
            tau_diag = Vec3::ZERO;
            tau_off = Vec3::ZERO;
            rho_p[1] = 0.;
        } else if p_tr > 0. && f_n <= f_tol {
            tau_diag = sig_diag;
            tau_off = sig_off;
            rho_p[1] = p_tr;
        } else if p_tr > 0. && f_n > 0. {
            let c_v = square(m) * (2. * p_tr - p_c);
            let mut c_q = 2. * q_tr;
            let mut a = square(m * k_n * c_v) + square(3. * g_n * c_q);
            let mut b = -k_n * square(c_v) - 3. * g_n * square(c_q);
            let c = f_n;
            if q_tr < q_eps {
                c_q = 0.;
                a = square(m * k_n * c_v);
                b = -k_n * square(c_v);
            }
            let delta_lambda = if a <= 0. {
                0.
            } else {
                let disc = (b * b - 4. * a * c).max(0.);
                let sqrt_disc = disc.sqrt();
                let inv_2a = 0.5 / a;
                let r1 = (-b + sqrt_disc) * inv_2a;
                let r2 = (-b - sqrt_disc) * inv_2a;
                if r1 > 0. && r2 > 0. {
                    r1.min(r2)
                } else if r1 > 0. {
                    r1
                } else if r2 > 0. {
                    r2
                } else {
                    0.
                }
            };
            let p_new = p_tr - k_n * delta_lambda * c_v;
            let q_new = q_tr - 3. * g_n * delta_lambda * c_q;
            let den = q_tr + q_eps;
            let mapped =
                |v: Vec3| Vec3::new(q_new * v.x / den, q_new * v.y / den, q_new * v.z / den);
            let s_diag = mapped(dev_diag);
            let s_off = mapped(dev_off);
            if p_new < 0. {
                tau_diag = Vec3::ZERO;
                tau_off = Vec3::ZERO;
                rho_p[1] = 0.;
            } else {
                tau_diag = plus_all(s_diag, -p_new);
                tau_off = s_off;
                rho_p[1] = p_new;
            }
            let plastic_volumetric_strain = delta_lambda * c_v;
            if !close_to_surface && plastic_volumetric_strain.is_finite() {
                pc.x *= 1. + plastic_volumetric_strain * (v_n / (lambda - kappa));
                pc.x = 100.0_f64.max(pc.x);
            }
        }
        if close_to_surface {
            tau_diag = Vec3::ZERO;
            tau_off = Vec3::ZERO;
            rho_p[1] = 0.;
        }
        rho_p[0] += deriv_rho * dt;
        pc.z *= 1. - pc.y * dt;
        pc.z = 1.0_f64.max(pc.z);
    }
    let mut failed =
        !(finite3(tau_diag) && finite3(tau_off) && rho_p.iter().all(|x| x.is_finite()));
    if p.rheology == Rheology::Mcc {
        failed = failed || !finite3(pc);
    }
    Some((
        Stress {
            tau_diag,
            tau_off,
            rho_pressure: rho_p,
            pc_ev_sv: pc,
        },
        failed,
    ))
}

/// Strain_Rate of SphGeneral.cuh: the norm sqrt(D:D / 2 * 2) of the symmetric
/// part of the velocity gradient with the rows `grad_ux`, `grad_uy`, `grad_uz`.
pub fn strain_rate(grad_ux: Vec3, grad_uy: Vec3, grad_uz: Vec3) -> f64 {
    let (mut gx, mut gy, mut gz) = (grad_ux, grad_uy, grad_uz);
    gx.y = (gy.x + gx.y) * 0.5;
    gx.z = (gz.x + gx.z) * 0.5;
    gy.x = gx.y;
    gy.z = (gy.z + gz.y) * 0.5;
    gz.x = gx.z;
    gz.y = gy.z;
    (0.5 * (length(gx) * length(gx) + length(gy) * length(gy) + length(gz) * length(gz))).sqrt()
}

/// Tensor_Norm of SphGeneral.cuh for a 3 x 3 tensor in row order.
pub fn tensor_norm(t: &[f64; 9]) -> f64 {
    (0.5 * (t[0] * t[0]
        + t[1] * t[1]
        + t[2] * t[2]
        + t[3] * t[3]
        + t[4] * t[4]
        + t[5] * t[5]
        + t[6] * t[6]
        + t[7] * t[7]
        + t[8] * t[8]))
        .sqrt()
}

/// Sym_Tensor_Norm of SphGeneral.cuh for the diagonal (xx, yy, zz) and
/// off-diagonal (xy, xz, yz) of a symmetric tensor.
pub fn sym_tensor_norm(diag: Vec3, off: Vec3) -> f64 {
    (0.5 * (diag.x * diag.x
        + diag.y * diag.y
        + diag.z * diag.z
        + 2. * off.x * off.x
        + 2. * off.y * off.y
        + 2. * off.z * off.z))
        .sqrt()
}

/// Inertia_num of SphGeneral.cuh: the inertial number of a granular flow for a
/// strain rate (1/s), density (kg/m^3), pressure (Pa) and grain diameter (m),
/// limited to 1000. The pressure has a floor of 1e-8.
pub fn inertia_number(strain_rate: f64, rho: f64, p: f64, diameter: f64) -> f64 {
    let i = strain_rate * diameter * (rho / p.max(EPSILON)).sqrt();
    i.min(1e3)
}

/// mu_I of SphGeneral.cuh for the inertial number `i`. The friction
/// coefficients are `mu_s`, `mu_2`, `i0` and `b`.
pub fn mu_of_i(law: FrictionLaw, i: f64, mu_s: f64, mu_2: f64, i0: f64, b: f64) -> f64 {
    match law {
        FrictionLaw::Constant => mu_s,
        FrictionLaw::Nonlinear => mu_s + b * i,
        FrictionLaw::Linear => mu_s + (mu_2 - mu_s) * (i / (i0 + i)),
    }
}

/// mu_eff of SphGeneral.cuh as compiled: `max(mu_I max(p, 0) / rate, mu_max)`.
/// The upstream comment calls `mu_max` the maximum viscosity, and
/// [herschel_bulkley_mu_eff] caps with `min`. This function reproduces the
/// `max`. No upstream code calls it. See [effective_viscosity] for the capped
/// value.
pub fn effective_viscosity_upstream(strain_rate: f64, p: f64, mu_i: f64, mu_max: f64) -> f64 {
    (mu_i * p.max(0.0) / strain_rate).max(mu_max)
}

/// The effective viscosity mu_I max(p, 0) / rate capped at `mu_max`, which is
/// the documented intent of mu_eff and the behavior of Herschel-Bulkley.
pub fn effective_viscosity(strain_rate: f64, p: f64, mu_i: f64, mu_max: f64) -> f64 {
    (mu_i * p.max(0.0) / strain_rate).min(mu_max)
}

/// Herschel_Bulkley_stress of SphGeneral.cuh: tau0 + k rate^n.
pub fn herschel_bulkley_stress(strain_rate: f64, k: f64, n: f64, tau0: f64) -> f64 {
    tau0 + k * strain_rate.powf(n)
}

/// Herschel_Bulkley_mu_eff of SphGeneral.cuh: tau0 / rate + k rate^(n-1),
/// capped at `mu_max`.
pub fn herschel_bulkley_mu_eff(strain_rate: f64, k: f64, n: f64, tau0: f64, mu_max: f64) -> f64 {
    let mu_eff = tau0 / strain_rate + k * strain_rate.powf(n - 1.);
    mu_eff.min(mu_max)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn float_literals_keep_their_single_precision_values() {
        assert_eq!(FLOAT_THIRD_LITERAL, 0.3333333432674408);
        assert_eq!(FLOAT_THIRD, 0.3333333432674408);
        assert!((FLOAT_1E9 - 1e-9).abs() > 1e-17);
    }

    #[test]
    fn effective_viscosity_is_capped_by_the_documented_maximum() {
        // rate 1, p 100, mu_I 0.5: the stress ratio gives 50 against a cap of 10.
        assert_eq!(effective_viscosity(1., 100., 0.5, 10.), 10.);
        assert_eq!(effective_viscosity(1., 4., 0.5, 10.), 2.);
        assert_eq!(effective_viscosity(1., -4., 0.5, 10.), 0.);
        // The compiled function raises small values to mu_max.
        assert_eq!(effective_viscosity_upstream(1., 4., 0.5, 10.), 10.);
    }

    #[test]
    fn friction_laws_follow_the_inertial_number() {
        let at = |law, i| mu_of_i(law, i, 0.4, 0.8, 0.5, 2.);
        assert_eq!(at(FrictionLaw::Constant, 0.3), 0.4);
        assert_eq!(at(FrictionLaw::Nonlinear, 0.3), 0.4 + 2. * 0.3);
        assert!((at(FrictionLaw::Linear, 0.5) - 0.6).abs() < 1e-15);
        assert!(at(FrictionLaw::Linear, 1e6) < 0.8);
    }

    #[test]
    fn rejects_invalid_parameters_and_steps() {
        let mut v = [1.0; Params::VALUES];
        v[0] = 0.;
        v[1] = 1.;
        v[2] = 1.;
        v[3] = 0.;
        let p = Params::from_values(&v).unwrap();
        assert!(Params::from_values(&v[..33]).is_none());
        v[2] = 4.;
        assert!(Params::from_values(&v).is_none());
        v[2] = 1.;
        v[5] = 0.;
        assert!(Params::from_values(&v).is_none());
        v[5] = 1.;
        v[0] = 1.;
        // Cam-Clay needs 0 < kappa < lambda: both are 1 here.
        assert!(Params::from_values(&v).is_none());
        v[23] = 2.;
        assert!(Params::from_values(&v).is_some());
        let rest = Stress {
            tau_diag: Vec3::ZERO,
            tau_off: Vec3::ZERO,
            rho_pressure: [1., 0.],
            pc_ev_sv: Vec3::new(1., 0., 1.),
        };
        assert!(tau_euler_step(&p, 0., Vec3::ZERO, Vec3::ZERO, 0., false, rest).is_none());
        let bad = Stress {
            tau_diag: Vec3::new(f64::NAN, 0., 0.),
            ..rest
        };
        assert!(tau_euler_step(&p, 1., Vec3::ZERO, Vec3::ZERO, 0., false, bad).is_none());
    }

    #[test]
    fn rhs_rejects_inconsistent_arrays() {
        let mut v = [1.0; Params::VALUES];
        v[0] = 0.;
        v[1] = 1.;
        v[2] = 1.;
        v[3] = 0.;
        let p = Params::from_values(&v).unwrap();
        let s = State {
            position: &[Vec3::ZERO],
            velocity: &[],
            rho_pres_mu: &[[1., 0., 0., -1.]],
            tau_diag: &[Vec3::ZERO],
            tau_off: &[Vec3::ZERO],
            pc_ev_sv: &[Vec3::ZERO],
        };
        assert_eq!(rhs(&p, &s, &[0, 1], &[0], 0), Err(Error::InvalidInput));
        let s = State {
            velocity: &[Vec3::ZERO],
            ..s
        };
        assert_eq!(rhs(&p, &s, &[0, 1], &[0], 1), Err(Error::InvalidInput));
        assert_eq!(rhs(&p, &s, &[0, 1], &[7], 0), Err(Error::InvalidInput));
        assert!(rhs(&p, &s, &[0, 1], &[0], 0).is_ok());
    }
}
