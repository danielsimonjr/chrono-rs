//! Fluid (CFD) right-hand side of weakly compressible SPH in
//! `src/chrono_fsi/sph/physics/SphForceWCSPH.cu`: the pair rate
//! `CfdCalcDvDt_D`, the per-marker kernel `CfdCalcRHS_D` and the corrected
//! operators behind it (`calc_G_Matrix`, `calc_A_Matrix`, `calc_L_Matrix`,
//! `GradientOperator`, `LaplacianOperator` and `inv6xdelta_mn` of
//! SphExactLinearSolvers.cuh).
//!
//! Every function takes plain slices and a neighbor list in the layout of the
//! upstream kernels: `start` holds n + 1 offsets into `list`, and the first
//! entry of each list is the marker itself. Units are SI: m, s, kg, Pa.
//! `rho_pres_mu` holds density, pressure, viscosity and the marker code
//! (fluid -1, wall 0, solid 1 and above).
//!
//! The upstream kernel copies the correction matrices into `float` arrays
//! before it applies them, and evaluates their determinants in `float`
//! arithmetic. The port keeps that rounding. The 6x6 system of
//! `inv6xdelta_mn` is solved by elimination with partial pivoting instead of
//! the expanded cofactors of the C++ code; both give the exact solution up to
//! rounding. A marker with few neighbors gives a singular system. The C++ code
//! then divides by a rounding error, finds |L| above its limit and takes the
//! identity, and so does the port. A system with a column of zeros makes the C++
//! divide zero by zero, and gives `None` here: a marker without neighbors, or
//! with all neighbors in one coordinate plane through the marker.

use super::{
    crm::{Error, Viscosity},
    grid::periodic_distance,
    is_bce, is_fluid, length, Kernel,
};
use crate::math::Vec3;

/// A 3x3 matrix in the row-major layout of the C++ arrays `G_i` and `L_i`.
pub type Matrix = [f64; 9];

/// The identity in the layout of [Matrix].
pub const IDENTITY: Matrix = [1., 0., 0., 0., 1., 0., 0., 0., 1.];

/// Parameters read by the CFD functions, from `ChFsiParamsSPH`.
#[derive(Clone, Copy, Debug)]
pub struct Params {
    pub kernel: Kernel,
    /// `Laminar` or `ArtificialUnilateral`. The upstream system rejects
    /// `ArtificialBilateral` for CFD, and so does [Params::from_values].
    pub viscosity: Viscosity,
    pub use_delta_sph: bool,
    pub consistent_gradient: bool,
    pub consistent_laplacian: bool,
    /// Kernel length h (m).
    pub h: f64,
    /// Support radius over h (2, or 3 for the quintic kernel).
    pub h_multiplier: f64,
    pub marker_mass: f64,
    /// Initial marker volume d0^3 (m^3).
    pub volume0: f64,
    pub rho0: f64,
    /// Dynamic viscosity (Pa s).
    pub mu0: f64,
    pub sound_speed: f64,
    pub density_delta: f64,
    /// `epsMinMarkersDis`: minimum marker distance over h.
    pub eps_min_dis: f64,
    pub artificial_viscosity: f64,
    pub free_surface_threshold: f64,
    pub gravity: Vec3,
    pub body_force: Vec3,
    /// Box length of each periodic axis, zero for the others.
    pub periods: Vec3,
}

impl Params {
    /// Number of values in the flat layout of [Params::from_values].
    pub const VALUES: usize = 25;

    /// Decode the flat layout: kernel (0..3), viscosity (0 laminar, 1
    /// unilateral), delta-SPH flag, consistent gradient flag, consistent
    /// Laplacian flag, h, h multiplier, marker mass, volume0, rho0, mu0, sound
    /// speed, delta, eps, artificial viscosity, free-surface threshold,
    /// gravity (3), body force (3) and the periods (3). Returns `None` for a
    /// wrong length, a non-finite value, an unknown code, or a non-positive h,
    /// h multiplier, mass, volume, rho0 or sound speed.
    pub fn from_values(v: &[f64]) -> Option<Self> {
        let v: &[f64; Self::VALUES] = v.try_into().ok()?;
        let code =
            |x: f64, n: usize| (x.fract() == 0.0 && x >= 0.0 && x < n as f64).then_some(x as usize);
        let flag = |x: f64| code(x, 2).map(|c| c == 1);
        let params = Self {
            kernel: [
                Kernel::Quadratic,
                Kernel::CubicSpline,
                Kernel::QuinticSpline,
                Kernel::Wendland,
            ][code(v[0], 4)?],
            viscosity: [Viscosity::Laminar, Viscosity::ArtificialUnilateral][code(v[1], 2)?],
            use_delta_sph: flag(v[2])?,
            consistent_gradient: flag(v[3])?,
            consistent_laplacian: flag(v[4])?,
            h: v[5],
            h_multiplier: v[6],
            marker_mass: v[7],
            volume0: v[8],
            rho0: v[9],
            mu0: v[10],
            sound_speed: v[11],
            density_delta: v[12],
            eps_min_dis: v[13],
            artificial_viscosity: v[14],
            free_surface_threshold: v[15],
            gravity: Vec3::new(v[16], v[17], v[18]),
            body_force: Vec3::new(v[19], v[20], v[21]),
            periods: Vec3::new(v[22], v[23], v[24]),
        };
        params.valid().then_some(params)
    }

    pub(super) fn valid(&self) -> bool {
        let positive = [
            self.h,
            self.h_multiplier,
            self.marker_mass,
            self.volume0,
            self.rho0,
            self.sound_speed,
        ];
        let finite = [
            self.mu0,
            self.density_delta,
            self.eps_min_dis,
            self.artificial_viscosity,
            self.free_surface_threshold,
        ];
        self.viscosity != Viscosity::ArtificialBilateral
            && positive.iter().all(|x| x.is_finite() && *x > 0.0)
            && finite.iter().all(|x| x.is_finite())
            && self.gravity.is_finite()
            && self.body_force.is_finite()
            && self.periods.is_finite()
    }

    fn denominator(&self, d: f64) -> f64 {
        d * d + self.eps_min_dis * self.h * self.h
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

/// The rates of one marker from [rhs].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rates {
    /// Acceleration (m/s^2) and density rate (kg/m^3/s), with gravity and body
    /// force on SPH markers.
    pub deriv_vel_rho: [f64; 4],
    /// The divergence of the position field is below the threshold.
    pub free_surface: bool,
    /// Divergence of the position field.
    pub nabla_r: f64,
    /// h / (c + max |h v.r / r^2|), for fluid markers, zero otherwise.
    pub courant_dt: f64,
    /// sqrt(h / |a|) in single precision, for fluid markers, zero otherwise.
    /// Infinite for a fluid marker without acceleration, as in the C++ code.
    pub acceleration_dt: f64,
}

/// CfdCalcDvDt_D: the rate of velocity (m/s^2) and density (kg/m^3/s) of
/// marker A from marker B. `grad_w` is GradW3h, `dist3` the separation a - b
/// and `d` its length. `max_vel_diff` receives the largest
/// `|h v_ab . r_ab / (r^2 + eps h^2)|` over fluid markers B. Two boundary
/// markers give zero.
#[allow(clippy::too_many_arguments)]
pub fn pair_rate(
    p: &Params,
    grad_w: Vec3,
    dist3: Vec3,
    d: f64,
    vel_a: Vec3,
    vel_b: Vec3,
    rho_a: [f64; 4],
    rho_b: [f64; 4],
    max_vel_diff: &mut f64,
) -> [f64; 4] {
    if is_bce(rho_a[3]) && is_bce(rho_b[3]) {
        return [0.; 4];
    }
    let mut deriv_rho = p.marker_mass * (vel_a - vel_b).dot(grad_w);
    if p.use_delta_sph {
        let psi = p.density_delta * p.h * p.sound_speed * p.marker_mass / rho_b[0]
            * 2.
            * (rho_a[0] - rho_b[0])
            / p.denominator(d);
        deriv_rho += psi * dist3.dot(grad_w);
    }
    let v_ab_dot_r_ab = (vel_a - vel_b).dot(dist3);
    let intermediate = v_ab_dot_r_ab / p.denominator(d);
    if is_fluid(rho_b[3]) {
        *max_vel_diff = max_vel_diff.max((p.h * intermediate).abs());
    }
    let pressure =
        -p.marker_mass * (rho_a[1] / (rho_a[0] * rho_a[0]) + rho_b[1] / (rho_b[0] * rho_b[0]));
    let mut deriv_v = grad_w * pressure;
    match p.viscosity {
        Viscosity::Laminar => {
            let over_dist = dist3.dot(grad_w) / p.denominator(d);
            let scale = p.marker_mass * 8.0 * p.mu0 * over_dist;
            let square = (rho_a[0] + rho_b[0]) * (rho_a[0] + rho_b[0]);
            deriv_v += ((vel_a - vel_b) * scale) / square;
        }
        _ => {
            if v_ab_dot_r_ab < 0. {
                let mu_ab = p.h * v_ab_dot_r_ab / p.denominator(d);
                let pi_ab = -p.artificial_viscosity * p.sound_speed * 2. / (rho_a[0] + rho_b[0])
                    * p.marker_mass
                    * mu_ab;
                deriv_v -= grad_w * pi_ab;
            }
        }
    }
    [deriv_v.x, deriv_v.y, deriv_v.z, deriv_rho]
}

/// The inverse of the first moment `mGi` in calc_G_Matrix, with the cofactors
/// and the determinant of the C++ code. A determinant with |det| <= 0.01 (or
/// NaN) gives the identity.
pub fn invert_moment(m: &Matrix) -> Matrix {
    let det = m[0] * m[4] * m[8] - m[0] * m[5] * m[7] - m[1] * m[3] * m[8]
        + m[1] * m[5] * m[6]
        + m[2] * m[3] * m[7]
        - m[2] * m[4] * m[6];
    if det.abs() > 0.01 {
        let inv = 1. / det;
        [
            (m[4] * m[8] - m[5] * m[7]) * inv,
            -(m[1] * m[8] - m[2] * m[7]) * inv,
            (m[1] * m[5] - m[2] * m[4]) * inv,
            -(m[3] * m[8] - m[5] * m[6]) * inv,
            (m[0] * m[8] - m[2] * m[6]) * inv,
            -(m[0] * m[5] - m[2] * m[3]) * inv,
            (m[3] * m[7] - m[4] * m[6]) * inv,
            -(m[0] * m[7] - m[1] * m[6]) * inv,
            (m[0] * m[4] - m[1] * m[3]) * inv,
        ]
    } else {
        IDENTITY
    }
}

/// The copy into the `float Gi[9]` and `float Li[9]` of CfdCalcRHS_D.
pub fn to_float(m: &Matrix) -> Matrix {
    m.map(|x| f64::from(x as f32))
}

/// `Det_G` and `Det_L` of CfdCalcRHS_D: the determinant of a `float` matrix,
/// evaluated in `float` arithmetic.
pub fn float_det(m: &Matrix) -> f64 {
    let g = m.map(|x| x as f32);
    f64::from(
        g[0] * g[4] * g[8] - g[0] * g[5] * g[7] - g[1] * g[3] * g[8]
            + g[1] * g[5] * g[6]
            + g[2] * g[3] * g[7]
            - g[2] * g[4] * g[6],
    )
}

/// inv6xdelta_mn: the components L = (L11, L12, L13, L22, L23, L33) of the
/// symmetric Laplacian correction from B L = (-1, 0, 0, -1, 0, -1). A sum of
/// |L| above 100 gives the identity, as in the C++ code, and so does a singular
/// B, where that sum has no bound. A B with a column of zeros, where the C++
/// result is NaN, gives `None`.
pub fn inv6xdelta_mn(mut b: [[f64; 6]; 6]) -> Option<[f64; 6]> {
    const UNIT: [f64; 6] = [1., 0., 0., 1., 0., 1.];
    let mut rhs: [f64; 6] = [-1., 0., 0., -1., 0., -1.];
    let scale = b.iter().flatten().fold(0_f64, |s, x| s.max(x.abs()));
    if (0..6).any(|k| b.iter().all(|row| row[k] == 0.)) {
        return None;
    }
    for k in 0..6 {
        let pivot = (k..6).max_by(|&i, &j| b[i][k].abs().total_cmp(&b[j][k].abs()))?;
        b.swap(k, pivot);
        rhs.swap(k, pivot);
        if !b[k][k].is_finite() {
            return None;
        }
        if b[k][k].abs() <= 6. * f64::EPSILON * scale {
            return Some(UNIT);
        }
        let row = b[k];
        for i in k + 1..6 {
            let factor = b[i][k] / row[k];
            for (v, coeff) in b[i][k + 1..].iter_mut().zip(&row[k + 1..]) {
                *v -= factor * coeff;
            }
            rhs[i] -= factor * rhs[k];
        }
    }
    for i in (0..6).rev() {
        for j in i + 1..6 {
            rhs[i] -= b[i][j] * rhs[j];
        }
        rhs[i] /= b[i][i];
        if !rhs[i].is_finite() {
            return None;
        }
    }
    if rhs.iter().map(|x| x.abs()).sum::<f64>() > 100. {
        return Some(UNIT);
    }
    Some(rhs)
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

// The neighbors that the correction matrices visit: inside the support, not the
// marker itself and without a code below -1.5.
fn moment_samples<'a>(
    p: &'a Params,
    s: &'a State,
    range: &'a [u32],
    index: usize,
) -> impl Iterator<Item = (Vec3, Vec3)> + 'a {
    let radius = p.h_multiplier * p.h;
    let pos_a = s.position[index];
    range.iter().map(|&j| j as usize).filter_map(move |j| {
        if j == index {
            return None;
        }
        let (rij, _) = periodic_distance(pos_a, s.position[j], p.periods, p.eps_min_dis * p.h);
        let dd = rij.x * rij.x + rij.y * rij.y + rij.z * rij.z;
        if dd > radius * radius || s.rho_pres_mu[j][3] < -1.5 {
            return None;
        }
        Some((rij, p.kernel.gradient(rij, p.h)))
    })
}

/// calc_G_Matrix, then calc_A_Matrix and calc_L_Matrix for the marker
/// `index`: the gradient correction G and the Laplacian correction L in double
/// precision, before the copy into `float`. L is `None` where [inv6xdelta_mn]
/// has no solution (the C++ values are NaN). A wall marker gives the identity
/// for both.
pub fn correction_matrices(
    p: &Params,
    s: &State,
    start: &[u32],
    list: &[u32],
    index: usize,
) -> Result<(Matrix, Option<Matrix>), Error> {
    let range = neighbors(s, start, list, index)?;
    let code = s.rho_pres_mu[index][3];
    if code > -0.5 && code < 0.5 {
        return Ok((IDENTITY, Some(IDENTITY)));
    }
    let mut m = [0.; 9];
    for (rij, grad) in moment_samples(p, s, range, index) {
        let g = grad * p.volume0;
        let r = [rij.x, rij.y, rij.z];
        for (row, ri) in m.as_chunks_mut::<3>().0.iter_mut().zip(r) {
            row[0] -= ri * g.x;
            row[1] -= ri * g.y;
            row[2] -= ri * g.z;
        }
    }
    let g = invert_moment(&m);
    let v_j = p.marker_mass / p.rho0;
    let mut a = [0.; 27];
    for (rij, grad) in moment_samples(p, s, range, index) {
        let r = [rij.x, rij.y, rij.z];
        let blocks = a.as_chunks_mut::<9>().0.iter_mut();
        for (block, row) in blocks.zip(g.as_chunks::<3>().0) {
            let com = (row[0] * grad.x + row[1] * grad.y + row[2] * grad.z) * v_j;
            for (k, entry) in block.iter_mut().enumerate() {
                *entry += r[k / 3] * r[k % 3] * com;
            }
        }
    }
    let mut b = [[0.; 6]; 6];
    // The rows (m, n) = 11, 12, 13, 22, 23, 33 and their entries of A.
    const ROWS: [(usize, usize, usize, usize); 6] = [
        (0, 9, 18, 0),
        (1, 10, 19, 1),
        (2, 11, 20, 2),
        (4, 13, 22, 4),
        (5, 14, 23, 5),
        (8, 17, 26, 8),
    ];
    for (rij, grad) in moment_samples(p, s, range, index) {
        let d = length(rij);
        let e = rij / d;
        let columns = [
            e.x * grad.x,
            e.x * grad.y + e.y * grad.x,
            e.x * grad.z + e.z * grad.x,
            e.y * grad.y,
            e.y * grad.z + e.z * grad.y,
            e.z * grad.z,
        ];
        let r = [rij.x, rij.y, rij.z];
        let ev = [e.x, e.y, e.z];
        for (row, &(a1, a2, a3, mn)) in b.iter_mut().zip(&ROWS) {
            let com = (a[a1] * e.x + a[a2] * e.y + a[a3] * e.z + r[mn / 3] * ev[mn % 3]) * v_j;
            for (entry, col) in row.iter_mut().zip(columns) {
                *entry += com * col;
            }
        }
    }
    let l = inv6xdelta_mn(b).map(|l| [l[0], l[1], l[2], l[1], l[3], l[4], l[2], l[4], l[5]]);
    Ok((g, l))
}

fn product(m: &Matrix, v: Vec3) -> Vec3 {
    Vec3::new(
        m[0] * v.x + m[1] * v.y + m[2] * v.z,
        m[3] * v.x + m[4] * v.y + m[5] * v.z,
        m[6] * v.x + m[7] * v.y + m[8] * v.z,
    )
}

/// GradientOperator: the corrected gradient contribution of B to f at A, with
/// the `float` matrix `g`.
pub fn gradient_operator(
    p: &Params,
    g: &Matrix,
    dist3: Vec3,
    f_a: f64,
    f_b: f64,
    rho_b: f64,
) -> Vec3 {
    let grad = product(g, p.kernel.gradient(dist3, p.h));
    let vol = p.marker_mass / rho_b;
    let fji = f_b - f_a;
    Vec3::new(fji * grad.x * vol, fji * grad.y * vol, fji * grad.z * vol)
}

/// LaplacianOperator: the corrected Laplacian contribution of B to f at A and
/// the three factors of the gradient term, with the `float` matrix `l`.
pub fn laplacian_operator(
    p: &Params,
    l: &Matrix,
    dist3: Vec3,
    f_a: f64,
    f_b: f64,
    rho_b: f64,
) -> [f64; 4] {
    let gw = p.kernel.gradient(dist3, p.h);
    let d = length(dist3);
    let e = dist3 / d;
    let vol = p.marker_mass / rho_b;
    let fij = f_a - f_b;
    let part1 = l[0] * (e.x * gw.x)
        + l[1] * (e.x * gw.y)
        + l[2] * (e.x * gw.z)
        + l[3] * (e.y * gw.x)
        + l[4] * (e.y * gw.y)
        + l[5] * (e.y * gw.z)
        + l[6] * (e.z * gw.x)
        + l[7] * (e.z * gw.y)
        + l[8] * (e.z * gw.z);
    let part2 = fij / d * vol;
    let part3 = Vec3::new(-e.x, -e.y, -e.z) * vol;
    [
        2. * part1 * part2,
        part3.x * (2. * part1),
        part3.y * (2. * part1),
        part3.z * (2. * part1),
    ]
}

fn add4(a: &mut [f64; 4], b: [f64; 4]) {
    for (x, y) in a.iter_mut().zip(b) {
        *x += y;
    }
}

/// CfdCalcRHS_D for the marker `index`: the pair rates summed over the
/// neighbors inside the support, replaced by the corrected operators where
/// both consistency flags are set and the stencil passes the checks of the C++
/// code (0.9 < det G, det L < 1.1 and a kernel sum above 0.9), the
/// free-surface flag and the two time-step estimates. Wall markers give the
/// default (zero) rates.
pub fn rhs(
    p: &Params,
    s: &State,
    start: &[u32],
    list: &[u32],
    index: usize,
) -> Result<Rates, Error> {
    let range = neighbors(s, start, list, index)?;
    if !p.valid() {
        return Err(Error::InvalidInput);
    }
    let rho_a = s.rho_pres_mu[index];
    if rho_a[3] > -0.5 && rho_a[3] < 0.5 {
        return Ok(Rates::default());
    }
    let pos_a = s.position[index];
    let vel_a = s.velocity[index];
    let radius = p.h_multiplier * p.h;
    let is_sph = rho_a[3] < -0.5 && rho_a[3] > -1.5;
    let fluid = is_fluid(rho_a[3]);
    let corrected = p.consistent_gradient && p.consistent_laplacian;
    let (mut gi, mut li) = (IDENTITY, IDENTITY);
    if corrected {
        let (g, l) = correction_matrices(p, s, start, list, index)?;
        (gi, li) = (g, l.unwrap_or([f64::NAN; 9]));
    }
    let (gi, li) = (to_float(&gi), to_float(&li));
    let mut deriv = [0.; 4];
    let mut pre_gra = Vec3::ZERO;
    let mut vel_gra = [Vec3::ZERO; 3];
    let mut vel_lap = [[0.; 4]; 3];
    let mut sum_w_i = p.kernel.value(0., p.h) * p.volume0;
    let mut max_vel_diff = 0.;
    let mut nabla_r = 0.;
    for &j in range {
        let j = j as usize;
        if j == index {
            continue;
        }
        let (dist3, _) = periodic_distance(pos_a, s.position[j], p.periods, p.eps_min_dis * p.h);
        let dd = dist3.x * dist3.x + dist3.y * dist3.y + dist3.z * dist3.z;
        if dd > radius * radius {
            continue;
        }
        let rho_b = s.rho_pres_mu[j];
        if is_bce(rho_a[3]) && is_bce(rho_b[3]) {
            continue;
        }
        let d = length(dist3);
        let grad_w = p.kernel.gradient(dist3, p.h);
        if d > p.h * 1.0e-9 {
            nabla_r += p.volume0 * (-dist3).dot(grad_w);
        }
        let vel_b = s.velocity[j];
        let rate = pair_rate(
            p,
            grad_w,
            dist3,
            d,
            vel_a,
            vel_b,
            rho_a,
            rho_b,
            &mut max_vel_diff,
        );
        add4(&mut deriv, rate);
        if corrected {
            pre_gra += gradient_operator(p, &gi, dist3, -rho_a[1], rho_b[1], rho_b[0]);
            let (va, vb) = ([vel_a.x, vel_a.y, vel_a.z], [vel_b.x, vel_b.y, vel_b.z]);
            for k in 0..3 {
                vel_gra[k] += gradient_operator(p, &gi, dist3, va[k], vb[k], rho_b[0]);
            }
            for k in 0..3 {
                add4(
                    &mut vel_lap[k],
                    laplacian_operator(p, &li, dist3, va[k], vb[k], rho_b[0]),
                );
            }
            if d > p.h * 1.0e-9 {
                sum_w_i += p.kernel.value(d, p.h) * p.volume0;
            }
        }
    }
    if corrected && is_sph && float_det(&gi) > 0.9 && float_det(&gi) < 1.1 {
        let det_l = float_det(&li);
        if det_l > 0.9 && det_l < 1.1 && sum_w_i > 0.9 {
            let nu = p.mu0 / p.rho0;
            let pg = [pre_gra.x, pre_gra.y, pre_gra.z];
            for k in 0..3 {
                let (g, l) = (vel_gra[k], vel_lap[k]);
                deriv[k] = -pg[k] / rho_a[0] + (l[0] + g.x * l[1] + g.y * l[2] + g.z * l[3]) * nu;
            }
            deriv[3] = -p.rho0 * (vel_gra[0].x + vel_gra[1].y + vel_gra[2].z);
        }
    }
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
        free_surface: nabla_r < p.free_surface_threshold,
        nabla_r,
        courant_dt,
        acceleration_dt,
    })
}
