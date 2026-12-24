//! The implicit SPH force step of Chrono::FSI (`SphForceISPH::ForceSPH`, SphForceISPH.cu, with the
//! operators and the Jacobi iteration of SphGeneral.cu), as the integration scheme `IMPLICIT_SPH`
//! runs it on the sorted markers of a fluid (CFD) problem:
//!
//! 1. `PreProcessor`: `calcRho_kernel` replaces the density of every marker by the kernel sum
//!    `rho_i = sum m_j W_ij` and stores the volume `V_i = m_i / rho_i`; then
//!    `Function_Gradient_Laplacian_Operator` fills, for each entry of the neighbor lists, the
//!    gradient operator `A_G` and the Laplacian operator
//!    `A_L` of the conservative form (`gradient_type` 0 and `laplacian_type` 0, the only values
//!    that ChFsiFluidSystemSPH sets).
//! 2. `V_star_Predictor`: the momentum equation without the pressure, Crank-Nicolson in the viscous
//!    term, `(rho_i / dt - mu_i A_L / 2) v* = rho_i v / dt + mu_i (A_L v) / 2 + rho_i (g + f)` for a
//!    fluid particle and the Shepard-weighted wall condition `sum_j W_ij v*_j + den v*_i = 2 den V_i`
//!    for a boundary marker of prescribed velocity `V_i` (`BCE_Vel_Acc`); solved by Jacobi
//!    iteration (`Jacobi_SOR_Iter`, `Update_AND_Calc_Res`) to a largest change of 1e-10 m/s.
//! 3. `Pressure_Equation`: the pressure Poisson equation for `q = p dt`,
//!    `(A_L / rho_i - grad rho_i . A_G / rho_i^2) q = div v*` for a particle with full support
//!    (density at least 0.8 rho0 and more than a fifth of the neighbors of a full support), `q =
//!    base_pressure` for the others, and the Neumann condition of Adami for a boundary marker;
//!    solved by Jacobi iteration to the absolute tolerance `LinearSolver_Abs_Tol` (at least 3 and at
//!    most `LinearSolver_Max_Iter` iterations; the default tolerance 0 runs them all).
//! 4. `Velocity_Correction_and_update`: `v = v* - dt grad q / (dt rho0)` with the symmetric pressure
//!    gradient, the new positions of the fluid particles `x += dt v`, the pressure `p = q / dt`, and
//!    the rates `derivVelRho = m (-grad q / dt + mu A_L v + f + g) / rho` that the body forces sum.
//! 5. `PreProcessor` again at the new positions (same neighbor lists), then `Shifting`: each fluid
//!    particle moves by `beta r0^2 |v_max| dt sum_j m_j r_ij / |r_ij|^3 / m_bar`, with its density,
//!    pressure and velocity carried along their gradients, and gains the XSPH velocity
//!    `eps sum_j (v_j - v_i) W_ij m_j / rho_bar`.
//!
//! Defect of the compiled kernels (`compiled_quirks`): every neighbor list starts with the marker
//! itself, and `Distance` replaces the zero separation of that entry by `(epsMinMarkersDis h, 0,
//! 0)` (SphGeneral.cuh:357). `Shifting` guards its sum with `d > 0` (SphForceISPH.cu:831) to leave
//! the marker out, but the replaced separation passes the guard, so the sum gains `m (1, 0, 0) /
//! (eps h)^2`, larger than the rest of the sum by four orders for eps = 0.01: once the fluid moves,
//! every particle drifts along +X. By default the port leaves the marker out of that sum, as the
//! guard intends; `compiled_quirks` keeps the compiled term. The other kernels keep the self
//! entry as compiled.
//!
//! Only the Jacobi iteration runs: SphForceISPH creates no other solver (its creation is commented
//! out) and dereferences the missing one for BICGSTAB or GMRES (SphForceISPH.cu:1121).
//! `Pressure_Constraint`, `ClampPressure` and the non-Newtonian model have no setter and stay off;
//! `PPE_relaxation` stays 1. The surface normals and the correction tensors of
//! `calcNormalizedRho_Gi_fillInMatrixIndices` and `calc_A_tensor` feed no term of the conservative
//! form and are not computed.
use super::{grid::periodic_distance, length, Kernel};
use crate::math::Vec3;

/// Largest number of neighbor list entries (markers themselves included) that one step accepts:
/// the step holds six values per entry.
pub const MAX_ENTRIES: usize = if cfg!(target_arch = "wasm32") {
    1 << 19
} else {
    1 << 22
};

/// Largest `LinearSolver_Max_Iter` that a step accepts (the default is 1000).
pub const MAX_ITERATIONS: u32 = 10_000;

/// Largest product of the list entries and `LinearSolver_Max_Iter` that one step accepts: each of
/// the two Jacobi solves sweeps every entry once per iteration, and the pressure solve runs all
/// its iterations under the default tolerance 0. The bound admits the default 1000 iterations at
/// [MAX_ENTRIES] entries (about 1.2 s for 2^19 entries in Wasm) and refuses, for example, 10,000
/// iterations there (about 12 s in Wasm, a minute natively at 2^22 entries).
pub const MAX_WORK: u64 = MAX_ENTRIES as u64 * 1000;

/// `PPE_relaxation` of `Update_AND_Calc_Res`, which ChFsiFluidSystemSPH fixes at 1.
const RELAXATION: f64 = 1.;

/// `EPSILON` of SphGeneral.cuh.
const EPSILON: f64 = 1e-8;

/// The parameters of `ChFsiParamsSPH` that the implicit step reads (SI units).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Params {
    pub kernel: Kernel,
    /// Kernel length `h` (m).
    pub h: f64,
    /// Support radius over `h` (`h_multiplier`).
    pub h_multiplier: f64,
    /// `d0_multiplier = h / d0`; the operators take the marker mass `(h / d0_multiplier)^3 rho0`.
    pub d0_multiplier: f64,
    /// Reference density (kg/m^3).
    pub rho0: f64,
    /// `markerMass` (kg) of the velocity correction and the shifting.
    pub marker_mass: f64,
    /// `epsMinMarkersDis`: separations below `eps h` count as `(eps h, 0, 0)`.
    pub eps_min_dis: f64,
    /// Gravity and the body force `bodyForce3` (m/s^2), kept apart for their order of addition.
    pub gravity: Vec3,
    pub body_force: Vec3,
    /// `base_pressure` (Pa) of particles without full support and isolated boundary markers.
    pub base_pressure: f64,
    /// `LinearSolver_Abs_Tol` and `LinearSolver_Max_Iter` of the pressure iteration (the velocity
    /// iteration stops at 1e-10).
    pub abs_tol: f64,
    pub max_iter: u32,
    /// `shifting_beta_implicit` and `shifting_xsph_eps`.
    pub shifting_beta: f64,
    pub xsph_eps: f64,
    /// `num_neighbors`: the lattice points within the support of a marker, itself included.
    pub num_neighbors: u32,
    /// `use_density_based_projection` and its weight `Alpha`. ChFsiFluidSystemSPH sets `Alpha` to
    /// the default kernel length 1.2 x 0.01 m in its constructor (ChFsiFluidSystemSPH.cpp:141) and
    /// never updates it, whatever the spacing.
    pub density_projection: bool,
    pub alpha: f64,
    /// Box length of each periodic axis, zero for the others (m).
    pub periods: Vec3,
}

impl Params {
    fn valid(&self) -> bool {
        let finite = [
            self.h,
            self.h_multiplier,
            self.d0_multiplier,
            self.rho0,
            self.marker_mass,
            self.eps_min_dis,
            self.base_pressure,
            self.abs_tol,
            self.shifting_beta,
            self.xsph_eps,
            self.alpha,
        ]
        .iter()
        .all(|x| x.is_finite());
        finite
            && self.h > 0.
            && self.h_multiplier > 0.
            && self.d0_multiplier > 0.
            && self.rho0 > 0.
            && self.marker_mass > 0.
            && self.eps_min_dis >= 0.
            && self.abs_tol >= 0.
            && self.max_iter <= MAX_ITERATIONS
            && self.gravity.is_finite()
            && self.body_force.is_finite()
            && self.periods.is_finite()
    }
}

/// Velocity and acceleration (m/s, m/s^2) that `BCE_Vel_Acc` prescribes for a boundary marker: zero
/// for a fixed wall, the rigid motion of its body for a body marker.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Prescribed {
    pub velocity: Vec3,
    pub acceleration: Vec3,
}

/// The sorted marker arrays that the step changes (`posRadD`, `velMasD`, `rhoPresMuD`).
pub struct Markers<'a> {
    pub position: &'a mut [Vec3],
    pub velocity: &'a mut [Vec3],
    pub rho_pres_mu: &'a mut [[f64; 4]],
}

/// Iterations and largest change of the last iteration of one Jacobi solve.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Solve {
    pub iterations: u32,
    pub residual: f64,
}

/// What a step hands on besides the markers.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Output {
    /// `derivVelRhoD` (its first three components; the fourth is zero): the force per marker that
    /// the body forces sum without the marker mass (N).
    pub deriv: Vec<Vec3>,
    /// The velocity and pressure solves.
    pub predictor: Solve,
    pub pressure: Solve,
}

/// Rejections of [force].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Mismatched lengths, a neighbor list that does not start with its marker, an index out of
    /// range, an invalid parameter or step.
    InvalidInput,
    /// More than [MAX_ENTRIES] list entries, or more than [MAX_WORK] entries times iterations.
    TooLarge,
    /// A non-finite state after the step.
    NotFinite,
}

fn cube(x: f64) -> f64 {
    x * x * x
}

/// The gradient and Laplacian operators of `PreProcessor` per list entry (the function operator
/// `A_f` feeds only diagnostics of the compiled step and is left out).
struct Operators {
    a_g: Vec<Vec3>,
    a_l: Vec<f64>,
}

struct Ctx<'a> {
    p: &'a Params,
    start: &'a [u32],
    list: &'a [u32],
    quirks: bool,
}

impl Ctx<'_> {
    fn range(&self, i: usize) -> std::ops::Range<usize> {
        self.start[i] as usize..self.start[i + 1] as usize
    }

    fn distance(&self, a: Vec3, b: Vec3) -> Vec3 {
        periodic_distance(a, b, self.p.periods, self.p.eps_min_dis * self.p.h).0
    }

    fn mass(&self) -> f64 {
        cube(self.p.h / self.p.d0_multiplier) * self.p.rho0
    }

    fn w(&self, d: f64) -> f64 {
        self.p.kernel.value(d, self.p.h)
    }

    fn grad(&self, r: Vec3) -> Vec3 {
        self.p.kernel.gradient(r, self.p.h)
    }

    /// calcRho_kernel (SphGeneral.cu) and Function_Gradient_Laplacian_Operator.
    fn pre_process(&self, pos: &[Vec3], rpm: &mut [[f64; 4]]) -> Operators {
        let n = pos.len();
        let support = self.p.h_multiplier * self.p.h;
        let mut volume = vec![1e-3; n];
        for i in 0..n {
            if rpm[i][3] == -2. {
                continue;
            }
            let m_i = self.mass();
            let mut sum_mw = 0.;
            for c in self.range(i) {
                let j = self.list[c] as usize;
                let d = length(self.distance(pos[i], pos[j]));
                if d > support || rpm[j][3] <= -2. {
                    continue;
                }
                sum_mw += self.mass() * self.w(d);
            }
            volume[i] = m_i / sum_mw;
            rpm[i][0] = sum_mw;
        }
        let entries = self.list.len();
        let mut op = Operators {
            a_g: vec![Vec3::ZERO; entries],
            a_l: vec![0.; entries],
        };
        for i in 0..n {
            if rpm[i][3] <= -2. {
                continue;
            }
            let s = self.start[i] as usize;
            let v_i = volume[i];
            for c in self.range(i) {
                let j = self.list[c] as usize;
                let rij = self.distance(pos[i], pos[j]);
                let v_j = volume[j];
                let g = self.grad(rij);
                op.a_g[c] = g * v_j;
                let t = op.a_g[s] - g * v_j;
                op.a_g[s] = t;
            }
            for c in self.range(i) {
                let j = self.list[c] as usize;
                let rij = self.distance(pos[i], pos[j]);
                let d = length(rij);
                let eij = rij / d;
                let h_ij = 0.5 * (self.p.h + self.p.h);
                let g = self.grad(rij);
                let v_j = volume[j];
                if d < EPSILON {
                    continue;
                }
                let common = 1.0 / v_j * (v_j * v_j + v_i * v_i) * rij.dot(g);
                let den = d * d + h_ij * h_ij * self.p.eps_min_dis;
                op.a_l[c] -= common / den;
                op.a_l[s] += common / den;
                for k in self.range(i) {
                    op.a_l[k] -= common * op.a_g[k].dot(eij);
                }
            }
        }
        op
    }
}

fn jacobi3(
    a: &[f64],
    b: &[Vec3],
    ctx: &Ctx,
    n: usize,
    x_old: &mut [Vec3],
    x_new: &mut [Vec3],
) -> f64 {
    for i in 0..n {
        let r = ctx.range(i);
        let mut sum = Vec3::ZERO;
        for c in r.start + 1..r.end {
            sum += x_old[ctx.list[c] as usize] * a[c];
        }
        x_new[i] = (b[i] - sum) / a[r.start];
    }
    let mut largest = f64::NEG_INFINITY;
    for i in 0..n {
        x_new[i] = x_old[i] * (1. - RELAXATION) + x_new[i] * RELAXATION;
        let res = length(x_old[i] - x_new[i]);
        x_old[i] = x_new[i];
        largest = largest.max(res);
    }
    largest
}

fn jacobi1(a: &[f64], b: &[f64], ctx: &Ctx, n: usize, x_old: &mut [f64], x_new: &mut [f64]) -> f64 {
    for i in 0..n {
        let r = ctx.range(i);
        let mut sum = 0.;
        for c in r.start + 1..r.end {
            sum += a[c] * x_old[ctx.list[c] as usize];
        }
        x_new[i] = (b[i] - sum) / a[r.start];
    }
    let mut largest = f64::NEG_INFINITY;
    for i in 0..n {
        x_new[i] = (1. - RELAXATION) * x_old[i] + RELAXATION * x_new[i];
        let res = (x_old[i] - x_new[i]).abs();
        x_old[i] = x_new[i];
        largest = largest.max(res);
    }
    largest
}

/// Checks the arrays and the CSR lists: `start` holds `n + 1` nondecreasing offsets into `list`,
/// each list starts with its own marker and names markers below `n`.
fn check(m: &Markers, prescribed: &[Prescribed], start: &[u32], list: &[u32]) -> Result<(), Error> {
    let n = m.position.len();
    if n == 0
        || m.velocity.len() != n
        || m.rho_pres_mu.len() != n
        || prescribed.len() != n
        || start.len() != n + 1
    {
        return Err(Error::InvalidInput);
    }
    if list.len() > MAX_ENTRIES {
        return Err(Error::TooLarge);
    }
    if start[0] != 0 || start[n] as usize != list.len() {
        return Err(Error::InvalidInput);
    }
    for i in 0..n {
        let (s, e) = (start[i] as usize, start[i + 1] as usize);
        if s >= e
            || e > list.len()
            || list[s] as usize != i
            || list[s..e].iter().any(|&j| j as usize >= n)
        {
            return Err(Error::InvalidInput);
        }
    }
    let finite = m
        .position
        .iter()
        .chain(m.velocity.iter())
        .all(|v| v.is_finite())
        && m.rho_pres_mu
            .iter()
            .all(|r| r.iter().all(|x| x.is_finite()))
        && prescribed
            .iter()
            .all(|b| b.velocity.is_finite() && b.acceleration.is_finite());
    if finite {
        Ok(())
    } else {
        Err(Error::InvalidInput)
    }
}

/// One implicit step `SphForceISPH::ForceSPH(y, t, dt)` of the sorted markers `m` with the neighbor
/// lists `start`/`list` (`numNeighborsPerPart` after its scan and `neighborList`, each list led by
/// its own marker) and the boundary motion `prescribed`. The markers change in place; a rejection
/// leaves them unchanged. `compiled_quirks` keeps the self term of the shifting sum (see the module
/// documentation).
pub fn force(
    p: &Params,
    m: &mut Markers,
    prescribed: &[Prescribed],
    start: &[u32],
    list: &[u32],
    dt: f64,
    compiled_quirks: bool,
) -> Result<Output, Error> {
    if !p.valid() || !(dt.is_finite() && dt > 0.) {
        return Err(Error::InvalidInput);
    }
    check(m, prescribed, start, list)?;
    if list.len() as u64 * u64::from(p.max_iter) > MAX_WORK {
        return Err(Error::TooLarge);
    }
    let n = m.position.len();
    let ctx = Ctx {
        p,
        start,
        list,
        quirks: compiled_quirks,
    };
    let mut pos = m.position.to_vec();
    let mut vel = m.velocity.to_vec();
    let mut rpm = m.rho_pres_mu.to_vec();
    let max_vel = vel.iter().map(|v| length(*v)).fold(0., f64::max);

    let op = ctx.pre_process(&pos, &mut rpm);
    let entries = list.len();
    let mut a = vec![0.; entries];

    // V_star_Predictor.
    let mut b3 = vec![Vec3::ZERO; n];
    for i in 0..n {
        let r = ctx.range(i);
        let s = r.start;
        let code = rpm[i][3];
        if code <= -2. {
            a[s] = 1.;
            b3[i] = Vec3::ZERO;
            continue;
        }
        let rho_i = rpm[i][0];
        let mu_i = rpm[i][2];
        if code == -1. {
            let mut laplacian_u = Vec3::ZERO;
            for c in r.clone() {
                laplacian_u += vel[list[c] as usize] * op.a_l[c];
            }
            // Crank-Nicolson with weight 1/2; the non-Newtonian terms vanish.
            for c in r.clone() {
                a[c] = -0.5 * mu_i * op.a_l[c];
            }
            a[s] += rho_i / dt;
            let g = p.gravity + p.body_force;
            b3[i] += vel[i] * rho_i / dt + laplacian_u * ((1. - 0.5) * mu_i) + g * rho_i;
        } else if code > -1. {
            let mut den = 0.;
            for c in r.start + 1..r.end {
                let j = list[c] as usize;
                if rpm[j][3] != -1. {
                    continue;
                }
                let w = ctx.w(length(ctx.distance(pos[i], pos[j])));
                a[c] = w;
                den += w;
            }
            let v = prescribed[i].velocity;
            if den < EPSILON {
                a[s] = 1.;
                b3[i] = v;
            } else {
                a[s] = den;
                b3[i] = v * 2. * den;
            }
        }
    }
    let mut v_old = vec![Vec3::ZERO; n];
    let mut v_new = vec![Vec3::ZERO; n];
    let mut predictor = Solve {
        iterations: 0,
        residual: 100.,
    };
    while (predictor.residual > 1e-10 || predictor.iterations < 3)
        && predictor.iterations < p.max_iter
    {
        predictor.residual = jacobi3(&a, &b3, &ctx, n, &mut v_old, &mut v_new);
        predictor.iterations += 1;
    }

    // Pressure_Equation.
    let time_scale = if p.density_projection { dt * dt } else { dt };
    a.iter_mut().for_each(|x| *x = 0.);
    let mut b1 = vec![0.; n];
    let mut q_old = vec![0.; n];
    let mut q_new = vec![0.; n];
    let full_neighbors = (0.2 * p.num_neighbors as f64) as u32;
    let body_force = p.gravity + p.body_force;
    for i in 0..n {
        let r = ctx.range(i);
        let s = r.start;
        let code = rpm[i][3];
        if code <= -2. {
            a[s] = 1.;
            b1[i] = 0.;
            continue;
        }
        let rho_i = rpm[i][0];
        let full_support = rho_i >= 0.8 * p.rho0 && (r.end - r.start) as u32 > full_neighbors;
        let mut grad_rho = Vec3::ZERO;
        let mut div_star = 0.;
        for c in r.clone() {
            let j = list[c] as usize;
            div_star += op.a_g[c].dot(v_new[j]);
            grad_rho += op.a_g[c] * rpm[j][0];
        }
        let rho_star = rho_i - p.rho0 * div_star * dt;
        if code == -1. {
            if full_support {
                for c in r.clone() {
                    a[c] = 1. / rho_i * op.a_l[c] - 1.0 / (rho_i * rho_i) * grad_rho.dot(op.a_g[c]);
                }
                b1[i] = if p.density_projection {
                    // The divergence term of the C++ carries a factor 0.
                    p.alpha * (p.rho0 - rho_star) / p.rho0 * (time_scale / (dt * dt))
                } else {
                    div_star * (time_scale / dt)
                };
            } else {
                b1[i] = p.base_pressure;
                a[s] = 1.0;
            }
        } else if code > -1. {
            let acc = prescribed[i].acceleration;
            let mut rhs = 0.;
            let mut den = 0.;
            for c in r.clone() {
                let j = list[c] as usize;
                if rpm[j][3] != -1. {
                    continue;
                }
                let rij = ctx.distance(pos[i], pos[j]);
                let w = ctx.w(length(rij));
                a[c] = -w;
                let rho_bar = 0.5 * (rpm[i][0] + rpm[j][0]);
                den += w;
                rhs += (body_force - acc).dot(rij) * rho_bar * w;
            }
            if den.abs() > EPSILON {
                a[s] = den;
                b1[i] = rhs;
            } else {
                a[s] = 1.0;
                b1[i] = p.base_pressure;
            }
            q_new[i] = rpm[i][1] * time_scale;
            b1[i] *= time_scale;
        }
    }
    let mut pressure = Solve {
        iterations: 0,
        residual: 100.,
    };
    while (pressure.residual > p.abs_tol || pressure.iterations < 3)
        && pressure.iterations < p.max_iter
    {
        pressure.residual = jacobi1(&a, &b1, &ctx, n, &mut q_old, &mut q_new);
        pressure.iterations += 1;
    }

    // Velocity_Correction_and_update, on copies of the state before it.
    let (pos_old, rpm_old, vel_old) = (pos.clone(), rpm.clone(), vel.clone());
    let mut deriv = vec![Vec3::ZERO; n];
    for i in 0..n {
        let rho_i = rpm_old[i][0];
        let mut grad_q = Vec3::ZERO;
        let mut laplacian_v = Vec3::ZERO;
        for c in ctx.range(i) {
            let j = list[c] as usize;
            let m_j = p.marker_mass;
            let rho_j = rpm_old[j][0];
            let g = ctx.grad(ctx.distance(pos_old[i], pos_old[j]));
            if rpm_old[j][3] > -1. && rpm_old[i][3] > -1. {
                continue;
            }
            grad_q += g * (m_j * rho_i * (q_new[i] / (rho_i * rho_i) + q_new[j] / (rho_j * rho_j)));
            laplacian_v += vel_old[j] * op.a_l[c];
        }
        let grad_q_i = grad_q / time_scale;
        let correction = -grad_q_i * dt / p.rho0;
        let v = v_new[i] + correction;
        vel[i] = v;
        let mu_i = rpm_old[i][2];
        let f = (-grad_q / time_scale + laplacian_v * mu_i + p.body_force + p.gravity)
            * p.marker_mass
            / rpm_old[i][0];
        deriv[i] = f;
        rpm[i][1] = q_new[i] / time_scale;
        if rpm_old[i][3] == -1. {
            pos[i] = pos_old[i] + v * dt;
        }
    }

    // PreProcessor at the new positions, then Shifting.
    let op = ctx.pre_process(&pos, &mut rpm);
    let (pos_old, rpm_old, vel_old) = (pos.clone(), rpm.clone(), vel.clone());
    for i in 0..n {
        let r = ctx.range(i);
        let mut inner = Vec3::ZERO;
        let (mut m_bar, mut r0) = (0., 0.);
        let mut xsph = Vec3::ZERO;
        for c in r.clone() {
            let j = list[c] as usize;
            let rij = ctx.distance(pos_old[i], pos_old[j]);
            let d = length(rij);
            let m_j = p.marker_mass;
            if rpm_old[j][3] == -1. {
                let w = ctx.w(d);
                let rho_bar = 0.5 * (rpm_old[i][0] + rpm_old[j][0]);
                xsph += (vel_old[j] - vel_old[i]) * w * m_j / rho_bar;
            }
            m_bar += m_j;
            r0 += d;
            if d > 0. && (ctx.quirks || j != i) {
                inner += rij * m_j / (d * d * d);
            }
        }
        if rpm_old[i][3] == -1. {
            let count = (r.end - r.start + 1) as f64;
            r0 /= count;
            m_bar /= count;
        }
        let mut shift = Vec3::ZERO;
        if m_bar.abs() > EPSILON {
            shift = inner * (p.shifting_beta * r0 * r0 * max_vel * dt) / m_bar;
        }
        let (mut grad_p, mut grad_rho) = (Vec3::ZERO, Vec3::ZERO);
        let (mut grad_ux, mut grad_uy, mut grad_uz) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
        for c in r.clone() {
            let j = list[c] as usize;
            let g = op.a_g[c];
            grad_p += g * rpm_old[j][1];
            grad_rho += g * rpm_old[j][0];
            grad_ux += g * vel_old[j].x;
            grad_uy += g * vel_old[j].y;
            grad_uz += g * vel_old[j].z;
        }
        if rpm_old[i][3] == -1. {
            pos[i] += shift;
            rpm[i][1] += shift.dot(grad_p);
            rpm[i][0] += shift.dot(grad_rho);
            vel[i].x += shift.dot(grad_ux);
            vel[i].y += shift.dot(grad_uy);
            vel[i].z += shift.dot(grad_uz);
            vel[i] += xsph * p.xsph_eps;
        }
    }
    let finite = pos
        .iter()
        .chain(vel.iter())
        .chain(deriv.iter())
        .all(|v| v.is_finite())
        && rpm.iter().all(|r| r.iter().all(|x| x.is_finite()));
    if !finite {
        return Err(Error::NotFinite);
    }
    m.position.copy_from_slice(&pos);
    m.velocity.copy_from_slice(&vel);
    m.rho_pres_mu.copy_from_slice(&rpm);
    Ok(Output {
        deriv,
        predictor,
        pressure,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> Params {
        Params {
            kernel: Kernel::CubicSpline,
            h: 0.02,
            h_multiplier: 2.,
            d0_multiplier: 1.,
            rho0: 1000.,
            marker_mass: 0.008,
            eps_min_dis: 0.01,
            gravity: Vec3::new(0., 0., -9.8),
            body_force: Vec3::ZERO,
            base_pressure: 0.,
            abs_tol: 0.,
            max_iter: 1000,
            shifting_beta: 1.,
            xsph_eps: 0.5,
            num_neighbors: 27,
            density_projection: false,
            alpha: 1.2 * 0.01,
            periods: Vec3::ZERO,
        }
    }

    /// A lone fluid particle (its list holds only itself): the velocity system is diagonal, so
    /// the Jacobi iteration reaches `v* = v + g dt` at once and stops after the minimum of three
    /// iterations, as does the pressure iteration under a loose tolerance. Without full support the
    /// particle takes the base pressure zero, moves by `dt v*` and feels `m g / rho` with the
    /// density `m W(eps h)` of its own kernel sum.
    #[test]
    fn a_lone_particle_falls_and_the_solves_take_three_iterations() {
        let mut p = params();
        p.abs_tol = 1e3;
        let (dt, v0) = (1e-3, Vec3::new(0.1, 0., 0.));
        let mut pos = vec![Vec3::new(0.1, 0.2, 0.3)];
        let mut vel = vec![v0];
        let mut rpm = vec![[1000., 0., 1e-3, -1.]];
        let out = force(
            &p,
            &mut Markers {
                position: &mut pos,
                velocity: &mut vel,
                rho_pres_mu: &mut rpm,
            },
            &[Prescribed::default()],
            &[0, 1],
            &[0],
            dt,
            false,
        )
        .unwrap();
        assert_eq!((out.predictor.iterations, out.pressure.iterations), (3, 3));
        assert_eq!((out.predictor.residual, out.pressure.residual), (0., 0.));
        let w0 = p.kernel.value(p.eps_min_dis * p.h, p.h);
        let rho = 0.008 * w0;
        assert!((rpm[0][0] - rho).abs() < 1e-12 * rho);
        assert_eq!(rpm[0][1], 0.);
        let v = v0 + p.gravity * dt;
        assert!((vel[0] - v).dot(vel[0] - v) < 1e-28, "{:?}", vel[0]);
        let x = Vec3::new(0.1, 0.2, 0.3) + v * dt;
        assert!((pos[0] - x).dot(pos[0] - x) < 1e-28);
        let f = p.gravity * p.marker_mass / rpm[0][0];
        assert!(
            (out.deriv[0] - f).dot(out.deriv[0] - f) < 1e-30,
            "{:?}",
            out.deriv[0]
        );
    }

    /// Two fluid particles side by side along Y and in motion: the shifting sum of each holds its
    /// neighbor only, which pushes it away from the other along Y; the compiled self term adds
    /// `m (1, 0, 0) / (eps h)^2` and drives both along +X.
    #[test]
    fn the_compiled_shifting_drifts_along_x() {
        let p = params();
        let run = |quirks: bool| {
            let mut pos = vec![Vec3::new(0., 0., 0.), Vec3::new(0., 0.02, 0.)];
            let mut vel = vec![Vec3::new(0., 0., 0.5); 2];
            let mut rpm = vec![[1000., 0., 1e-3, -1.]; 2];
            force(
                &p,
                &mut Markers {
                    position: &mut pos,
                    velocity: &mut vel,
                    rho_pres_mu: &mut rpm,
                },
                &[Prescribed::default(); 2],
                &[0, 2, 4],
                &[0, 1, 1, 0],
                1e-3,
                quirks,
            )
            .unwrap();
            pos
        };
        let (fixed, compiled) = (run(false), run(true));
        assert_eq!(fixed[0].x, 0.);
        assert!(fixed[0].y < 0. && fixed[1].y > 0.02);
        let drift = compiled[0].x - fixed[0].x;
        assert!(drift > 1e3 * (fixed[0].y.abs()), "{drift}");
    }

    #[test]
    fn rejected_input_leaves_the_markers_unchanged() {
        let p = params();
        let pos0 = vec![Vec3::new(0., 0., 0.), Vec3::new(0., 0.02, 0.)];
        let vel0 = vec![Vec3::new(0., 0., 0.5); 2];
        let rpm0 = vec![[1000., 0., 1e-3, -1.]; 2];
        let ok_start = [0u32, 2, 4];
        let ok_list = [0u32, 1, 1, 0];
        type Case = (Params, Vec<u32>, Vec<u32>, f64, usize, Error);
        let cases: Vec<Case> = vec![
            (
                p,
                ok_start.to_vec(),
                ok_list.to_vec(),
                0.,
                2,
                Error::InvalidInput,
            ),
            (
                p,
                ok_start.to_vec(),
                ok_list.to_vec(),
                f64::NAN,
                2,
                Error::InvalidInput,
            ),
            (
                p,
                vec![0, 2],
                ok_list.to_vec(),
                1e-3,
                2,
                Error::InvalidInput,
            ),
            (
                p,
                ok_start.to_vec(),
                vec![1, 0, 1, 0],
                1e-3,
                2,
                Error::InvalidInput,
            ),
            (
                p,
                ok_start.to_vec(),
                vec![0, 2, 1, 0],
                1e-3,
                2,
                Error::InvalidInput,
            ),
            (
                p,
                vec![0, 2, 3],
                ok_list.to_vec(),
                1e-3,
                2,
                Error::InvalidInput,
            ),
            (
                Params { h: -1., ..p },
                ok_start.to_vec(),
                ok_list.to_vec(),
                1e-3,
                2,
                Error::InvalidInput,
            ),
            (
                Params {
                    abs_tol: f64::INFINITY,
                    ..p
                },
                ok_start.to_vec(),
                ok_list.to_vec(),
                1e-3,
                2,
                Error::InvalidInput,
            ),
            (
                Params {
                    max_iter: MAX_ITERATIONS + 1,
                    ..p
                },
                ok_start.to_vec(),
                ok_list.to_vec(),
                1e-3,
                2,
                Error::InvalidInput,
            ),
            (
                p,
                ok_start.to_vec(),
                ok_list.to_vec(),
                1e-3,
                1,
                Error::InvalidInput,
            ),
        ];
        for (k, (q, start, list, dt, prescribed, e)) in cases.into_iter().enumerate() {
            let (mut pos, mut vel, mut rpm) = (pos0.clone(), vel0.clone(), rpm0.clone());
            let r = force(
                &q,
                &mut Markers {
                    position: &mut pos,
                    velocity: &mut vel,
                    rho_pres_mu: &mut rpm,
                },
                &vec![Prescribed::default(); prescribed],
                &start,
                &list,
                dt,
                false,
            );
            assert_eq!(r, Err(e), "case {k}");
            assert_eq!((&pos, &vel, &rpm), (&pos0, &vel0, &rpm0), "case {k}");
        }
        // A non-finite marker.
        let (mut pos, mut vel, mut rpm) = (pos0.clone(), vel0.clone(), rpm0.clone());
        vel[1].z = f64::NAN;
        let r = force(
            &p,
            &mut Markers {
                position: &mut pos,
                velocity: &mut vel,
                rho_pres_mu: &mut rpm,
            },
            &[Prescribed::default(); 2],
            &ok_start,
            &ok_list,
            1e-3,
            false,
        );
        assert_eq!(r, Err(Error::InvalidInput));
        assert_eq!((&pos, &rpm), (&pos0, &rpm0));
    }

    /// The lists may hold [MAX_ENTRIES] entries, not one more (checked before the step allocates).
    #[test]
    fn the_entry_count_is_limited() {
        let (mut pos, mut vel, mut rpm) = (
            vec![Vec3::ZERO],
            vec![Vec3::ZERO],
            vec![[1000., 0., 1e-3, -1.]],
        );
        let m = Markers {
            position: &mut pos,
            velocity: &mut vel,
            rho_pres_mu: &mut rpm,
        };
        let list = vec![0u32; MAX_ENTRIES + 1];
        let pres = [Prescribed::default()];
        assert_eq!(
            check(&m, &pres, &[0, MAX_ENTRIES as u32], &list[..MAX_ENTRIES]),
            Ok(())
        );
        assert_eq!(
            check(&m, &pres, &[0, MAX_ENTRIES as u32 + 1], &list),
            Err(Error::TooLarge)
        );
    }

    /// The default 1000 iterations fit [MAX_WORK] at [MAX_ENTRIES] entries; 1001 do not, and the
    /// refused step leaves the markers unchanged.
    #[test]
    fn the_work_of_one_step_is_limited() {
        assert!(MAX_ENTRIES as u64 * 1000 <= MAX_WORK);
        assert!(MAX_ENTRIES as u64 * 1001 > MAX_WORK);
        let entries = MAX_ENTRIES;
        let (mut pos, mut vel, mut rpm) = (
            vec![Vec3::ZERO],
            vec![Vec3::ZERO],
            vec![[1000., 0., 1e-3, -1.]],
        );
        let list = vec![0u32; entries];
        let mut p = params();
        p.max_iter = 1001;
        let r = force(
            &p,
            &mut Markers {
                position: &mut pos,
                velocity: &mut vel,
                rho_pres_mu: &mut rpm,
            },
            &[Prescribed::default()],
            &[0, entries as u32],
            &list,
            1e-3,
            false,
        );
        assert_eq!(r, Err(Error::TooLarge));
        assert_eq!(
            (pos[0], vel[0], rpm[0]),
            (Vec3::ZERO, Vec3::ZERO, [1000., 0., 1e-3, -1.])
        );
    }
}
