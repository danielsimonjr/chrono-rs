//! The kernels of the implicit step of Chrono::FSI, one function for each device kernel of
//! SphGeneral.cu and SphForceISPH.cu. [super::force] composes the ones that the compiled step
//! launches. The others belong to branches that no setter of ChFsiFluidSystemSPH turns on: the
//! non-conservative form (`Conservative_Form` false: [Scene::correction_tensors],
//! [Scene::a_tensors], [Scene::l_tensors]), the non-Newtonian model
//! ([Scene::viscosity_correction]), the pressure constraint ([subtract]) and the pressure clamping
//! ([clamp_pressure]), or no caller launches them ([initialize_variables],
//! [Scene::update_density]).
//!
//! Two defects of the C++ do not come over. `calc_A_tensor` stores the 27 values of a marker at a
//! stride of 9 (`A_tensor[i_idx * 9 + i]`, SphGeneral.cu:123), while `calc_L_tensor` reads them at
//! a stride of 27 (SphGeneral.cu:158), so markers overwrite the tensors of each other in the order
//! of the device threads; here every marker keeps its own 27 values. `UpdateDensity` multiplies
//! each term `m_j v_ij . grad W_ij` of the density rate by the volume of marker j
//! (SphGeneral.cu:654), which gives kg/s in place of kg/(m³ s); [Scene::update_density] leaves the
//! factor out, and its `compiled_quirks` keeps it.
use super::{cube, Error, Params, EPSILON, MAX_ENTRIES};
use crate::{
    math::Vec3,
    sph::{cfd::inv6xdelta_mn, crm, grid::periodic_distance, length},
};
use std::ops::{Add, Div, Mul, Range, Sub};

/// `B[36]` of `calc_L_tensor` has a row for each of the components 11, 12, 13, 22, 23, 33.
const PAIRS: [(usize, usize); 6] = [(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)];

fn axes(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The sorted markers and their neighbor lists (`numNeighborsPerPart` after its scan and
/// `neighborList`, each list led by its own marker), as the device kernels read them.
#[derive(Clone, Copy, Debug)]
pub struct Scene<'a> {
    pub(super) p: &'a Params,
    pub(super) position: &'a [Vec3],
    pub(super) velocity: &'a [Vec3],
    /// Density (kg/m³), pressure (Pa), viscosity (Pa s) and marker code.
    pub(super) rho_pres_mu: &'a [[f64; 4]],
    pub(super) start: &'a [u32],
    pub(super) list: &'a [u32],
}

/// The operators that `Function_Gradient_Laplacian_Operator` fills for each list entry: `A_G`
/// (1/m) and `A_L` (1/m²).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Operators {
    pub gradient: Vec<Vec3>,
    pub laplacian: Vec<f64>,
}

/// `gradient_type` of `ChFsiParamsSPH`: the entries of the gradient of a pair in the conservative
/// form, without the kernel gradient. The C++ always takes the first.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum GradientType {
    /// 0: `V_j (p_j - p_i)`.
    #[default]
    Difference,
    /// 1: `V_j (p_j + p_i)`.
    Sum,
    /// 2: `m_j rho_i (p_j / rho_j² + p_i / rho_i²)`.
    DensitySymmetric,
    /// 3: `(V_j² + V_i²) / V_i (rho_i p_j + rho_j p_i) / (rho_i + rho_j)`.
    VolumeSymmetric,
}

/// `laplacian_type` of `ChFsiParamsSPH` for the conservative form. The C++ always takes the
/// first.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LaplacianType {
    /// 0: the difference of a pair without the part of the gradient of the marker.
    #[default]
    Gradient,
    /// 1: `2 m_j / rho_i`, the form of Morris.
    Mass,
    /// 2: `2 (V_j² + V_i²) / V_i`.
    Volume,
}

/// The branches of `Function_Gradient_Laplacian_Operator`.
#[derive(Clone, Copy, Debug)]
pub enum OperatorForm<'a> {
    /// `Conservative_Form`, which the C++ always sets.
    Conservative {
        gradient: GradientType,
        laplacian: LaplacianType,
    },
    /// The operators with the correction tensors `G` and `L` of each marker, of
    /// [Scene::correction_tensors] and [Scene::l_tensors].
    Corrected {
        g: &'a [[f64; 9]],
        l: &'a [[f64; 6]],
    },
}

impl Default for OperatorForm<'_> {
    fn default() -> Self {
        Self::Conservative {
            gradient: GradientType::default(),
            laplacian: LaplacianType::default(),
        }
    }
}

/// The Herschel-Bulkley law of the non-Newtonian model (`HB_k`, `HB_n`, `HB_tau0`, `mu_max`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HerschelBulkley {
    /// Consistency (Pa sⁿ), power and yield stress (Pa).
    pub k: f64,
    pub n: f64,
    pub tau0: f64,
    /// Largest viscosity (Pa s).
    pub mu_max: f64,
}

/// The result of `Viscosity_correction` for a marker: `rhoPresMu.z` (Pa s) and the first two
/// entries of `sr_tau_I_mu_i`, the strain rate (1/s) and the norm of the shear stress (Pa).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rheometry {
    pub viscosity: f64,
    pub strain_rate: f64,
    pub shear_stress: f64,
}

/// The result of `UpdateDensity` for a marker.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DensityUpdate {
    /// `rhoPresMu`: the density gains its rate times the step; a ghost or helper marker loses its
    /// density, pressure and viscosity.
    pub rho_pres_mu: [f64; 4],
    /// `vis_vel`: the Shepard mean of the neighbor velocities (m/s), None where the kernel leaves
    /// the array alone.
    pub mean_velocity: Option<Vec3>,
    /// `XSPH_Vel` (m/s).
    pub xsph: Vec3,
}

impl<'a> Scene<'a> {
    /// Checks the arrays and the lists: `start` holds one nondecreasing offset more than there are
    /// markers, each list starts with its own marker and names markers of the scene, the values
    /// are finite, and there are at most [MAX_ENTRIES] entries.
    pub fn new(
        p: &'a Params,
        position: &'a [Vec3],
        velocity: &'a [Vec3],
        rho_pres_mu: &'a [[f64; 4]],
        start: &'a [u32],
        list: &'a [u32],
    ) -> Result<Self, Error> {
        let n = position.len();
        if !p.valid()
            || n == 0
            || velocity.len() != n
            || rho_pres_mu.len() != n
            || start.len() != n + 1
        {
            return Err(Error::InvalidInput);
        }
        if list.len() > MAX_ENTRIES {
            return Err(Error::TooLarge);
        }
        let lists = start[0] == 0
            && start[n] as usize == list.len()
            && start.windows(2).enumerate().all(|(i, w)| {
                let (s, e) = (w[0] as usize, w[1] as usize);
                s < e
                    && e <= list.len()
                    && list[s] as usize == i
                    && list[s..e].iter().all(|&j| (j as usize) < n)
            });
        let finite = position.iter().chain(velocity).all(|v| v.is_finite())
            && rho_pres_mu.iter().flatten().all(|x| x.is_finite());
        if !lists || !finite {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            p,
            position,
            velocity,
            rho_pres_mu,
            start,
            list,
        })
    }

    pub(super) fn range(&self, i: usize) -> Range<usize> {
        self.start[i] as usize..self.start[i + 1] as usize
    }

    pub(super) fn distance(&self, i: usize, j: usize) -> Vec3 {
        let min = self.p.eps_min_dis * self.p.h;
        periodic_distance(self.position[i], self.position[j], self.p.periods, min).0
    }

    pub(super) fn w(&self, d: f64) -> f64 {
        self.p.kernel.value(d, self.p.h)
    }

    pub(super) fn grad(&self, r: Vec3) -> Vec3 {
        self.p.kernel.gradient(r, self.p.h)
    }

    // The mass of every marker in the operators: (h / d0_multiplier)³ rho0.
    fn mass(&self) -> f64 {
        cube(self.p.h / self.p.d0_multiplier) * self.p.rho0
    }

    fn code(&self, i: usize) -> f64 {
        self.rho_pres_mu[i][3]
    }

    // The neighbors within the support that are no ghost or helper markers: index and separation.
    fn support(&self, i: usize) -> impl Iterator<Item = (usize, Vec3)> + '_ {
        let radius = self.p.h_multiplier * self.p.h;
        self.list[self.range(i)].iter().filter_map(move |&j| {
            let j = j as usize;
            let r = self.distance(i, j);
            (!(length(r) > radius || self.code(j) <= -2.)).then_some((j, r))
        })
    }

    fn volumes_valid(&self, volume: &[f64]) -> bool {
        volume.len() == self.position.len() && volume.iter().all(|v| v.is_finite())
    }

    /// `calcRho_kernel`: the density `sum_j m_j W_ij` (kg/m³) and the volume `m_i` over it (m³,
    /// `sumWij_inv`) of each marker; None for a ghost marker (code -2), which keeps its values.
    pub fn density(&self) -> Vec<Option<(f64, f64)>> {
        (0..self.position.len())
            .map(|i| {
                if self.code(i) == -2. {
                    return None;
                }
                let mut sum = 0.;
                for (_, r) in self.support(i) {
                    sum += self.mass() * self.w(length(r));
                }
                Some((sum, self.mass() / sum))
            })
            .collect()
    }

    /// `Function_Gradient_Laplacian_Operator` in the form of the implicit step, for the marker
    /// volumes of [Self::density]. The entries of ghost and helper markers stay zero. None for
    /// volumes that do not match.
    pub fn operators(&self, volume: &[f64]) -> Option<Operators> {
        self.operators_of(OperatorForm::default(), volume)
    }

    /// `Function_Gradient_Laplacian_Operator` in the given form, otherwise as [Self::operators].
    /// The symmetric gradients read the densities of the scene, which `calcRho_kernel` has
    /// updated in the C++. None also for tensors that do not match.
    pub fn operators_of(&self, form: OperatorForm, volume: &[f64]) -> Option<Operators> {
        // A volume is infinite where a marker has no neighbor in its support, as compiled.
        let n = self.position.len();
        if volume.len() != n {
            return None;
        }
        if let OperatorForm::Corrected { g, l } = form {
            if g.len() != n || l.len() != n {
                return None;
            }
        }
        let mut op = Operators {
            gradient: vec![Vec3::ZERO; self.list.len()],
            laplacian: vec![0.; self.list.len()],
        };
        for i in (0..n).filter(|&i| self.code(i) > -2.) {
            let s = self.start[i] as usize;
            let (v_i, rho_i) = (volume[i], self.rho_pres_mu[i][0]);
            for c in self.range(i) {
                let j = self.list[c] as usize;
                let (v_j, rho_j) = (volume[j], self.rho_pres_mu[j][0]);
                let w = self.grad(self.distance(i, j));
                // The entry of the neighbor, and what the entry of the marker gains.
                let (entry, own) = match form {
                    OperatorForm::Conservative { gradient, .. } => match gradient {
                        GradientType::Difference => (w * v_j, -(w * v_j)),
                        GradientType::Sum => (w * v_j, w * v_j),
                        GradientType::DensitySymmetric => {
                            let common = w * (self.mass() * rho_i);
                            (
                                common * (1. / (rho_j * rho_j)),
                                common * (1. / (rho_i * rho_i)),
                            )
                        }
                        GradientType::VolumeSymmetric => {
                            let common = w * (1. / v_i * (v_j * v_j + v_i * v_i) / (rho_i + rho_j));
                            (common * rho_i, common * rho_j)
                        }
                    },
                    OperatorForm::Corrected { g, .. } => {
                        let g = &g[i];
                        let row = |k: usize| {
                            v_j * (w.x * g[3 * k] + w.y * g[3 * k + 1] + w.z * g[3 * k + 2])
                        };
                        let corrected = Vec3::new(row(0), row(1), row(2));
                        (corrected, -corrected)
                    }
                };
                op.gradient[c] = entry;
                let sum = op.gradient[s] + own;
                op.gradient[s] = sum;
            }
            for c in self.range(i) {
                let j = self.list[c] as usize;
                let rij = self.distance(i, j);
                let d = length(rij);
                if d < EPSILON {
                    continue;
                }
                let eij = rij / d;
                let h_ij = 0.5 * (self.p.h + self.p.h);
                let v_j = volume[j];
                let w = self.grad(rij);
                let den = d * d + h_ij * h_ij * self.p.eps_min_dis;
                let squares = v_j * v_j + v_i * v_i;
                // The pair term, and whether the gradient of the marker enters.
                let (term, gradient) = match form {
                    OperatorForm::Conservative { laplacian, .. } => match laplacian {
                        LaplacianType::Gradient => {
                            let common = 1.0 / v_j * squares * rij.dot(w);
                            (common / den, Some(common))
                        }
                        LaplacianType::Mass => (
                            2. / self.rho_pres_mu[i][0] * self.mass() * rij.dot(w) / den,
                            None,
                        ),
                        LaplacianType::Volume => (2. / v_i * squares * rij.dot(w) / den, None),
                    },
                    OperatorForm::Corrected { l, .. } => {
                        let l = &l[i];
                        let common = 1.0 / v_j
                            * squares
                            * (l[0] * eij.x * w.x
                                + l[1] * eij.x * w.y
                                + l[2] * eij.x * w.z
                                + l[1] * eij.y * w.x
                                + l[3] * eij.y * w.y
                                + l[4] * eij.y * w.z
                                + l[2] * eij.z * w.x
                                + l[4] * eij.z * w.y
                                + l[5] * eij.z * w.z);
                        (common / (d + h_ij * self.p.eps_min_dis), Some(common))
                    }
                };
                op.laplacian[c] -= term;
                op.laplacian[s] += term;
                if let Some(common) = gradient {
                    for k in self.range(i) {
                        op.laplacian[k] -= common * op.gradient[k].dot(eij);
                    }
                }
            }
        }
        Some(op)
    }

    /// `SphForceISPH::PreProcessor`: the density of every marker replaced by its kernel sum, with
    /// the operators for the new volumes. The correction tensors of the C++ feed no term of the
    /// conservative form, so they are left to [Self::correction_tensors].
    pub fn pre_process(&self) -> (Vec<[f64; 4]>, Operators) {
        let mut rpm = self.rho_pres_mu.to_vec();
        let mut volume = vec![1e-3; rpm.len()];
        for (i, d) in self.density().into_iter().enumerate() {
            if let Some((rho, v)) = d {
                rpm[i][0] = rho;
                volume[i] = v;
            }
        }
        let op = self.operators(&volume).unwrap_or_default();
        (rpm, op)
    }

    /// `A_f` of `Function_Gradient_Laplacian_Operator`: `V_j W_ij` for each list entry, zero for
    /// ghost and helper markers.
    pub fn function_operator(&self, volume: &[f64]) -> Option<Vec<f64>> {
        if !self.volumes_valid(volume) {
            return None;
        }
        let mut out = vec![0.; self.list.len()];
        for i in (0..self.position.len()).filter(|&i| self.code(i) > -2.) {
            for c in self.range(i) {
                let j = self.list[c] as usize;
                out[c] = volume[j] * self.w(length(self.distance(i, j)));
            }
        }
        Some(out)
    }

    /// `calcNormalizedRho_Gi_fillInMatrixIndices`: the gradient correction `G_i` (row-major), the
    /// inverse of `-sum_j V_j r_ij (grad W_ij)^T`, the identity where its determinant is below
    /// 1e-8, and the unit surface normal of each marker. None for a ghost marker (code -2). A
    /// helper marker (code -3) has no such guard, so its tensor may hold infinite values.
    #[allow(clippy::type_complexity)]
    pub fn correction_tensors(&self, volume: &[f64]) -> Option<Vec<Option<([f64; 9], Vec3)>>> {
        if !self.volumes_valid(volume) {
            return None;
        }
        // The marker code plus one, capped at one: 0 in the fluid, 1 on a boundary.
        let theta = |i: usize| (self.code(i) + 1.).min(1.);
        let tensors = |i: usize| {
            if self.code(i) == -2. {
                return None;
            }
            let mut normal = Vec3::ZERO;
            let mut m = [0.; 9];
            for (j, r) in self.support(i) {
                let g = self.grad(r);
                // `support` leaves out the helper neighbors, as the C++ does before its test for
                // a pair of helper markers, so only the second normal term is reached.
                if self.code(i) != -3. {
                    normal += g * (theta(j) - theta(i)) * volume[j];
                }
                for (a, ra) in axes(r).into_iter().enumerate() {
                    for (b, gb) in axes(g).into_iter().enumerate() {
                        m[3 * a + b] -= ra * gb * volume[j];
                    }
                }
            }
            if length(normal) > EPSILON {
                normal = normal / length(normal);
            }
            if self.code(i) == -3. {
                normal *= -1.;
            }
            let det = m[0] * m[4] * m[8] - m[0] * m[5] * m[7] - m[1] * m[3] * m[8]
                + m[1] * m[5] * m[6]
                + m[2] * m[3] * m[7]
                - m[2] * m[4] * m[6];
            let g = if det.abs() < EPSILON && self.code(i) != -3. {
                [1., 0., 0., 0., 1., 0., 0., 0., 1.]
            } else {
                [
                    (m[4] * m[8] - m[5] * m[7]) / det,
                    -(m[1] * m[8] - m[2] * m[7]) / det,
                    (m[1] * m[5] - m[2] * m[4]) / det,
                    -(m[3] * m[8] - m[5] * m[6]) / det,
                    (m[0] * m[8] - m[2] * m[6]) / det,
                    -(m[0] * m[5] - m[2] * m[3]) / det,
                    (m[3] * m[7] - m[4] * m[6]) / det,
                    -(m[0] * m[7] - m[1] * m[6]) / det,
                    (m[0] * m[4] - m[1] * m[3]) / det,
                ]
            };
            Some((g, normal))
        };
        Some((0..self.position.len()).map(tensors).collect())
    }

    /// `calc_A_tensor`: the 27 values `A_kmn = sum_j V_j r_m r_n (G grad W_ij)_k` (m) of each
    /// marker, with `k` the slowest index, for the volumes and the gradient corrections.
    pub fn a_tensors(&self, volume: &[f64], g: &[[f64; 9]]) -> Option<Vec<[f64; 27]>> {
        if !self.volumes_valid(volume) || g.len() != volume.len() {
            return None;
        }
        let tensor = |i: usize| {
            let mut a = [0.; 27];
            for (j, rij) in self.support(i) {
                let grad = self.grad(rij);
                let r = axes(rij);
                for k in 0..3 {
                    let row = &g[i][3 * k..3 * k + 3];
                    let part = (row[0] * grad.x + row[1] * grad.y + row[2] * grad.z) * volume[j];
                    for m in 0..3 {
                        for n in 0..3 {
                            a[9 * k + 3 * m + n] += r[m] * r[n] * part;
                        }
                    }
                }
            }
            a
        };
        Some((0..self.position.len()).map(tensor).collect())
    }

    /// `calc_L_tensor`: the Laplacian correction `(L11, L12, L13, L22, L23, L33)` of each fluid
    /// particle from its `A` tensor ([Self::a_tensors]), the solution of `B L = -(1, 0, 0, 1, 0,
    /// 1)` by [inv6xdelta_mn]. None for the other markers and where the system has no solution.
    pub fn l_tensors(&self, volume: &[f64], a: &[[f64; 27]]) -> Option<Vec<Option<[f64; 6]>>> {
        if !self.volumes_valid(volume) || a.len() != volume.len() {
            return None;
        }
        let tensor = |i: usize| {
            if self.code(i) != -1. {
                return None;
            }
            let a = &a[i];
            let mut b = [[0.; 6]; 6];
            for (j, rij) in self.support(i) {
                let e = rij / length(rij);
                let g = self.grad(rij);
                let r = axes(rij);
                let ea = axes(e);
                let terms = [
                    e.x * g.x,
                    e.x * g.y + e.y * g.x,
                    e.x * g.z + e.z * g.x,
                    e.y * g.y,
                    e.y * g.z + e.z * g.y,
                    e.z * g.z,
                ];
                for (row, (m, n)) in b.iter_mut().zip(PAIRS) {
                    let k = 3 * m + n;
                    let part =
                        (a[k] * e.x + a[9 + k] * e.y + a[18 + k] * e.z + r[m] * ea[n]) * volume[j];
                    for (x, t) in row.iter_mut().zip(terms) {
                        *x += part * t;
                    }
                }
            }
            inv6xdelta_mn(b)
        };
        Some((0..self.position.len()).map(tensor).collect())
    }

    /// `Viscosity_correction`: the strain rate of each fluid particle, zero for the other markers,
    /// and with `law` (`non_newtonian`) the effective viscosity: `mu_max` below the strain rate
    /// `tau0 / mu_max`, the Herschel-Bulkley viscosity capped at `mu_max` above it. Without a law
    /// the viscosity stays. The velocity of a boundary neighbor counts as zero. `tau` holds the
    /// diagonal and off-diagonal shear stress of each marker (Pa).
    pub fn viscosity_correction(
        &self,
        tau: &[(Vec3, Vec3)],
        law: Option<&HerschelBulkley>,
    ) -> Option<Vec<Rheometry>> {
        let valid = law.is_none_or(|l| {
            [l.k, l.n, l.tau0, l.mu_max].iter().all(|x| x.is_finite()) && l.mu_max > 0.
        });
        if !valid
            || tau.len() != self.position.len()
            || !tau.iter().all(|t| t.0.is_finite() && t.1.is_finite())
        {
            return None;
        }
        let correct = |i: usize| {
            let (mut gx, mut gy, mut gz) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
            if self.code(i) == -1. {
                for &j in &self.list[self.range(i)] {
                    let j = j as usize;
                    let c =
                        self.grad(self.distance(i, j)) * (-self.mass() / self.rho_pres_mu[j][0]);
                    let v = if self.code(j) == -1. {
                        self.velocity[j]
                    } else {
                        Vec3::ZERO
                    };
                    let dv = self.velocity[i] - v;
                    gx += c * dv.x;
                    gy += c * dv.y;
                    gz += c * dv.z;
                }
            }
            let sr = crm::strain_rate(gx, gy, gz);
            let viscosity = match law {
                None => self.rho_pres_mu[i][2],
                Some(l) if sr < l.tau0 / l.mu_max => l.mu_max,
                Some(l) => crm::herschel_bulkley_mu_eff(sr, l.k, l.n, l.tau0, l.mu_max),
            };
            Rheometry {
                viscosity,
                strain_rate: sr,
                shear_stress: crm::sym_tensor_norm(tau[i].0, tau[i].1),
            }
        };
        Some((0..self.position.len()).map(correct).collect())
    }

    /// `UpdateDensity`: the density of each marker after `dt` (s) of the continuity equation, `rho
    /// += dt sum_j m_j v_ij . grad W_ij`, with the Shepard mean of the neighbor velocities and the
    /// XSPH velocity. Pairs of boundary markers do not count. `compiled_quirks` multiplies each
    /// term by the volume of marker j, as compiled (see the module documentation).
    pub fn update_density(
        &self,
        volume: &[f64],
        dt: f64,
        compiled_quirks: bool,
    ) -> Option<Vec<DensityUpdate>> {
        if !self.volumes_valid(volume) || !dt.is_finite() {
            return None;
        }
        let update = |i: usize| {
            let mut rpm = self.rho_pres_mu[i];
            if rpm[3] <= -2. {
                return DensityUpdate {
                    rho_pres_mu: [0., 0., 0., rpm[3]],
                    ..Default::default()
                };
            }
            let v_i = self.velocity[i];
            let (mut rate, mut sum_w) = (0., 0.);
            let (mut mean, mut mean_w) = (Vec3::ZERO, 0.);
            let mut xsph = Vec3::ZERO;
            for (j, r) in self.support(i) {
                if self.code(i) >= 0. && self.code(j) >= 0. {
                    continue;
                }
                let (v_j, rho_j) = (self.velocity[j], self.rho_pres_mu[j][0]);
                let term = self.mass() * (v_i - v_j).dot(self.grad(r));
                rate += if compiled_quirks {
                    term * volume[j]
                } else {
                    term
                };
                let w = self.w(length(r));
                sum_w += w;
                mean += v_j * w * self.mass() / rho_j;
                mean_w += w * self.mass() / rho_j;
                if self.code(j) == -1. {
                    let rho_bar = 0.5 * (rpm[0] + rho_j);
                    xsph += (v_j - v_i) * w * self.mass() / rho_bar;
                }
            }
            rpm[0] += rate * dt;
            DensityUpdate {
                rho_pres_mu: rpm,
                mean_velocity: (f64::abs(sum_w) > EPSILON).then(|| mean / mean_w),
                xsph,
            }
        };
        Some((0..self.position.len()).map(update).collect())
    }
}

/// `Jacobi_SOR_Iter`: one Jacobi sweep `new_i = (b_i - sum_j A_ij old_j) / A_ii` of the matrix
/// with the values `a` on the neighbor lists (the diagonal first), for velocities or for
/// pressures. False, with `new` unchanged, for arrays that do not match.
pub fn jacobi_sor_iter<T>(
    a: &[f64],
    b: &[T],
    start: &[u32],
    list: &[u32],
    old: &[T],
    new: &mut [T],
) -> bool
where
    T: Copy
        + Default
        + Add<Output = T>
        + Sub<Output = T>
        + Mul<f64, Output = T>
        + Div<f64, Output = T>,
{
    let n = b.len();
    if a.len() != list.len()
        || start.len() != n + 1
        || old.len() != n
        || new.len() != n
        || start[n] as usize != list.len()
        || start.windows(2).any(|w| w[0] >= w[1])
        || list.iter().any(|&j| j as usize >= n)
    {
        return false;
    }
    for (i, x) in new.iter_mut().enumerate() {
        let (s, e) = (start[i] as usize, start[i + 1] as usize);
        let mut sum = T::default();
        for c in s + 1..e {
            sum = sum + old[list[c] as usize] * a[c];
        }
        *x = (b[i] - sum) / a[s];
    }
    true
}

/// `Update_AND_Calc_Res`: the relaxed iterate `(1 - omega) old + omega new` in both arrays
/// (`omega` is `PPE_relaxation`), and the largest change `size(old - new)` of the sweep, the
/// maximum of `Residuals`. None, unchanged, for arrays of different lengths.
pub fn update_and_calc_res<T>(
    old: &mut [T],
    new: &mut [T],
    omega: f64,
    size: impl Fn(T) -> f64,
) -> Option<f64>
where
    T: Copy + Add<Output = T> + Sub<Output = T> + Mul<f64, Output = T>,
{
    if old.len() != new.len() || !omega.is_finite() {
        return None;
    }
    let mut largest = f64::NEG_INFINITY;
    for (o, x) in old.iter_mut().zip(new.iter_mut()) {
        *x = *o * (1. - omega) + *x * omega;
        largest = largest.max(size(*o - *x));
        *o = *x;
    }
    Some(largest)
}

/// `Initialize_Variables`: the pressure of every marker that is no ghost or helper goes to
/// `pressure`, and the velocity of a boundary marker becomes its predicted velocity. False,
/// unchanged, for arrays that do not match.
pub fn initialize_variables(
    rho_pres_mu: &[[f64; 4]],
    predicted: &[Vec3],
    pressure: &mut [f64],
    velocity: &mut [Vec3],
) -> bool {
    let n = rho_pres_mu.len();
    if predicted.len() != n || pressure.len() != n || velocity.len() != n {
        return false;
    }
    for (i, r) in rho_pres_mu.iter().enumerate() {
        if r[3] > -2. {
            pressure[i] = r[1];
        }
        if r[3] > -1. {
            velocity[i] = predicted[i];
        }
    }
    true
}

/// `my_Functor`: subtract `mean` from every value. With the mean of the right-hand side this
/// removes the null space of the pressure system (`Pressure_Constraint`).
pub fn subtract(values: &mut [f64], mean: f64) {
    values.iter_mut().for_each(|x| *x -= mean);
}

/// `ClampPressure`: the least pressure of the fluid particles (the reduction by `real_min` from
/// 1e9 Pa) is subtracted from the pressure of every marker (`my_Functor_real4y`). Returns it.
pub fn clamp_pressure(rho_pres_mu: &mut [[f64; 4]]) -> f64 {
    let fluid = rho_pres_mu.iter().filter(|r| r[3] == -1.);
    let least = fluid.fold(1e9, |a, r| if a < r[1] { a } else { r[1] });
    rho_pres_mu.iter_mut().for_each(|r| r[1] -= least);
    least
}

/// `Ave_density_Err`: the sum (`real_sum`) of `|rho - rho0|` over the fluid particles, over
/// `num_fluid rho0`. None without fluid markers or without a positive reference density.
pub fn density_error(rho_pres_mu: &[[f64; 4]], num_fluid: usize, rho0: f64) -> Option<f64> {
    let fluid = rho_pres_mu.iter().filter(|r| r[3] == -1.);
    let sum: f64 = fluid.map(|r| (r[0] - rho0).abs()).sum();
    (num_fluid > 0 && rho0 > 0.).then(|| sum / (num_fluid as f64 * rho0))
}
