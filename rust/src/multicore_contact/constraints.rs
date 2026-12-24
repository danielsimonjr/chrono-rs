// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The rigid contact rows of Chrono::Multicore on the contacts of
//! [`crate::collision::system`]: `ChConstraintRigidRigid::Setup` and
//! `Build_D` with `Orthogonalize` of ChConstraintUtils, the bias and
//! compliance of `Build_b` and `Build_E` (through [`ContactBatch`]), and the
//! mass terms of `ChIterativeSolverMulticore`: `ComputeInvMassMatrix`,
//! `M_invD` of `ComputeD`, `R_full` of `RunTimeStep` and the velocity of
//! `ComputeImpulses`. Velocities pack six values per body: the linear
//! velocity in the world frame (m/s) and the angular velocity in the body
//! frame (rad/s).

use super::particles::ParticleRows;
use super::solver::{Csr, SchurProblem};
use super::{Contact, ContactBatch, Mode};
use crate::collision::system::RigidContact;
use crate::math::{Quat, Vec3};

/// Largest number of bodies of one build and of one system: the bodies
/// of the SMC contact history ([`super::smc::MAX_SMC_BODIES`]), so that
/// `SystemNsc` and `SystemSmc` take the same number.
pub const MAX_BODIES: usize = super::smc::MAX_SMC_BODIES;
/// Largest number of bilateral rows of one build.
pub const MAX_BILATERALS: usize = 16_384;

/// One rigid body as the multicore data manager holds it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    /// Center of mass at the start of the step, m.
    pub position: Vec3,
    /// Orientation at the start of the step (unit quaternion).
    pub rotation: Quat,
    /// `active_rigid`: a fixed or sleeping body has zero inverse mass.
    pub active: bool,
    /// 1 / mass, 1/kg.
    pub inverse_mass: f64,
    /// `ChBody::GetInvInertia` in the body frame, row by row, 1/(kg m²).
    pub inverse_inertia: [[f64; 3]; 3],
}

/// One bilateral row of `ChConstraintBilateral` (BODY_BODY): a scalar
/// constraint between two bodies as a link injects it into the system
/// descriptor (`ChConstraintTwoBodies`). `jacobian[k]` is `Cq_a` (k = 0)
/// or `Cq_b` (k = 1) of body `bodies[k]`: three columns for the linear
/// velocity in the world frame and three for the angular velocity in the
/// body frame. `rhs` is `GetRightHandSide` (m/s, from `ConstraintsBiLoad_C`
/// and `ConstraintsBiLoad_Ct`); E of the row is zero. The rows of shaft
/// items are [`ShaftRow`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BilateralRow {
    pub bodies: [usize; 2],
    pub jacobian: [[f64; 6]; 2],
    pub rhs: f64,
}

/// One bilateral row of a shaft item, by its `BilateralType`
/// (ChMulticoreDefines.h:72-77): the shaft indices with their one-column
/// `Cq`, and the body with its six columns (linear velocity in the world
/// frame, angular velocity in the body frame). The right-hand side and E
/// are zero (see [`super::shafts`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShaftRow {
    /// SHAFT_SHAFT (`ChConstraintTwoGeneric` on two shafts).
    ShaftShaft { shafts: [usize; 2], cq: [f64; 2] },
    /// SHAFT_BODY (`ChConstraintTwoGeneric`, shaft a and body b).
    ShaftBody {
        shaft: usize,
        body: usize,
        cq_shaft: f64,
        cq_body: [f64; 6],
    },
    /// SHAFT_SHAFT_SHAFT (`ChConstraintThreeGeneric` on three shafts).
    ShaftShaftShaft { shafts: [usize; 3], cq: [f64; 3] },
    /// SHAFT_SHAFT_BODY (`ChConstraintThreeGeneric`, shafts a and b, body c).
    ShaftShaftBody {
        shafts: [usize; 2],
        body: usize,
        cq: [f64; 2],
        cq_body: [f64; 6],
    },
}

impl ShaftRow {
    /// The entries of the row of `ChConstraintBilateral::Build_D`: the six
    /// columns of the body (from `6 body`), then the shaft columns (from
    /// `shaft_base + shaft`) by ascending shaft index. `None` for a shaft
    /// twice, a shaft or body out of range or a non-finite value.
    pub fn entries(
        &self,
        bodies: usize,
        shafts: usize,
        shaft_base: usize,
    ) -> Option<Vec<(usize, f64)>> {
        let mut out = Vec::with_capacity(8);
        let mut body = |b: usize, cq: &[f64; 6]| -> Option<()> {
            if b >= bodies {
                return None;
            }
            out.extend(cq.iter().enumerate().map(|(k, &v)| (6 * b + k, v)));
            Some(())
        };
        let mut list: Vec<(usize, f64)> = match self {
            Self::ShaftShaft { shafts, cq } => vec![(shafts[0], cq[0]), (shafts[1], cq[1])],
            Self::ShaftBody {
                shaft,
                body: b,
                cq_shaft,
                cq_body,
            } => {
                body(*b, cq_body)?;
                vec![(*shaft, *cq_shaft)]
            }
            Self::ShaftShaftShaft { shafts, cq } => (0..3).map(|k| (shafts[k], cq[k])).collect(),
            Self::ShaftShaftBody {
                shafts,
                body: b,
                cq,
                cq_body,
            } => {
                body(*b, cq_body)?;
                vec![(shafts[0], cq[0]), (shafts[1], cq[1])]
            }
        };
        list.sort_by_key(|e| e.0);
        if list.windows(2).any(|w| w[0].0 == w[1].0) || list.iter().any(|e| e.0 >= shafts) {
            return None;
        }
        out.extend(list.iter().map(|&(s, v)| (shaft_base + s, v)));
        out.iter().all(|e| e.1.is_finite()).then_some(out)
    }
}

/// The velocity columns between the bodies and the particles and the shaft
/// rows that act on them: `inverse_inertia` gives one column per shaft
/// (the diagonal of `M^-1`), then `motors` columns of unit inverse mass
/// (ChIterativeSolverMulticore.cpp:108-112).
#[derive(Clone, Copy, Debug, Default)]
pub struct ShaftColumns<'a> {
    pub inverse_inertia: &'a [f64],
    pub motors: usize,
    pub rows: &'a [ShaftRow],
}

impl ShaftColumns<'_> {
    /// Number of columns.
    pub fn len(&self) -> usize {
        self.inverse_inertia.len() + self.motors
    }

    /// True without columns.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// Contact rows, Schur problem and right-hand side of one step.
#[derive(Clone, Debug)]
pub struct RigidRigid {
    problem: SchurProblem,
    bias: Vec<f64>,
    // Rows of M^-1 in storage order.
    m_inv: Vec<Vec<(usize, f64)>>,
    // Rows of the contacts (`num_unilaterals`).
    unilaterals: usize,
    // Velocity columns of the bodies.
    rigid_dof: usize,
    // First particle column: after the shaft and motor columns.
    particle_base: usize,
}

/// The particles of a 3-DOF container in one build: their number, the
/// particle mass (kg) and the rows of the container, whose entries the
/// build frees once D^T holds them.
#[derive(Clone, Debug)]
pub struct NodeInput {
    pub particles: usize,
    pub mass: f64,
    pub rows: ParticleRows,
}

// Cross and Rotate of multicore_math (real3.h, real4.cpp) round as
// Vec3::cross and Quat::rotate do.
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    a.cross(b)
}

fn rotate(v: Vec3, q: Quat) -> Vec3 {
    q.rotate(v)
}

/// `Orthogonalize` of ChConstraintUtils: the two tangents (V, W) of the
/// unit normal U, with W = U × Y / |U × Y| (U × X near the Y axis) and
/// V = W × U.
pub fn orthogonalize(u: Vec3) -> (Vec3, Vec3) {
    let length = |v: Vec3| (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    let mut w = cross(u, Vec3::new(0., 1., 0.));
    let mut len = length(w);
    if len < 0.0001 {
        w = cross(u, Vec3::new(1., 0., 0.));
        len = length(w);
    }
    let w = Vec3::new(w.x / len, w.y / len, w.z / len);
    (cross(w, u), w)
}

fn neg(v: Vec3) -> Vec3 {
    Vec3::new(-v.x, -v.y, -v.z)
}

impl RigidRigid {
    /// Build the rows of `contacts` for `bodies` in the `mode` layout.
    /// `materials` gives the composite friction, cohesion and compliance of
    /// each contact (its depth is ignored: the contact's own is used).
    /// `dt` is the step, `alpha` and `recovery_speed` as in
    /// [`ContactBatch::new`], `full_inertia` is `use_full_inertia_tensor`.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        mode: Mode,
        contacts: &[RigidContact],
        materials: &[Contact],
        bodies: &[Body],
        dt: f64,
        alpha: f64,
        recovery_speed: f64,
        full_inertia: bool,
    ) -> Option<Self> {
        Self::with_bilaterals(
            mode,
            contacts,
            materials,
            &[],
            bodies,
            dt,
            alpha,
            recovery_speed,
            full_inertia,
        )
    }

    /// [`Self::new`] with the rows of `ChConstraintBilateral::Build_D`,
    /// `Build_b` and `Build_E` after the contact rows (`num_unilaterals`
    /// onward): the columns of the body with the lower index first. `None`
    /// for more than [`MAX_BILATERALS`] rows, a body index out of range, a
    /// row on one body or a non-finite value.
    #[allow(clippy::too_many_arguments)]
    pub fn with_bilaterals(
        mode: Mode,
        contacts: &[RigidContact],
        materials: &[Contact],
        bilaterals: &[BilateralRow],
        bodies: &[Body],
        dt: f64,
        alpha: f64,
        recovery_speed: f64,
        full_inertia: bool,
    ) -> Option<Self> {
        Self::with_nodes(
            mode,
            contacts,
            materials,
            bilaterals,
            None,
            bodies,
            dt,
            alpha,
            recovery_speed,
            full_inertia,
        )
    }

    /// [`Self::with_bilaterals`] with the particles of a 3-DOF container:
    /// three velocity columns per particle after those of the bodies, with
    /// the inverse mass `1 / mass` of `ComputeInvMass`, and the rows of the
    /// container after the bilateral rows. `None` also for a row column
    /// out of range, a mass whose inverse is not finite or more than
    /// [`super::particles::MAX_ROW_ENTRIES`] entries in all rows.
    #[allow(clippy::too_many_arguments)]
    pub fn with_nodes(
        mode: Mode,
        contacts: &[RigidContact],
        materials: &[Contact],
        bilaterals: &[BilateralRow],
        nodes: Option<NodeInput>,
        bodies: &[Body],
        dt: f64,
        alpha: f64,
        recovery_speed: f64,
        full_inertia: bool,
    ) -> Option<Self> {
        Self::with_columns(
            mode,
            contacts,
            materials,
            bilaterals,
            ShaftColumns::default(),
            nodes,
            bodies,
            dt,
            alpha,
            recovery_speed,
            full_inertia,
        )
    }

    /// [`Self::with_nodes`] with the shaft and motor columns of `shafts`
    /// after the body columns and the shaft rows after the bilateral rows
    /// (`UpdateOtherPhysics` after `UpdateLinks`). The particle columns
    /// then start at `6 nb + shafts.len()` (`body_offset` of
    /// ChParticleContainer.cpp:188 and ChFluidContainer.cpp:191), where the
    /// rows of `nodes` must address them. `None` also for an inverse
    /// inertia that is not finite and nonnegative or a shaft row that
    /// [`ShaftRow::entries`] refuses.
    #[allow(clippy::too_many_arguments)]
    pub fn with_columns(
        mode: Mode,
        contacts: &[RigidContact],
        materials: &[Contact],
        bilaterals: &[BilateralRow],
        shafts: ShaftColumns,
        nodes: Option<NodeInput>,
        bodies: &[Body],
        dt: f64,
        alpha: f64,
        recovery_speed: f64,
        full_inertia: bool,
    ) -> Option<Self> {
        let nb = bodies.len();
        let nc = contacts.len();
        if nb > MAX_BODIES
            || materials.len() != nc
            || nc > super::solver::MAX_CONTACTS
            || bilaterals.len().checked_add(shafts.rows.len())? > MAX_BILATERALS
            || shafts.inverse_inertia.len() > super::shafts::MAX_SHAFTS
            || shafts.motors > super::shafts::MAX_MOTORS
            || shafts
                .inverse_inertia
                .iter()
                .any(|v| !(v.is_finite() && *v >= 0.))
        {
            return None;
        }
        let np = nodes.as_ref().map_or(0, |n| n.particles);
        let rigid_dof = 6 * nb;
        let shaft_base = rigid_dof;
        let particle_base = rigid_dof + shafts.len();
        let dof = particle_base + 3 * np;
        let shaft_entries: Vec<Vec<(usize, f64)>> = shafts
            .rows
            .iter()
            .map(|r| r.entries(nb, shafts.inverse_inertia.len(), shaft_base))
            .collect::<Option<_>>()?;
        if let Some(n) = &nodes {
            let r = &n.rows;
            let rows = r.block.rows();
            if np > super::particles::MAX_PARTICLES
                || !(n.mass.is_finite() && n.mass > 0. && (1.0 / n.mass).is_finite())
                || r.rows.len() != rows
                || r.bias.len() != rows
                || r.compliance.len() != rows
                || r.rows
                    .iter()
                    .flatten()
                    .any(|e| e.0 >= dof || !e.1.is_finite())
            {
                return None;
            }
        }
        for r in bilaterals {
            let [a, b] = r.bodies;
            if a >= nb
                || b >= nb
                || a == b
                || !r.rhs.is_finite()
                || r.jacobian.iter().flatten().any(|v| !v.is_finite())
            {
                return None;
            }
        }
        for b in bodies {
            let q = b.rotation;
            let n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
            if !b.position.is_finite()
                || !(n.is_finite() && (n - 1.).abs() <= 1e-9)
                || !b.inverse_mass.is_finite()
                || b.inverse_inertia.iter().flatten().any(|v| !v.is_finite())
            {
                return None;
            }
        }
        for c in contacts {
            let (a, b) = c.bodies;
            if a >= nb
                || b >= nb
                || a == b
                || !c.normal.is_finite()
                || !c.point_a.is_finite()
                || !c.point_b.is_finite()
            {
                return None;
            }
        }
        let batch = ContactBatch::new(
            mode,
            contacts
                .iter()
                .zip(materials)
                .map(|(c, m)| Contact {
                    depth: c.depth,
                    ..*m
                })
                .collect(),
            dt,
            alpha,
            recovery_speed,
        )?;

        // Setup: contact points in the body frames, conjugate rotations.
        let conj = |q: Quat| Quat::new(q.w, -q.x, -q.y, -q.z);
        let width = mode.width();
        let unilaterals = width * nc;
        let links = bilaterals.len() + shaft_entries.len();
        let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); unilaterals + links];
        for (i, c) in contacts.iter().enumerate() {
            let (a, b) = c.bodies;
            let (qa, qb) = (conj(bodies[a].rotation), conj(bodies[b].rotation));
            let sa = rotate(c.point_a - bodies[a].position, qa);
            let sb = rotate(c.point_b - bodies[b].position, qb);
            let u = c.normal;
            let (v, w) = orthogonalize(u);
            let mut set = |row: usize, body: usize, offset: usize, values: &[Vec3]| {
                for (k, x) in values.iter().enumerate() {
                    let col = 6 * body + offset + 3 * k;
                    rows[row].extend([(col, x.x), (col + 1, x.y), (col + 2, x.z)]);
                }
            };
            let (ua, ub) = (rotate(u, qa), rotate(u, qb));
            set(i, a, 0, &[neg(u), cross(ua, sa)]);
            set(i, b, 0, &[u, neg(cross(ub, sb))]);
            if mode != Mode::Normal {
                let (va, wa, vb, wb) = (rotate(v, qa), rotate(w, qa), rotate(v, qb), rotate(w, qb));
                let t = nc + 2 * i;
                set(t, a, 0, &[neg(v), cross(va, sa)]);
                set(t + 1, a, 0, &[neg(w), cross(wa, sa)]);
                set(t, b, 0, &[v, neg(cross(vb, sb))]);
                set(t + 1, b, 0, &[w, neg(cross(wb, sb))]);
                if mode == Mode::Spinning {
                    let s = 3 * nc + 3 * i;
                    set(s, a, 3, &[neg(ua)]);
                    set(s + 1, a, 3, &[neg(va)]);
                    set(s + 2, a, 3, &[neg(wa)]);
                    set(s, b, 3, &[ub]);
                    set(s + 1, b, 3, &[vb]);
                    set(s + 2, b, 3, &[wb]);
                }
            }
        }
        for row in &mut rows {
            row.sort_by_key(|e| e.0);
        }
        // Build_D of BODY_BODY rows: the six columns of the lower body
        // index, then the six of the higher.
        for (i, r) in bilaterals.iter().enumerate() {
            let [a, b] = r.bodies;
            let (lo, hi) = if a <= b { (0, 1) } else { (1, 0) };
            let row = &mut rows[unilaterals + i];
            for k in [lo, hi] {
                let col = 6 * r.bodies[k];
                row.extend(r.jacobian[k].iter().enumerate().map(|(c, &v)| (col + c, v)));
            }
        }
        let first = unilaterals + bilaterals.len();
        rows[first..first + shaft_entries.len()].clone_from_slice(&shaft_entries);
        let mut nodes = nodes;
        let container = nodes
            .as_mut()
            .map_or(Vec::new(), |n| std::mem::take(&mut n.rows.rows));
        // The container and the other rows of the step share one limit.
        if !container.is_empty() {
            let entries: usize = rows.iter().chain(&container).map(Vec::len).sum();
            if entries > super::particles::MAX_ROW_ENTRIES {
                return None;
            }
        }
        let d_t = Csr::from_rows(dof, rows.iter().chain(&container).map(Vec::as_slice))?;
        drop((rows, container));

        // ComputeInvMassMatrix: zero values (kept as entries) when inactive.
        let mut m_inv = Vec::with_capacity(6 * nb);
        for (k, b) in bodies.iter().enumerate() {
            let m = if b.active { b.inverse_mass } else { 0. };
            let j = if b.active {
                b.inverse_inertia
            } else {
                [[0.; 3]; 3]
            };
            for a in 0..3 {
                m_inv.push(vec![(6 * k + a, m)]);
            }
            for (r, row) in j.iter().enumerate() {
                if full_inertia {
                    m_inv.push((0..3).map(|c| (6 * k + 3 + c, row[c])).collect());
                } else {
                    m_inv.push(vec![(6 * k + 3 + r, row[r])]);
                }
            }
        }

        for (i, &inv) in shafts.inverse_inertia.iter().enumerate() {
            m_inv.push(vec![(shaft_base + i, inv)]);
        }
        let motors = shaft_base + shafts.inverse_inertia.len();
        m_inv.extend((motors..particle_base).map(|k| vec![(k, 1.0)]));
        if let Some(n) = &nodes {
            let inv = 1.0 / n.mass;
            m_inv.extend((particle_base..dof).map(|k| vec![(k, inv)]));
        }

        let m_inv_d = d_t.m_inv_d(&m_inv, full_inertia)?;
        let friction: Vec<[f64; 4]> = materials
            .iter()
            .map(|m| [m.friction[0], m.friction[1], m.friction[2], m.cohesion])
            .collect();
        let mut e = batch.diagonal().to_vec();
        e.resize(unilaterals + links, 0.);
        let mut bias = batch.bias().to_vec();
        bias.extend(bilaterals.iter().map(|r| r.rhs));
        // Build_b: GetRightHandSide of a shaft row, 0 + (1/h) 0.
        bias.resize(unilaterals + links, 0.);
        if let Some(n) = &nodes {
            e.extend_from_slice(&n.rows.compliance);
            bias.extend_from_slice(&n.rows.bias);
        }
        let block = nodes.map(|n| n.rows.block).unwrap_or_default();
        let problem = SchurProblem::from_csr(mode, &friction, links, block, d_t, m_inv_d, e)?;
        Some(Self {
            problem,
            bias,
            m_inv,
            unilaterals,
            rigid_dof,
            particle_base,
        })
    }

    /// The Schur problem of these rows.
    pub fn problem(&self) -> &SchurProblem {
        &self.problem
    }

    /// `b` of `Build_b` (the bias of the normal rows, zero for the other
    /// contact rows, the right-hand side of the bilateral rows).
    pub fn bias(&self) -> &[f64] {
        &self.bias
    }

    /// Entries of D^T in storage order.
    pub fn d_t(&self) -> Vec<(usize, usize, f64)> {
        self.problem.d_t()
    }

    /// Entries of M^-1 D in storage order.
    pub fn m_inv_d(&self) -> Vec<(usize, usize, f64)> {
        self.problem.m_inv_d()
    }

    /// Entries of M^-1 as (row, column, value) in storage order.
    pub fn m_inv(&self) -> Vec<(usize, usize, f64)> {
        self.m_inv
            .iter()
            .enumerate()
            .flat_map(|(r, row)| row.iter().map(move |&(c, v)| (r, c, v)))
            .collect()
    }

    /// `M_invk = v + M^-1 hf`: the free velocity from the velocity `v` and
    /// the impulse `hf` of the applied forces over the step (N·s, N·m·s).
    pub fn free_velocity(&self, v: &[f64], hf: &[f64]) -> Option<Vec<f64>> {
        if v.len() != self.m_inv.len() || hf.len() != v.len() {
            return None;
        }
        let out: Vec<f64> = self
            .m_inv
            .iter()
            .zip(v)
            .map(|(row, &vi)| {
                let mut sum = 0.;
                for &(k, m) in row {
                    sum += m * hf[k];
                }
                vi + sum
            })
            .collect();
        out.iter().all(|x| x.is_finite()).then_some(out)
    }

    /// `R_full = -b - D^T M_invk`.
    pub fn rhs(&self, m_invk: &[f64]) -> Option<Vec<f64>> {
        self.problem.rhs(&self.bias, m_invk)
    }

    /// `ChSystemMulticoreNSC::CalculateContactForces`: `Fc = D γ / h`, six
    /// values per body: the contact force in the world frame (N) and the
    /// contact torque in the body frame (N·m), as `GetBodyContactForce` and
    /// `GetBodyContactTorque` read them. Only the contact rows count
    /// (`D_u γ_u`): the impulses of bilateral rows are not contact forces.
    pub fn contact_forces(&self, gamma: &[f64], step: f64) -> Option<Vec<f64>> {
        if gamma.len() != self.problem.size() || !(step.is_finite() && step > 0.) {
            return None;
        }
        let mut sums = self.problem.transposed_product(0..self.unilaterals, gamma);
        sums.truncate(self.rigid_dof);
        let out: Vec<f64> = sums.iter().map(|f| f / step).collect();
        out.iter().all(|v| v.is_finite()).then_some(out)
    }

    // The rows that Dx and D_Tx cover: the normal and sliding rows of the
    // contacts, as far as the layout has them.
    fn dx_rows(&self) -> usize {
        let nc = self.problem.contact_count();
        self.unilaterals.min(3 * nc)
    }

    /// `ChConstraintRigidRigid::Dx`: `D x` over the normal and sliding rows
    /// of the contacts, six values per body (N·s in the world frame, N·m·s
    /// in the body frame for impulses `x`). The compiled function forms the
    /// products contact by contact without a matrix, so the last bits can
    /// differ, and it reads the sliding impulses in a NORMAL layout too,
    /// where `x` holds none; here those rows are left out. `None` when `x`
    /// has fewer values than these rows.
    pub fn dx(&self, x: &[f64]) -> Option<Vec<f64>> {
        let rows = self.dx_rows();
        let mut out = (x.len() >= rows).then(|| self.problem.transposed_product(0..rows, x))?;
        out.truncate(self.rigid_dof);
        Some(out)
    }

    /// `ChConstraintRigidRigid::D_Tx`: `D^T v` over the rows of
    /// [`Self::dx`] for the velocities `v` of the bodies (six per body):
    /// the relative velocity at every contact, its normal part first, then
    /// two sliding parts per contact, m/s. `None` for fewer values than the
    /// body columns.
    pub fn d_tx(&self, v: &[f64]) -> Option<Vec<f64>> {
        (v.len() >= self.rigid_dof).then(|| self.problem.row_products(0..self.dx_rows(), v))
    }

    // Cq v + b of the bilateral rows at the velocities `v`.
    pub(super) fn bilateral_residuals(&self, v: &[f64]) -> Vec<f64> {
        let first = self.unilaterals;
        let rows = first..first + self.problem.bilaterals();
        self.problem
            .row_products(rows.clone(), v)
            .iter()
            .zip(&self.bias[rows])
            .map(|(cv, b)| cv + b)
            .collect()
    }

    /// `D.middleCols(rows) γ.segment(rows) / h` of the 3-DOF containers
    /// (`CalculateContactForces`, `GetFluidForce`, `GetPressureForce`):
    /// one value per velocity column, each the sum over the rows in
    /// ascending order (the row-major `D` of Eigen) divided by the step
    /// `step` (s); N for the linear columns, N·m in the body frame for the
    /// rotational ones. `None` for a size mismatch, rows past the problem,
    /// a step that is not finite and positive or a non-finite result.
    pub fn column_forces(
        &self,
        gamma: &[f64],
        step: f64,
        rows: std::ops::Range<usize>,
    ) -> Option<Vec<f64>> {
        if gamma.len() != self.problem.size()
            || rows.end > gamma.len()
            || rows.start > rows.end
            || !(step.is_finite() && step > 0.)
        {
            return None;
        }
        let sums = self.problem.transposed_product(rows, gamma);
        let out: Vec<f64> = sums.iter().map(|f| f / step).collect();
        out.iter().all(|v| v.is_finite()).then_some(out)
    }

    /// Number of velocity columns (rows of `M^-1`): six per body, one per
    /// shaft and motor, three per particle.
    pub fn m_inv_rows(&self) -> usize {
        self.m_inv.len()
    }

    /// Number of body columns, six per body.
    pub fn body_columns(&self) -> usize {
        self.rigid_dof
    }

    /// The first particle column: after the body, shaft and motor columns.
    pub fn particle_offset(&self) -> usize {
        self.particle_base
    }

    /// `ComputeImpulses`: `v = M_invk + M^-1 D γ`.
    pub fn velocity(&self, m_invk: &[f64], gamma: &[f64]) -> Option<Vec<f64>> {
        self.problem.velocity(m_invk, gamma)
    }
}
