//! A reduced `ChCmsAssembly` stepped in a `ChSystem` with its boundary items: the reduced
//! descriptor of the assembly (`InjectVariables`, `InjectKRMMatrices`, `LoadKRMMatrices`,
//! `IntToDescriptor`, `IntLoadResidual_Mv`), advanced by `ChTimestepperEulerImplicitLinearized`
//! with a direct solver.
//!
//! The reduced matrices of the assembly hold the mass of the boundary items, and its reduced
//! forces their gravity (with the modal automatic gravity) and their inertial forces, so the
//! boundary items add nothing of their own. The boundary links are mates, whose rows join the system
//! of the step (`InjectConstraints`, `LoadConstraintJacobians`, `IntLoadConstraint_C` and `_Ct`).
//! SI units.
use super::items::ItemKind;
use super::{
    items::{CmsItems, CmsNode, ItemId},
    matrix::Mat,
    reduction::{CmsAssembly, CmsError},
};
use crate::joints::MateLink;
use crate::math::{Frame, Quat, Vec3};

/// Largest speed at which a step corrects the position error of a row (m/s, or 1/s for a rotation),
/// `ChSystem::max_penetration_recovery_speed`.
const RECOVERY_CLAMP: f64 = 0.6;

/// A boundary link with the place of its two bodies.
#[derive(Clone, Debug)]
struct BoundaryLink {
    mate: MateLink,
    ends: [End; 2],
}

/// A boundary item by its index among the free ones, or a fixed one.
#[derive(Clone, Copy, Debug)]
enum End {
    Free(usize),
    Fixed(Frame),
}

impl BoundaryLink {
    // Evaluate the rows in the state `x` of the assembly.
    fn update(&mut self, time: f64, x: &[f64]) -> Result<(), CmsError> {
        let frames = self.ends.map(|end| match end {
            End::Fixed(frame) => frame,
            End::Free(i) => {
                let x = &x[7 * i..7 * i + 7];
                let q = Quat::new(x[3], x[4], x[5], x[6]);
                Frame::new(Vec3::new(x[0], x[1], x[2]), q)
            }
        });
        self.mate.update(time, frames).ok_or(CmsError::InvalidInput)
    }
}

/// The reduced assembly in a system: its boundary items, the gravity, the loads on its internal
/// items and the time.
#[derive(Clone, Debug)]
pub struct CmsSystem {
    assembly: CmsAssembly,
    gravity: Vec3,
    applied: Vec<f64>,
    links: Vec<BoundaryLink>,
    time: f64,
}

/// The members that a step changes.
pub(crate) struct Snapshot {
    time: f64,
    assembly: super::reduction::Snapshot,
    links: Vec<BoundaryLink>,
}

impl CmsSystem {
    /// The reduced assembly of the items, with the gravity (m/s²). The free boundary nodes of the
    /// items, in their order, are the boundary items of the assembly. The velocities of the boundary
    /// nodes of the items are the initial velocities. Rejects active boundary links, which
    /// [Self::with_links] takes, and active boundary items of other kinds.
    pub fn new(assembly: CmsAssembly, items: &CmsItems, gravity: Vec3) -> Result<Self, CmsError> {
        Self::with_links(assembly, items, gravity, &[])
    }

    /// [Self::new] with the law of each active boundary link: a mate between the two nodes that the
    /// rows of the item `ItemId` name. Rejects an active boundary link without a law, a law without
    /// such a link or with another number of rows, a mate with a tangent stiffness, and one on
    /// nodes that are not boundary items.
    pub fn with_links(
        assembly: CmsAssembly,
        items: &CmsItems,
        gravity: Vec3,
        laws: &[(ItemId, MateLink)],
    ) -> Result<Self, CmsError> {
        let mut active = Vec::new();
        for id in items.links().into_iter().chain(items.other_items()) {
            let (item, internal) = items.item(id).ok_or(CmsError::InvalidInput)?;
            if !internal && item.is_active() && item.kind() != ItemKind::Mesh {
                if item.kind() != ItemKind::Link || item.rows().is_empty() {
                    return Err(CmsError::InvalidInput);
                }
                active.push((id, item));
            }
        }
        if active.len() != laws.len() {
            return Err(CmsError::InvalidInput);
        }
        let mut own: Vec<CmsNode> = Vec::new();
        let mut ends = std::collections::HashMap::new();
        for id in items.bodies().into_iter().chain(items.meshes()) {
            let (item, internal) = items.item(id).ok_or(CmsError::InvalidInput)?;
            if internal {
                continue;
            }
            for (k, node) in item.nodes().iter().enumerate() {
                let end = if node.fixed {
                    End::Fixed(Frame::new(node.position, node.rotation))
                } else {
                    own.push(*node);
                    End::Free(own.len() - 1)
                };
                ends.insert((id, k), end);
            }
        }
        let mut links = Vec::new();
        for (id, item) in active {
            let mut of_item = laws.iter().filter(|(link, _)| *link == id);
            let (_, mate) = of_item.next().ok_or(CmsError::InvalidInput)?;
            let nodes = item.rows()[0].nodes;
            let same = item
                .rows()
                .iter()
                .all(|r| r.nodes == nodes && !r.unilateral);
            if !same || mate.num_constraints() != item.rows().len() || mate.use_tangent_stiffness()
            {
                return Err(CmsError::InvalidInput);
            }
            let end = |i: usize| {
                let end = ends.get(&(nodes[i].item, nodes[i].node));
                end.copied().ok_or(CmsError::InvalidInput)
            };
            links.push(BoundaryLink {
                mate: mate.clone(),
                ends: [end(0)?, end(1)?],
            });
        }
        let (nb, ni, _) = assembly.sizes();
        if own.len() != nb || !gravity.is_finite() {
            return Err(CmsError::InvalidInput);
        }
        let mut system = Self {
            assembly,
            gravity,
            applied: vec![0.; 6 * ni],
            links,
            time: 0.,
        };
        let (mut x, mut v) = system.assembly.state();
        for (i, o) in own.iter().enumerate() {
            let (p, q, w, s) = (o.position, o.rotation, o.velocity, o.angular_velocity);
            x[7 * i..7 * i + 7].copy_from_slice(&[p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            v[6 * i..6 * i + 6].copy_from_slice(&[w.x, w.y, w.z, s.x, s.y, s.z]);
        }
        for link in &mut system.links {
            link.update(0., &x)?;
        }
        system.assembly.set_state(&x, &v)?;
        Ok(system)
    }

    /// The reduced assembly in its current state.
    pub fn assembly(&self) -> &CmsAssembly {
        &self.assembly
    }

    /// Time of the system (s).
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Replace the reduced assembly, for one loaded by [CmsAssembly::load_reduced_model], with its
    /// state and modal accelerations. Rejects an assembly of other sizes (boundary items, internal
    /// items, modal coordinates); the time, the applied loads and the gravity are kept.
    pub fn set_assembly(&mut self, assembly: CmsAssembly) -> Result<(), CmsError> {
        if assembly.sizes() != self.assembly.sizes() {
            return Err(CmsError::InvalidInput);
        }
        let mut links = self.links.clone();
        let (x, _) = assembly.state();
        for link in &mut links {
            link.update(self.time, &x)?;
        }
        self.links = links;
        self.assembly = assembly;
        Ok(())
    }

    /// Stop the assembly (`ChCmsAssembly::ForceToRest`): zero velocities of the boundary items,
    /// zero modal velocities and accelerations.
    pub fn force_to_rest(&mut self) -> Result<(), CmsError> {
        self.assembly.force_to_rest()
    }

    /// Modal accelerations of the last step, `(q_dt(new) - q_dt(old)) / dt`
    /// (`IntStateGatherAcceleration`, `GetModalCoordinatesAccLevel`).
    pub fn accelerations(&self) -> &[f64] {
        self.assembly.modal_accelerations()
    }

    /// The multipliers of the boundary links in the last step, link after link in the order of the
    /// items (`IntStateGatherReactions`): N, and twice the torque in N·m for a rotation.
    pub fn boundary_reactions(&self) -> Vec<f64> {
        let links = self.links.iter();
        links
            .flat_map(|l| l.mate.int_state_gather_reactions())
            .collect()
    }

    /// The boundary links in the order of the items, at the last state.
    pub fn boundary_links(&self) -> impl Iterator<Item = &MateLink> {
        self.links.iter().map(|l| &l.mate)
    }

    /// Loads on the internal items, 6 per item (force in the absolute frame, torque in the item
    /// frame): the loads of their `ChLoadBodyForce`, `ChLoadBodyTorque` or `ChLoadBodyBody`. Rejects
    /// a wrong length or a non-finite value with the loads unchanged.
    pub fn set_applied(&mut self, applied: &[f64]) -> Result<(), CmsError> {
        if applied.len() != self.applied.len() || !applied.iter().all(|v| v.is_finite()) {
            return Err(CmsError::InvalidInput);
        }
        self.applied.copy_from_slice(applied);
        Ok(())
    }

    /// One step of `ChTimestepperEulerImplicitLinearized` (`DoStepDynamics`) of length `dt` (s):
    /// solve `(M + dt R + dt² K) v_new - dt Cqᵀ L = M v + dt f` with the tangent matrices of the
    /// current state and `Cq v_new = -C / dt - Ct` for the rows of the boundary links, the first
    /// term within 0.6 m/s, then `x += v_new dt` (rotations of the boundary items by `q exp(w dt)`,
    /// modal coordinates added). Rejects a step that is not positive and finite, or a singular system, with the state
    /// unchanged.
    pub fn step(&mut self, dt: f64) -> Result<(), CmsError> {
        if !(dt.is_finite() && dt > 0.) {
            return Err(CmsError::InvalidInput);
        }
        let saved = self.snapshot();
        let result = self.advance(dt);
        if result.is_err() {
            self.restore(saved);
        }
        result
    }

    // The time, the links and the changing members of the assembly.
    pub(crate) fn snapshot(&self) -> Snapshot {
        Snapshot {
            time: self.time,
            assembly: self.assembly.snapshot(),
            links: self.links.clone(),
        }
    }

    pub(crate) fn restore(&mut self, saved: Snapshot) {
        self.time = saved.time;
        self.assembly.restore(saved.assembly);
        self.links = saved.links;
    }

    fn advance(&mut self, dt: f64) -> Result<(), CmsError> {
        let (x, v) = self.assembly.state();
        let nb = self.assembly.sizes().0;
        let nb6 = 6 * nb;
        let n = v.len();
        // R = dt f + M v, with the modal mass of the last tangent matrices (IntLoadResidual_Mv).
        let mut r = self.assembly.modal_matrices().mass.mul_vec(&v);
        let f = self.assembly.forces(self.gravity, &self.applied)?;
        r.iter_mut().zip(&f).for_each(|(r, f)| *r += dt * f);
        // H = M + dt R + dt² K (LoadKRMMatrices(dt², dt, 1), the modal H block of the descriptor).
        let t = self.assembly.tangent_matrices(dt * dt, dt, 1.)?;
        let h = t
            .mass
            .add(&t.damping.scale(dt))
            .add(&t.stiffness.scale(dt * dt));
        // The rows of the boundary links, at the current state: [H, Cqᵀ; Cq, 0] [v; -dt L].
        let mut rows: Vec<Vec<f64>> = Vec::new();
        for link in &mut self.links {
            link.update(self.time, &x)?;
            let mate = &link.mate;
            for jacobian in mate.jacobians() {
                let mut row = vec![0.; n];
                for (end, side) in link.ends.iter().zip(jacobian.chunks(6)) {
                    if let End::Free(i) = end {
                        let at = row[6 * i..].iter_mut();
                        at.zip(side).for_each(|(a, b)| *a += b);
                    }
                }
                rows.push(row);
            }
            let c = mate.int_load_constraint_c(1. / dt, true, RECOVERY_CLAMP);
            let ct = mate.int_load_constraint_ct(1.);
            r.extend(c.iter().zip(ct).map(|(c, ct)| -(c + ct)));
        }
        let size = n + rows.len();
        let mut full = Vec::with_capacity(size * size);
        for i in 0..n {
            full.extend_from_slice(&h.data()[n * i..n * (i + 1)]);
            full.extend(rows.iter().map(|row| row[i]));
        }
        for row in &rows {
            full.extend_from_slice(row);
            full.resize(full.len() + rows.len(), 0.);
        }
        let h = Mat::from_rows(size, size, &full).ok_or(CmsError::InvalidInput)?;
        let rhs = Mat::from_rows(size, 1, &r).ok_or(CmsError::InvalidInput)?;
        let mut v_new = h.solve(&rhs).ok_or(CmsError::Singular)?.data().to_vec();
        if !v_new.iter().all(|a| a.is_finite()) {
            return Err(CmsError::Singular);
        }
        let reactions: Vec<f64> = v_new.split_off(n).iter().map(|y| -y / dt).collect();
        // x += v_new dt (IntStateIncrement).
        let dv: Vec<f64> = v_new.iter().map(|v| v * dt).collect();
        let x_new = self.assembly.state_add(&x, &dv)?;
        self.assembly.set_state(&x_new, &v_new)?;
        let mut at = 0;
        for link in &mut self.links {
            link.update(self.time + dt, &x_new)?;
            let end = at + link.mate.num_constraints();
            if !link.mate.int_state_scatter_reactions(&reactions[at..end]) {
                return Err(CmsError::Singular);
            }
            at = end;
        }
        self.assembly.set_modal_accelerations(
            (0..n - nb6)
                .map(|k| (v_new[nb6 + k] - v[nb6 + k]) / dt)
                .collect(),
        );
        self.time += dt;
        Ok(())
    }
}
