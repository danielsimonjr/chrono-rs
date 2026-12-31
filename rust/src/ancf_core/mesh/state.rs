//! The state functions of `ChMesh`: the coordinates, velocities and accelerations of all free nodes as one vector, the
//! increments between two states, the applied loads, the products with the mass matrix and the mass properties.
//! Every vector holds the free nodes in order: position coordinates (a quaternion for a rotation node) or velocity
//! coordinates (the angular velocity in the axes of the node).
use super::{advance_rotation, mul, unit_quaternion, Element, Error, Mesh, MeshNode};
use crate::{
    math::{Quat, Vec3},
    rotation_spline::rot_vec,
};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering::Relaxed};

/// The calls of the internal forces and of the matrices of all elements. The force query of a shared mesh counts too, so
/// the counts are atomic. The second array holds the times of the forces and of the matrices in the steps, in ns.
#[derive(Debug, Default)]
pub(super) struct Calls([AtomicUsize; 2], [AtomicU64; 2]);

impl Clone for Calls {
    fn clone(&self) -> Self {
        let (forces, matrices) = self.get();
        let times = self.1.each_ref().map(|t| t.load(Relaxed).into());
        Self([forces.into(), matrices.into()], times)
    }
}

impl Calls {
    fn get(&self) -> (usize, usize) {
        let [forces, matrices] = &self.0;
        (forces.load(Relaxed), matrices.load(Relaxed))
    }

    pub(super) fn count_forces(&self) {
        self.0[0].fetch_add(1, Relaxed);
    }

    pub(super) fn count_matrices(&self) {
        self.0[1].fetch_add(1, Relaxed);
    }

    pub(super) fn add_time(&self, timer: usize, ns: u64) {
        self.1[timer].fetch_add(ns, Relaxed);
    }

    pub(super) fn seconds(&self) -> [f64; 2] {
        self.1.each_ref().map(|t| t.load(Relaxed) as f64 * 1e-9)
    }

    pub(super) fn reset_times(&mut self) {
        self.1 = Default::default();
    }
}

/// `ChMassProperties` of a mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshMassProperties {
    /// Mass (kg).
    pub mass: f64,
    /// Center of mass (m).
    pub center: [f64; 3],
    /// Inertia tensor (kg m²) of the node masses about the origin, in the world axes.
    pub inertia: [[f64; 3]; 3],
}

fn quaternion(x: &[f64]) -> Quat {
    Quat::new(x[3], x[4], x[5], x[6])
}

impl<E: Element> Mesh<E> {
    fn free(&self) -> impl Iterator<Item = &MeshNode> {
        self.nodes.iter().filter(|n| !n.fixed)
    }

    /// The numbers of position and velocity coordinates of the free nodes (`GetNumCoordsPosLevel`,
    /// `GetNumCoordsVelLevel`).
    pub fn coordinate_counts(&self) -> (usize, usize) {
        self.free()
            .fold((0, 0), |(x, v), n| (x + n.x.len(), v + n.v.len()))
    }

    /// The numbers of evaluations of the internal forces and of the matrices of all elements since the last reset
    /// (`GetNumCallsInternalForces`, `GetNumCallsJacobianLoad`): one of each for an implicit or a linear static step, and
    /// one of the forces for [`Mesh::residual_forces`]. A step that fails does not count.
    pub fn call_counts(&self) -> (usize, usize) {
        self.calls.get()
    }

    /// Set the counts of [`Mesh::call_counts`] to zero (`ResetCounters`).
    pub fn reset_call_counts(&mut self) {
        self.calls.0 = Default::default();
    }

    /// The number of contact surfaces, including node clouds and triangle meshes (`GetNumContactSurfaces`).
    pub fn contact_surface_count(&self) -> usize {
        self.contact.as_ref().map_or(0, |c| c.surface_count())
    }

    /// Remove the contact surfaces (`ClearContactSurfaces`); the contact settings and the boxes stay.
    pub fn clear_contact_surfaces(&mut self) {
        if let Some(c) = &mut self.contact {
            c.clear_surfaces();
        }
    }

    /// Remove the elements with their pressure loads, the mesh surfaces and the contact surfaces (`ClearElements`). The nodes
    /// stay. Chrono keeps the mesh surfaces, whose faces hold the removed elements.
    pub fn clear_elements(&mut self) {
        self.elements.clear();
        self.builders.clear();
        self.pressures.clear();
        self.face_pressures.clear();
        self.surfaces.clear();
        self.clear_contact_surfaces();
    }

    /// Remove the nodes with all that refers to them: elements, contact surfaces and boxes, links and body loads (`ClearNodes`).
    /// Chrono keeps the links and loads of a removed node in the system.
    pub fn clear_nodes(&mut self) {
        self.clear_elements();
        if let Some(c) = &mut self.contact {
            c.clear_shapes();
        }
        self.nodes.clear();
        self.links.clear();
        self.reactions.clear();
        self.body_loads.clear();
    }

    /// The positions and velocities of the free nodes (`IntStateGather`).
    pub fn state(&self) -> (Vec<f64>, Vec<f64>) {
        let join = |f: fn(&MeshNode) -> &Vec<f64>| self.free().flat_map(f).copied().collect();
        (join(|n| &n.x), join(|n| &n.v))
    }

    /// The accelerations of the free nodes (`IntStateGatherAcceleration`), zero before the first step.
    pub fn accelerations(&self) -> Vec<f64> {
        let node = |n: &MeshNode| {
            if n.a.is_empty() {
                vec![0.; n.v.len()]
            } else {
                n.a.clone()
            }
        };
        self.free().flat_map(node).collect()
    }

    /// Whether `x` holds finite position coordinates of the free nodes with unit quaternions (within 1e-9).
    fn positions_valid(&self, x: &[f64]) -> bool {
        let mut at = 0;
        x.len() == self.coordinate_counts().0
            && x.iter().all(|a| a.is_finite())
            && self.free().all(|n| {
                let x = &x[at..at + n.x.len()];
                at += n.x.len();
                !n.rotates || unit_quaternion([x[3], x[4], x[5], x[6]]).is_some()
            })
    }

    fn velocities_valid(&self, v: &[f64]) -> bool {
        v.len() == self.coordinate_counts().1 && v.iter().all(|a| a.is_finite())
    }

    /// Set the positions `x` and velocities `v` of the free nodes (`IntStateScatter`). A refusal leaves the mesh as it
    /// was.
    pub fn set_state(&mut self, x: &[f64], v: &[f64]) -> Result<(), Error> {
        if !self.positions_valid(x) || !self.velocities_valid(v) {
            return Err(Error::InvalidInput);
        }
        let (mut x, mut v) = (x, v);
        for n in self.nodes.iter_mut().filter(|n| !n.fixed) {
            let (now, rest) = x.split_at(n.x.len());
            n.x.copy_from_slice(now);
            x = rest;
            let (now, rest) = v.split_at(n.v.len());
            n.v.copy_from_slice(now);
            v = rest;
        }
        Ok(())
    }

    /// Set the accelerations of the free nodes (`IntStateScatterAcceleration`).
    pub fn set_accelerations(&mut self, a: &[f64]) -> Result<(), Error> {
        if !self.velocities_valid(a) {
            return Err(Error::InvalidInput);
        }
        let mut a = a;
        for n in self.nodes.iter_mut().filter(|n| !n.fixed) {
            let (now, rest) = a.split_at(n.v.len());
            n.a = now.to_vec();
            a = rest;
        }
        Ok(())
    }

    /// The positions `x` moved by the increment `d` in velocity coordinates (`IntStateIncrement`): a rotation node turns
    /// by its rotation vector in its own axes.
    pub fn increment_state(&self, x: &[f64], d: &[f64]) -> Result<Vec<f64>, Error> {
        if !self.positions_valid(x) || !self.velocities_valid(d) {
            return Err(Error::InvalidInput);
        }
        let mut result = x.to_vec();
        let (mut i, mut j) = (0, 0);
        for n in self.free() {
            let d = &d[j..j + n.v.len()];
            for (x, d) in result[i..]
                .iter_mut()
                .zip(if n.rotates { &d[..3] } else { d })
            {
                *x += d;
            }
            if n.rotates {
                let q = advance_rotation(quaternion(&x[i..]), Vec3::new(d[3], d[4], d[5]));
                result[i + 3..i + 7].copy_from_slice(&[q.w, q.x, q.y, q.z]);
            }
            i += n.x.len();
            j += n.v.len();
        }
        Ok(result)
    }

    /// The increment in velocity coordinates that moves the positions `x` to `to` (`IntStateGetIncrement`).
    pub fn state_increment(&self, to: &[f64], x: &[f64]) -> Result<Vec<f64>, Error> {
        if !self.positions_valid(x) || !self.positions_valid(to) {
            return Err(Error::InvalidInput);
        }
        let mut result = Vec::with_capacity(self.coordinate_counts().1);
        let mut i = 0;
        for n in self.free() {
            let (a, b) = (&x[i..i + n.x.len()], &to[i..i + n.x.len()]);
            let moved = if n.rotates { 3 } else { n.x.len() };
            result.extend(b[..moved].iter().zip(a).map(|(b, a)| b - a));
            if n.rotates {
                let r = rot_vec(quaternion(a).conjugate() * quaternion(b));
                result.extend([r.x, r.y, r.z]);
            }
            i += n.x.len();
        }
        Ok(result)
    }

    /// The forces (N) and torques (N m) applied to the free nodes, times `c` (`IntLoadResidual_F_applied`): no gravity, no
    /// internal forces and no gyroscopic torques.
    pub fn applied_forces(&self, c: f64) -> Vec<f64> {
        let mut result = Vec::with_capacity(self.coordinate_counts().1);
        for n in self.free() {
            let end = result.len() + n.v.len();
            let applied = n.applied();
            let rows = if n.rotates { 6 } else { 3 };
            result.extend(applied[..rows].iter().map(|f| c * f));
            result.resize(end, 0.);
        }
        result
    }
}

impl<E: Element + Clone> Mesh<E> {
    /// Call `f` with each element, its nodes, the length of its rows and its mass matrix, one element at a time.
    fn each_mass(&self, mut f: impl FnMut(&E, &[usize], usize, &[f64])) -> Result<(), Error> {
        for (ids, element) in &self.elements {
            // The mass matrix of some elements needs an evaluated state.
            let (x, v) = self.element_state(ids);
            let mut element = element.clone();
            element.internal_forces(&x, &v)?;
            let m = element.krm(0., 0., 1.)?;
            if m.len() != v.len() * v.len() {
                return Err(Error::NumericalFailure);
            }
            f(&element, ids, v.len(), &m);
        }
        Ok(())
    }

    /// `c M w` for a vector `w` in velocity coordinates of the free nodes (`IntLoadResidual_Mv`).
    pub fn mass_product(&self, w: &[f64], c: f64) -> Result<Vec<f64>, Error> {
        if !self.velocities_valid(w) || !c.is_finite() {
            return Err(Error::InvalidInput);
        }
        let (offsets, size) = self.offsets();
        let mut result = vec![0.; size];
        for (n, offset) in self.nodes.iter().zip(&offsets) {
            let Some(o) = *offset else { continue };
            for i in o..o + 3 {
                result[i] += c * n.mass * w[i];
            }
            if n.rotates {
                let spin = mul(&n.inertia, Vec3::new(w[o + 3], w[o + 4], w[o + 5]));
                for (i, l) in [spin.x, spin.y, spin.z].into_iter().enumerate() {
                    result[o + 3 + i] += c * l;
                }
            }
        }
        self.each_mass(|_, ids, n, m| {
            // The unknown of each row; a fixed node has none and no speed.
            let unknown = |id: &usize| {
                let len = self.nodes[*id].v.len();
                let first = offsets[*id];
                (0..len).map(move |j| first.map(|o| o + j))
            };
            let unknowns: Vec<Option<usize>> = ids.iter().flat_map(unknown).collect();
            for (row, u) in m.chunks_exact(n).zip(&unknowns) {
                let Some(u) = *u else { continue };
                let terms = row.iter().zip(&unknowns);
                let sum: f64 = terms.map(|(m, j)| j.map_or(0., |j| m * w[j])).sum();
                result[u] += c * sum;
            }
        })?;
        Ok(result)
    }

    /// `c` times the diagonal of the mass matrix, and the sum of its other entries as the error of lumping
    /// (`IntLoadLumpedMass_Md`). `ChPhysicsItem.h:283` adds up the errors of all nodes and elements. The compiled
    /// `ChElementGeneric.cpp:81` replaces the sum by the error of the element, so the last element decides
    /// ([`Mesh::set_compiled_quirks`]).
    pub fn lumped_mass(&self, c: f64) -> Result<(Vec<f64>, f64), Error> {
        if !c.is_finite() {
            return Err(Error::InvalidInput);
        }
        let (offsets, size) = self.offsets();
        let mut result = vec![0.; size];
        let mut error = 0.;
        for (n, offset) in self.nodes.iter().zip(&offsets) {
            let Some(o) = *offset else { continue };
            for r in &mut result[o..o + 3] {
                *r += c * n.mass;
            }
            if n.rotates {
                for j in 0..3 {
                    result[o + 3 + j] += c * n.inertia[j][j];
                }
                error += n.inertia[0][1] + n.inertia[0][2] + n.inertia[1][2];
            }
        }
        self.each_mass(|_, ids, n, m| {
            let diagonal = (0..n).map(|i| m[i * n + i]);
            let own = m.iter().sum::<f64>() - diagonal.sum::<f64>();
            error = if self.compiled_quirks {
                own
            } else {
                error + own
            };
            let mut local = 0;
            for &id in ids {
                let len = self.nodes[id].v.len();
                if let Some(o) = offsets[id] {
                    for j in 0..len {
                        result[o + j] += c * m[(local + j) * (n + 1)];
                    }
                }
                local += len;
            }
        })?;
        Ok((result, error))
    }

    /// Mass, center of mass and inertia of the node masses, fixed nodes included, with the mass of each element lumped to
    /// its nodes (`ComputeMassProperties`): the row sum of its mass matrix over the translations, which is what every
    /// `ComputeNodalMass` gives. The compiled mesh counts no mass for the elements that do not override that function
    /// (`ChElementBase.h:80`; [`Mesh::set_compiled_quirks`] and [`Element::reports_nodal_mass`]).
    pub fn mass_properties(&self) -> Result<MeshMassProperties, Error> {
        let mut masses: Vec<f64> = self.nodes.iter().map(|n| n.mass).collect();
        self.each_mass(|element, ids, n, m| {
            if self.compiled_quirks && !element.reports_nodal_mass() {
                return;
            }
            // The nodes that translate with the element, with their first rows.
            let mut starts = Vec::with_capacity(ids.len());
            let mut local = 0;
            for (slot, &id) in ids.iter().enumerate() {
                if element.slot_has_position(slot) {
                    starts.push((id, local));
                }
                local += self.nodes[id].v.len();
            }
            for &(id, row) in &starts {
                let entries = starts.iter().map(|&(_, column)| m[row * n + column]);
                masses[id] += entries.sum::<f64>();
            }
        })?;
        let mass: f64 = masses.iter().sum();
        let mut center = Vec3::ZERO;
        let mut inertia = [[0.; 3]; 3];
        for (n, &m) in self.nodes.iter().zip(&masses) {
            let p = n.position();
            center += p * m;
            let p = [p.x, p.y, p.z];
            let square: f64 = p.iter().map(|a| a * a).sum();
            for (i, row) in inertia.iter_mut().enumerate() {
                for (j, entry) in row.iter_mut().enumerate() {
                    let own = if i == j { square } else { 0. };
                    *entry += m * (own - p[i] * p[j]);
                }
            }
        }
        if mass != 0. {
            center *= 1. / mass;
        }
        Ok(MeshMassProperties {
            mass,
            center: [center.x, center.y, center.z],
            inertia,
        })
    }
}
