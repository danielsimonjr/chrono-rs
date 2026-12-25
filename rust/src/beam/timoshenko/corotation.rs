// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Moving-frame recovery for ChElementBeamTaperedTimoshenkoFPM.
use super::{mass::density, Element, Lumping, Matrices};
use crate::{
    beam::euler::{frame, Load},
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};
use std::array::from_fn;

#[derive(Debug, Clone, Copy)]
pub struct Binding {
    /// End-node reference rotations relative to the element.
    pub offsets: [Quat; 2],
    /// Set false for Chrono's fixed-axis small-displacement benchmark.
    pub corotate: bool,
    pub lumped_mass: bool,
    /// Mass centers and artificial transverse inertias also enter the
    /// centrifugal and gyroscopic forces in consistent-mass mode.
    pub inertia: [Lumping; 2],
}

impl Default for Binding {
    fn default() -> Self {
        Self {
            offsets: [Quat::IDENTITY; 2],
            corotate: true,
            lumped_mass: false,
            inertia: [Lumping::default(); 2],
        }
    }
}

/// Element bound to two reference poses, with constant local operators.
#[derive(Clone, Debug)]
pub struct Corotated {
    element: Element,
    matrices: Matrices,
    binding: Binding,
    reference: Quat,
    rest: [Vec3; 2],
    // Imposed axes: the rotation of `impose_rotation` times the free axes.
    imposed: Option<Quat>,
}

/// Local fields in the current element frame. Rates are the projections
/// of absolute rates, not derivatives relative to this rotating frame.
#[derive(Debug, Clone, Copy)]
pub struct Response {
    pub rotation: Quat,
    /// From the axes in `rotation` to those computed from the nodes: the
    /// identity without an imposed rotation. See [`Station::turned`].
    ///
    /// [`Station::turned`]: super::Station::turned
    pub imposed_turn: Quat,
    pub displacement: [f64; 12],
    pub velocity: [f64; 12],
    pub acceleration: [f64; 12],
    /// Internal force in world coordinates and moment in each node frame.
    pub internal: [Load; 2],
    /// Material axial force for the geometric tangent, positive in tension.
    pub tension: f64,
}

fn valid(q: Quat) -> bool {
    q.is_finite() && (q.norm() - 1.).abs() <= 1e-10
}

impl Element {
    /// Bind the element to its initial node frames. Reference positions
    /// must span the length supplied at construction.
    pub fn bind(&self, nodes: [Frame; 2], binding: Binding) -> Option<Corotated> {
        let chord = nodes[1].position - nodes[0].position;
        if nodes
            .iter()
            .any(|n| !n.position.is_finite() || !valid(n.rotation))
            || !binding.offsets.into_iter().all(valid)
            || (chord.norm() - self.length).abs() > 1e-10 * self.length
            || binding.inertia.iter().any(|r| {
                !r.center.iter().all(|c| c.is_finite())
                    || !r.artificial_inertia.is_finite()
                    || r.artificial_inertia < 0.
            })
        {
            return None;
        }
        let y = nodes.map(|n| n.rotation.rotate(Vec3::Y));
        let reference = frame(chord, y[0] + y[1])?;
        let rest = nodes.map(|n| reference.conjugate().rotate(n.position));
        if !rest.into_iter().all(Vec3::is_finite) {
            return None;
        }
        let matrices = if binding.lumped_mass {
            self.lumped_matrices(binding.inertia)?
        } else {
            self.matrices()?
        };
        Some(Corotated {
            element: self.clone(),
            matrices,
            binding,
            reference,
            rest,
            imposed: None,
        })
    }
}

impl Corotated {
    pub fn reference_rotation(&self) -> Quat {
        self.reference
    }

    /// Impose the rotation of the element axes (`SetImposedRotation`): the axes become `rotation` times `free`, the axes
    /// of the element before a rotation was imposed ([`Response::rotation`] of its last response, or
    /// [`Self::reference_rotation`]). `None` computes them from the nodes again (`ClearImposedRotation`). Returns
    /// false, with the element unchanged, for a quaternion that is not finite and of unit length.
    pub fn set_imposed_rotation(&mut self, imposed: Option<(Quat, Quat)>) -> bool {
        if imposed.is_some_and(|(q, free)| !valid(q) || !valid(free)) {
            return false;
        }
        self.imposed = imposed.map(|(q, free)| q * free);
        true
    }

    /// Both angular inputs are world vectors as in MovingFrame.
    pub fn response(&self, nodes: [MovingFrame; 2]) -> Option<Response> {
        let chord = nodes[1].frame.position - nodes[0].frame.position;
        if !chord.norm_squared().is_normal()
            || nodes
                .iter()
                .any(|n| !n.is_finite() || !valid(n.frame.rotation))
        {
            return None;
        }
        let nodal = if self.binding.corotate {
            let y = |i: usize| {
                nodes[i]
                    .frame
                    .rotation
                    .rotate(self.binding.offsets[i].conjugate().rotate(Vec3::Y))
            };
            frame(chord, y(0) + y(1))?
        } else {
            self.reference
        };
        let q = self.imposed.unwrap_or(nodal);
        let local = q.conjugate();
        let mut displacement = [0.; 12];
        let mut velocity = [0.; 12];
        let mut acceleration = [0.; 12];
        for (i, n) in nodes.iter().enumerate() {
            let delta = local * n.frame.rotation * self.binding.offsets[i].conjugate();
            let (angle, axis) = delta.angle_axis()?;
            let u = local.rotate(n.frame.position) - self.rest[i];
            let v = local.rotate(n.velocity);
            let w = local.rotate(n.angular_velocity);
            let a = local.rotate(n.acceleration);
            let alpha = local.rotate(n.angular_acceleration);
            for j in 0..3 {
                let index = i * 6 + j;
                displacement[index] = u[j];
                displacement[index + 3] = angle * axis[j];
                velocity[index] = v[j];
                velocity[index + 3] = w[j];
                acceleration[index] = a[j];
                acceleration[index + 3] = alpha[j];
            }
        }
        if !displacement
            .iter()
            .chain(&velocity)
            .chain(&acceleration)
            .all(|v| v.is_finite())
        {
            return None;
        }
        let elastic = self.matrices.stiffness.apply(displacement);
        let viscous = self.matrices.damping.apply(velocity);
        let component = |i: usize| -elastic[i] - viscous[i];
        let vector = |i: usize| Vec3::new(component(i), component(i + 1), component(i + 2));
        let internal = from_fn(|i| {
            let node = nodes[i].frame.rotation;
            let spin = node.conjugate().rotate(nodes[i].angular_velocity);
            let law = &self.element.ends[i].mass;
            let mu = density(law);
            let [y, z] = self.binding.inertia[i].center;
            let arm = Vec3::new(0., y, z);
            let extra = mu * self.binding.inertia[i].artificial_inertia;
            let m = &law.0;
            // ChBeamSectionRayleighAdvancedGeneric uses Y/Z offsets for
            // centrifugal force, even when the first moments differ.
            let jw = Vec3::new(
                m[3][3] * spin.x,
                (m[4][4] + extra) * spin.y + m[4][5] * spin.z,
                (m[5][5] + extra) * spin.z + m[4][5] * spin.y,
            );
            let half = self.element.length * 0.5;
            Load {
                force: q.rotate(vector(i * 6))
                    - node.rotate(mu * spin.cross(spin.cross(arm))) * half,
                torque: (node.conjugate() * q).rotate(vector(i * 6 + 3)) - spin.cross(jw) * half,
            }
        });
        internal
            .iter()
            .all(|load| load.force.is_finite() && load.torque.is_finite())
            .then_some(Response {
                rotation: q,
                imposed_turn: if self.imposed.is_some() {
                    nodal.conjugate() * q
                } else {
                    Quat::IDENTITY
                },
                displacement,
                velocity,
                acceleration,
                internal,
                tension: -elastic[0],
            })
    }
}
