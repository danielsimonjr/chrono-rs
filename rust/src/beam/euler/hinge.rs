// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Revolute releases at coincident beam ends, following ChLinkMateGeneric.

use super::{chain::Constraint, Frame, Member, Motion, Quat, State, Vec3, AXES};
use std::f64::consts::TAU;

/// Revolute mate between distinct, initially coincident nodes. The
/// supplied world frame defines the hinge's initial local Z axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hinge {
    pub nodes: [usize; 2],
    pub rotation: Quat,
}

/// Relative motion of node A with respect to B, and the reaction
/// on B at its hinge origin, in post-step world axes.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HingeState {
    /// Wrapped relative angle in radians.
    pub angle: f64,
    /// Relative angular speed in radians per second.
    pub speed: f64,
    /// Relative angular acceleration in radians per second squared.
    pub acceleration: f64,
    pub force: Vec3,
    pub torque: Vec3,
}

#[derive(Clone)]
pub(super) struct Joint {
    nodes: [usize; 2],
    local: [Quat; 2],
    state: HingeState,
}

// P maps the two constrained quaternion multipliers to a physical
// moment in frame B. Its transpose maps relative spin to qdot.xyz.
fn project(q: Quat, v: Vec3) -> Vec3 {
    0.5 * (q.w * v + q.vector().cross(v))
}

impl Joint {
    pub(super) fn rows(&self, nodes: &[State], dt: f64) -> [Constraint; 5] {
        let [a, b] = self.nodes.map(|i| nodes[i]);
        let base = b.rotation * self.local[1];
        let relative = base.conjugate() * (a.rotation * self.local[0]);
        let delta = a.position - b.position;
        let zero = Vec3::ZERO;
        std::array::from_fn(|i| {
            let (jacobian, error) = if i < 3 {
                let dir = base.rotate(AXES[i]);
                (
                    [
                        dir,
                        zero,
                        -dir,
                        b.rotation.conjugate().rotate(dir.cross(delta)),
                    ],
                    dir.dot(delta),
                )
            } else {
                let axis = project(relative, AXES[i - 3]);
                (
                    [
                        zero,
                        a.rotation.conjugate().rotate(base.rotate(axis)),
                        zero,
                        -self.local[1].rotate(axis),
                    ],
                    relative.vector()[i - 3],
                )
            };
            Constraint {
                nodes: self.nodes,
                jacobian,
                target: -error / dt,
            }
        })
    }

    pub(super) fn update(
        &mut self,
        nodes: &[State],
        accel: &[(Vec3, Vec3)],
        impulse: [f64; 5],
        dt: f64,
    ) -> Option<()> {
        let [a, b] = self.nodes.map(|i| nodes[i]);
        let first = a.rotation * self.local[0];
        let base = b.rotation * self.local[1];
        let relative = base.conjugate() * first;
        let angle = relative.rotation_vector()?.z;
        let axis = first.rotate(Vec3::Z);
        let base_spin = b.rotation.rotate(b.spin);
        let omega = a.rotation.rotate(a.spin) - base_spin;
        // Differentiate relative angular velocity in the rotating B frame.
        let [alpha_a, alpha_b] = self.nodes.map(|i| nodes[i].rotation.rotate(accel[i].1));
        let acceleration = axis.dot(alpha_a - alpha_b - base_spin.cross(omega));
        let [x, y, z, rx, ry] = impulse;
        let force = base.rotate(Vec3::new(x, y, z) / dt);
        // Chrono scatters the multipliers after updating both frames.
        let torque = (a.position - b.position).cross(force)
            + base.rotate(project(relative, Vec3::new(rx, ry, 0.) / dt));
        let speed = axis.dot(omega);
        if !force.is_finite()
            || !torque.is_finite()
            || !speed.is_finite()
            || !acceleration.is_finite()
        {
            return None;
        }
        self.state = HingeState {
            angle: angle - (angle / TAU).round_ties_even() * TAU,
            speed,
            acceleration,
            force,
            torque,
        };
        Some(())
    }
}

impl Motion {
    /// Like [Self::assemble], with five bilateral constraints per hinge.
    /// Use separate coincident node IDs for the two sides of a release.
    /// Hinges at a shared point must form a forest with at most one
    /// clamped node per tree. Ordinary members may still form loops.
    pub fn assemble_hinged(
        nodes: &[Frame],
        members: &[Member],
        fixed: &[usize],
        hinges: &[Hinge],
    ) -> Option<Self> {
        if hinges.len() >= nodes.len() {
            return None;
        }
        let mut motion = Self::assemble(nodes, members, fixed)?;
        let mut groups = (0..nodes.len()).collect::<Vec<_>>();
        // Merge connected components, preserving the clamp as representative.
        for &Hinge {
            nodes: ids,
            rotation,
        } in hinges
        {
            let [a, b] = ids;
            if nodes.get(a)?.position != nodes.get(b)?.position
                || !rotation.is_finite()
                || (rotation.norm() - 1.).abs() > 1e-10
            {
                return None;
            }
            let (mut u, mut v) = (groups[a], groups[b]);
            if motion.active[v].is_none() {
                std::mem::swap(&mut u, &mut v);
            }
            if u == v || motion.active[v].is_none() {
                return None;
            }
            for id in &mut groups {
                if *id == v {
                    *id = u;
                }
            }
            motion.hinges.push(Joint {
                nodes: ids,
                local: ids.map(|i| motion.nodes[i].rotation.conjugate() * rotation.normalized()),
                state: HingeState::default(),
            });
        }
        Some(motion)
    }

    /// Hinge state in input order. Reactions are zero before stepping.
    pub fn hinge(&self, index: usize) -> Option<HingeState> {
        self.hinges.get(index).map(|joint| joint.state)
    }
}
