// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChLinkRSDA acting in parallel with a revolute beam release.

use super::{Joint, Motion, Quat, State, Vec3};
use crate::{beam::chain::Equation, mbd_matrix::Matrix33};
use std::f64::consts::{PI, TAU};

/// Torque on B is actuator torque minus stiffness times deformation
/// minus damping times speed. All coefficients default to zero.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct HingeSpring {
    /// Nonnegative stiffness in N m/rad.
    pub stiffness: f64,
    /// Nonnegative damping in N m s/rad.
    pub damping: f64,
    /// Unloaded angle in radians, relative to the assembled pose.
    pub rest_angle: f64,
    /// Constant torque in N m along A's hinge axis on B.
    pub actuator_torque: f64,
}

/// Unlike the mate angle, the RSDA measures B relative to A. Positive
/// torque acts on B along the reported axis, with its opposite on A.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HingeSpringState {
    pub law: HingeSpring,
    /// Unwrapped angle in radians. Keep angular increments below pi.
    pub angle: f64,
    pub deformation: f64,
    pub speed: f64,
    pub torque: f64,
    /// Current world Z direction of hinge frame A.
    pub axis: Vec3,
}

#[derive(Default, Clone)]
pub(super) struct Spring {
    law: HingeSpring,
    last: f64,
    turns: i64,
    stiff: bool,
}

impl Spring {
    fn raw_angle(a: Quat, b: Quat) -> Option<f64> {
        // CalcAngle uses asin of the unnormalized projection. The
        // relative quaternion's rotation vector would differ with tilt.
        let [x, y, _] = a.axes()?;
        let reference = b.axes()?[0];
        let s = y.dot(reference);
        let c = x.dot(reference);
        let angle = s.clamp(-1., 1.).asin();
        let raw = if c >= 0. {
            angle
        } else if s >= 0. {
            PI - angle
        } else {
            -PI - angle
        };
        Some(raw)
    }
    pub(super) fn track(&mut self, a: Quat, b: Quat) -> Option<()> {
        let raw = Self::raw_angle(a, b)?;
        let delta = raw - self.last;
        if delta > PI {
            self.turns = self.turns.checked_sub(1)?;
        }
        if delta < -PI {
            self.turns = self.turns.checked_add(1)?;
        }
        self.last = raw;
        Some(())
    }
}

/// Negative derivatives of the local nodal torque vector, as supplied
/// to Chrono's KRM block. Rows and columns are in the order Axyz, Bxyz.
/// All translational rows and columns are identically zero and omitted.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HingeSpringJacobians {
    pub stiffness: [[f64; 6]; 6],
    pub damping: [[f64; 6]; 6],
}

impl Joint {
    // ComputeQ uses the angle nearest the current state without
    // advancing winding while perturbing the two body frames.
    fn spring_torques(&self, q: [Quat; 2], spin: [Vec3; 2]) -> Option<[Vec3; 2]> {
        let [a, b] = [q[0] * self.local[0], q[1] * self.local[1]];
        let raw = Spring::raw_angle(a, b)?;
        let delta = raw - self.spring.last;
        let angle = self.spring.last
            + TAU * self.spring.turns as f64
            + (delta - TAU * (delta / TAU).round_ties_even());
        let axis = a.axes()?[2];
        let ma = Matrix33::from_quaternion(q[0])?;
        let mb = Matrix33::from_quaternion(q[1])?;
        let speed = axis.dot(mb * spin[1] - ma * spin[0]);
        let law = self.spring.law;
        let torque = axis
            * (law.actuator_torque
                - law.stiffness * (angle - law.rest_angle)
                - law.damping * speed);
        Some([-(ma.transpose() * torque), mb.transpose() * torque])
    }

    fn jacobians(&self, nodes: &[State]) -> Option<HingeSpringJacobians> {
        const STEP: f64 = 1e-8;
        let q = self.nodes.map(|i| nodes[i].rotation);
        let spin = self.nodes.map(|i| nodes[i].spin);
        let base = self.spring_torques(q, spin)?;
        let flat = |t: [Vec3; 2]| -> Vec<f64> { t.iter().flat_map(|v| [v.x, v.y, v.z]).collect() };
        // ChLinkRSDA::ComputeJacobians (ChLinkRSDA.cpp:330-336) adds and removes the increment in one perturbed speed
        // vector, so each later column sees the speeds that the rounding of the earlier ones left.
        let mut perturbed = spin;
        let (k, r) =
            crate::fea::jacobian::backward_jacobians(&flat(base), 6, true, STEP, |j, rate| {
                let (body, component) = (j / 3, j % 3);
                let mut dv = Vec3::ZERO;
                dv[component] = STEP;
                let sample = if rate {
                    perturbed[body][component] += STEP;
                    let sample = self.spring_torques(q, perturbed);
                    perturbed[body][component] -= STEP;
                    sample?
                } else {
                    // ChBody::IntStateIncrement right multiplies by a rotation in the node's local velocity basis.
                    let mut displaced = q;
                    displaced[body] = q[body] * Quat::from_rotation_vector(dv)?;
                    self.spring_torques(displaced, spin)?
                };
                Some(flat(sample))
            })?;
        let square = |m: Vec<f64>| -> [[f64; 6]; 6] {
            std::array::from_fn(|i| std::array::from_fn(|j| m[6 * i + j]))
        };
        let (stiffness, damping) = (square(k), square(r));
        Some(HingeSpringJacobians { stiffness, damping })
    }

    pub(in crate::beam::euler) fn spring_tangent(
        &self,
        nodes: &[State],
        dt: f64,
    ) -> Option<([usize; 2], Option<Equation>)> {
        if !self.spring.stiff || self.spring.law == HingeSpring::default() {
            return None;
        }
        let equation = self.jacobians(nodes).map(|j| {
            let mut tangent = [[0.; 12]; 12];
            let index = |i: usize| 6 * (i / 3) + 3 + i % 3;
            for i in 0..6 {
                for k in 0..6 {
                    tangent[index(i)][index(k)] =
                        dt * dt * j.stiffness[i][k] + dt * j.damping[i][k];
                }
            }
            Equation {
                tangent,
                rhs: [Vec3::ZERO; 4],
            }
        });
        Some((self.nodes, equation))
    }

    pub(super) fn spring_state(&self, nodes: &[State]) -> Option<HingeSpringState> {
        let law = self.spring.law;
        let angle = self.spring.last + TAU * self.spring.turns as f64;
        let speed = -self.state.speed;
        let deformation = angle - law.rest_angle;
        let torque = law.actuator_torque - law.stiffness * deformation - law.damping * speed;
        let axis = (nodes[self.nodes[0]].rotation * self.local[0]).rotate(Vec3::Z);
        torque.is_finite().then_some(HingeSpringState {
            law,
            angle,
            deformation,
            speed,
            torque,
            axis,
        })
    }

    pub(in crate::beam::euler) fn apply_spring(
        &self,
        nodes: &[State],
        rhs: &mut [Vec3],
        dt: f64,
    ) -> Option<()> {
        if self.spring.law == HingeSpring::default() {
            return Some(());
        }
        let spring = self.spring_state(nodes)?;
        let impulse = spring.axis * (dt * spring.torque);
        let [a, b] = self.nodes;
        rhs[2 * a + 1] -= nodes[a].rotation.conjugate().rotate(impulse);
        rhs[2 * b + 1] += nodes[b].rotation.conjugate().rotate(impulse);
        Some(())
    }
}

impl Motion {
    /// Include the spring's finite-difference stiffness and damping in
    /// the linearized implicit solve. Off by default.
    pub fn set_hinge_spring_stiff(&mut self, index: usize, stiff: bool) -> bool {
        let Some(j) = self.hinges.get_mut(index) else {
            return false;
        };
        j.spring.stiff = stiff;
        true
    }

    pub fn hinge_spring_stiff(&self, index: usize) -> Option<bool> {
        Some(self.hinges.get(index)?.spring.stiff)
    }

    /// Current rotational blocks, independent of whether they are
    /// included in the next step. Sampling leaves winding unchanged.
    pub fn hinge_spring_jacobians(&self, index: usize) -> Option<HingeSpringJacobians> {
        self.hinges.get(index)?.jacobians(&self.nodes)
    }

    /// Replace the coefficients without resetting the winding count.
    /// Use [HingeSpring::default] for a free pivot. The torque is
    /// evaluated at the incoming state. This preserves the stiff setting.
    pub fn set_hinge_spring(&mut self, index: usize, law: HingeSpring) -> bool {
        let Some(joint) = self.hinges.get_mut(index) else {
            return false;
        };
        if !law.stiffness.is_finite()
            || law.stiffness < 0.
            || !law.damping.is_finite()
            || law.damping < 0.
            || !law.rest_angle.is_finite()
            || !law.actuator_torque.is_finite()
        {
            return false;
        }
        let old = joint.spring.law;
        joint.spring.law = law;
        if joint.spring_state(&self.nodes).is_none() {
            joint.spring.law = old;
            return false;
        }
        true
    }

    /// Current RSDA sample. The passive constraint loads in [Self::hinge]
    /// and [Self::hinge_ends] remain separate from the spring torque.
    pub fn hinge_spring(&self, index: usize) -> Option<HingeSpringState> {
        self.hinges.get(index)?.spring_state(&self.nodes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::beam::euler::Load;

    #[test]
    fn damping_columns_follow_the_spin_that_the_previous_columns_left() {
        // ChLinkRSDA::ComputeJacobians (ChLinkRSDA.cpp:330-336) adds and removes the increment in one perturbed
        // speed vector: (w + 1e-8) - 1e-8 need not be w, and each later column sees the rounded speeds.
        const STEP: f64 = 1e-8;
        let joint = Joint {
            nodes: [0, 1],
            local: [Quat::IDENTITY; 2],
            arms: [Vec3::ZERO; 2],
            state: Default::default(),
            spring: Spring {
                law: HingeSpring {
                    damping: 1.7,
                    ..HingeSpring::default()
                },
                ..Spring::default()
            },
        };
        // A damper alone, so that the torque is of the order of the speeds, and speeds below the increment: their
        // sums with 1e-8 round, and the subtraction does not give them back.
        let spin = [
            Vec3::new(3.3e-9, 7.1e-9, -2.9e-9),
            Vec3::new(1e-17, 2.9e-9, 3.3e-9),
        ];
        let rotation = [
            Quat::from_rotation_vector(Vec3::new(0.2, -0.1, 0.4)).unwrap(),
            Quat::from_rotation_vector(Vec3::new(-0.3, 0.5, 0.2)).unwrap(),
        ];
        let nodes: Vec<State> = (0..2)
            .map(|i| State {
                position: Vec3::ZERO,
                rotation: rotation[i],
                velocity: Vec3::ZERO,
                spin: spin[i],
                reaction: Load::default(),
            })
            .collect();
        let j = joint.jacobians(&nodes).unwrap();
        let base = joint.spring_torques(rotation, spin).unwrap();
        let mut rounded = spin;
        let mut changed = false;
        for col in 0..6 {
            let (body, c) = (col / 3, col % 3);
            let mut moved = rounded;
            moved[body][c] += STEP;
            let sample = joint.spring_torques(rotation, moved).unwrap();
            for (row, line) in j.damping.iter().enumerate() {
                let expected = (base[row / 3][row % 3] - sample[row / 3][row % 3]) * (1. / STEP);
                assert_eq!(line[col], expected, "{row} {col}");
            }
            rounded[body][c] = moved[body][c] - STEP;
            changed |= rounded[body][c] != spin[body][c];
        }
        assert!(changed, "the speeds round back exactly: choose others");
    }
}
