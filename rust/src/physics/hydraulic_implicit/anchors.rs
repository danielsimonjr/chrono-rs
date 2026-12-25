//! Bilateral corrections for hydraulic assemblies. The actuator Jacobian
//! acts only on the hydraulic block, so the body Schur matrix is J M⁻¹ Jᵀ.
mod descriptor;
mod markers;
use super::{Body, Rates, Vec3};
use crate::dense::Cholesky;
use crate::joints::{Joint, JointReaction, Rotation};
pub(super) use descriptor::Descriptor;
pub use markers::HydraulicMarkers;

const MAX_ROWS: usize = 48;

struct Row {
    bodies: [usize; 2],
    jac: [Rates; 2],
    gap: f64,
}

impl Row {
    fn apply(&self, v: &[Rates]) -> f64 {
        self.jac[0].dot(v[self.bodies[0]]) + self.jac[1].dot(v[self.bodies[1]])
    }

    fn assemble(&self, out: &mut [Rates], scale: f64) {
        for (i, j) in self.bodies.into_iter().zip(self.jac) {
            out[i].add_scaled(j, scale);
        }
    }

    fn schur(&self, other: &Row, bodies: &[Body]) -> f64 {
        let mut a = 0.;
        for (i, j) in self.bodies.into_iter().zip(self.jac) {
            if let Some(k) = other.bodies.iter().position(|&b| b == i) {
                a += j.dot(other.jac[k].inv_mass(&bodies[i]));
            }
        }
        a
    }
}

/// The lock joints as the direct joints of this solver: ChLinkLockRevolute turns about Z of both markers, and the point
/// rows of ChLinkLockSpherical span the same space in every frame. Other joints are unchanged.
fn direct(mut joint: Joint) -> Joint {
    if let Joint::Anchored { rotation, .. } = &mut joint {
        *rotation = match *rotation {
            Rotation::LockRevolute { marker_a, marker_b } => Rotation::Hinge {
                axis_a: marker_a.rotate(Vec3::Z),
                axis_b: marker_b.rotate(Vec3::Z),
            },
            Rotation::LockSpherical { .. } => Rotation::Free,
            other => other,
        };
    }
    joint
}

#[derive(Default)]
pub(super) struct Anchors {
    rows: Vec<Row>,
    forces: Vec<f64>,
    marker_order: bool,
}

impl Anchors {
    fn append(&mut self, joint: Joint, bodies: &[Body]) -> Option<()> {
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation,
        } = direct(joint)
        else {
            return None;
        };
        let first = bodies.get(a)?;
        let second = bodies.get(b)?;
        if a == b || (first.fixed && second.fixed) {
            return None;
        }
        let qa = first.orientation;
        let qb = second.orientation;
        let ra = qa.rotate(local_a);
        let rb = qb.rotate(local_b);
        let delta = (first.position + ra) - (second.position + rb);
        if !delta.is_finite() {
            return None;
        }

        // ChLinkRevolute uses absolute axes. ChLinkLockSpherical projects
        // the gap onto axes carried by B, adding the gap to B's lever arm.
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let (n, arm) = if rotation == Rotation::Free {
                (qb.rotate(axis), rb + delta)
            } else {
                (axis, rb)
            };
            self.rows.push(Row {
                bodies: [a, b],
                jac: [
                    Rates {
                        linear: n,
                        spin: qa.conjugate().rotate(ra.cross(n)),
                    },
                    Rates {
                        linear: -n,
                        spin: qb.conjugate().rotate(arm.cross(-n)),
                    },
                ],
                gap: delta.dot(n),
            });
        }
        match rotation {
            Rotation::Free => (),
            Rotation::Hinge { axis_a, axis_b } => {
                if ![axis_a, axis_b]
                    .iter()
                    .all(|v| (v.norm() - 1.).abs() <= 1e-9)
                {
                    return None;
                }
                // Two dot products constrain B's hinge axis to A's axis.
                let u = axis_a
                    .cross(if axis_a.x.abs() < 0.8 {
                        Vec3::X
                    } else {
                        Vec3::Y
                    })
                    .normalized();
                let z = qb.rotate(axis_b);
                for local in [u, axis_a.cross(u)] {
                    let x = qa.rotate(local);
                    let moment = x.cross(z);
                    self.rows.push(Row {
                        bodies: [a, b],
                        jac: [
                            Rates {
                                linear: Vec3::ZERO,
                                spin: qa.conjugate().rotate(moment),
                            },
                            Rates {
                                linear: Vec3::ZERO,
                                spin: qb.conjugate().rotate(-moment),
                            },
                        ],
                        gap: x.dot(z),
                    });
                }
            }
            _ => return None,
        }
        (self.rows.len() <= MAX_ROWS).then_some(())
    }

    pub(super) fn refresh(&mut self, joints: &[Joint], bodies: &[Body]) -> Option<()> {
        self.rows.clear();
        self.marker_order = false;
        for &joint in joints {
            self.append(joint, bodies)?;
        }
        self.forces.resize(self.rows.len(), 0.);
        Some(())
    }

    pub(super) fn assemble(
        &mut self,
        joints: &[Joint],
        bodies: &[Body],
        load: &mut [Rates],
    ) -> Option<f64> {
        self.refresh(joints, bodies)?;
        load.fill(Rates::default());
        let mut gap = 0f64;
        for (row, &force) in self.rows.iter().zip(&self.forces) {
            row.assemble(load, force);
            gap = gap.max(row.gap.abs());
        }
        Some(gap)
    }

    pub(super) fn solve(
        &mut self,
        bodies: &[Body],
        dt: f64,
        correction: &mut [Rates],
        converged: bool,
        max_recovery: f64,
    ) -> Option<()> {
        let n = self.rows.len();
        if n == 0 {
            return Some(());
        }
        let mut matrix = vec![0.; n * n];
        for (i, row) in self.rows.iter().enumerate() {
            for j in 0..=i {
                let entry = row.schur(&self.rows[j], bodies);
                matrix[i * n + j] = entry;
                matrix[j * n + i] = entry;
            }
        }
        // Reject redundant constraints even at a motionless equilibrium.
        let factor = Cholesky::new(&matrix).ok()?;
        for i in 0..n {
            let diag = i * n + i;
            if factor.lower()[diag].powi(2) <= 1e-14 * matrix[diag] {
                return None;
            }
        }
        if !converged {
            let rhs: Vec<_> = self
                .rows
                .iter()
                .map(|r| (-r.gap / dt).clamp(-max_recovery, max_recovery) - r.apply(correction))
                .collect();
            let impulse = factor.solve(&rhs).ok()?;
            for ((row, force), increment) in self.rows.iter().zip(&mut self.forces).zip(impulse) {
                *force += increment / dt;
                if !force.is_finite() {
                    return None;
                }
                for (id, j) in row.bodies.into_iter().zip(row.jac) {
                    correction[id].add_scaled(j.inv_mass(&bodies[id]), increment);
                }
            }
        }
        Some(())
    }

    pub(super) fn reactions(
        &self,
        joints: &[Joint],
        bodies: &[Body],
    ) -> Option<Vec<(Joint, JointReaction)>> {
        let mut offset = 0;
        joints
            .iter()
            .map(|&joint| {
                // Prismatic guides are second in the ChLinkLock Jacobian.
                // The API always reports the wrench on the joint's body A.
                let (a, b, local_a, local_b, side, translations, angles) = match direct(joint) {
                    Joint::Anchored {
                        a,
                        b,
                        local_a,
                        local_b,
                        rotation,
                    } => (
                        a,
                        b,
                        local_a,
                        local_b,
                        0,
                        3,
                        if rotation == Rotation::Free { 0 } else { 2 },
                    ),
                    Joint::Prismatic {
                        a,
                        b,
                        local_a,
                        local_b,
                        ..
                    } if self.marker_order => (a, b, local_a, local_b, 1, 2, 3),
                    _ => return None,
                };
                let mut force = Vec3::ZERO;
                for i in offset..offset + translations {
                    force += self.rows[i].jac[side].linear * self.forces[i];
                }
                offset += translations;
                let mut torque = Vec3::ZERO;
                if angles != 0 {
                    let first = bodies[a].frame();
                    // Shift the force moment from marker B to marker A.
                    // A spherical joint has no such couple.
                    torque = (bodies[b].frame().transform_point(local_b)
                        - first.transform_point(local_a))
                    .cross(force);
                    for i in offset..offset + angles {
                        torque +=
                            first.rotation.rotate(self.rows[i].jac[side].spin) * self.forces[i];
                    }
                    offset += angles;
                }
                (force.is_finite() && torque.is_finite())
                    .then_some((joint, JointReaction { force, torque }))
            })
            .collect()
    }
}
