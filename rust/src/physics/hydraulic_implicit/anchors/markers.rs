//! Absolute marker placement and frame-based Jacobians for the complete
//! linearized hydraulic descriptor. Preserve the arithmetic of ChFrame,
//! ChLinkRevolute and ChLinkLock spherical and prismatic constraints.
use super::super::{linearized::product, Error, System};
use super::{direct, Anchors, Body, Joint, Rates, Rotation, Row, Vec3, MAX_ROWS};
use crate::{
    joints::contact::rotation,
    math::{Frame, Quat},
    mbd_matrix::{gl, star33, star44, Matrix, Matrix33, Matrix34, Matrix44},
    rotation::raw_quat_matrix,
};

/// Constant geometry of a hydraulic assembly captured at initialization.
/// Keep this alongside the system when restarting a marker-based solve.
/// The pairs are in joint order and the lengths are in actuator order.
#[derive(Clone, Debug, PartialEq)]
pub struct HydraulicMarkers {
    /// Local attachment frames on bodies A and B, respectively.
    pub joints: Vec<[Frame; 2]>,
    /// Absolute distance at each actuator's zero-stroke pose, in metres.
    pub lengths: Vec<f64>,
}

fn valid(frame: Frame) -> bool {
    frame.position.is_finite() && (frame.rotation.norm() - 1.).abs() <= 1e-10
}

fn basis(q: Quat) -> Matrix33 {
    Matrix(raw_quat_matrix(q))
}

fn position(body: &Body, anchor: Vec3) -> Vec3 {
    body.position + basis(rotation(body)) * anchor
}

// Eigen's scalar three-term product reduces the final two products first.
// Transform_Cq_to_Cqw below instead sums all four terms sequentially.
fn multiply<const N: usize>(a: Matrix33, b: Matrix<3, N>) -> Matrix<3, N> {
    let cols = b.transpose().0;
    Matrix(a.0.map(|r| cols.map(|c| r[0] * c[0] + (r[1] * c[1] + r[2] * c[2]))))
}

fn local(body: &Body, absolute: Frame) -> Frame {
    let q = rotation(body);
    Frame {
        position: basis(q).transpose() * (absolute.position - body.position),
        rotation: product(q.conjugate(), absolute.rotation),
    }
}

impl System {
    /// Capture the installed joints at the initial assembly pose. Supply
    /// one world frame per joint with Z along the positive revolute or
    /// prismatic axis. For a prismatic joint A is the guide (C++ body 2)
    /// and B is the slider (C++ body 1).
    /// Spherical marker rotations define the axes for componentwise
    /// recovery clamping. Capture before applying any initial displacement.
    pub fn hydraulic_markers(&self, frames: &[Frame]) -> Result<HydraulicMarkers, Error> {
        self.validate_hydraulic_assembly()?;
        let invalid = Error::ConstraintFailure;
        if frames.len() != self.joints.len() || frames.len() > MAX_ROWS / 3 {
            return Err(invalid);
        }
        let mut joints = Vec::with_capacity(frames.len());
        for (&joint, &frame) in self.joints.iter().zip(frames) {
            let (a, b) = match joint {
                Joint::Anchored { a, b, .. } | Joint::Prismatic { a, b, .. } => (a, b),
                _ => return Err(invalid),
            };
            if !valid(frame) {
                return Err(invalid);
            }
            joints.push([
                local(self.bodies.get(a).ok_or(invalid)?, frame),
                local(self.bodies.get(b).ok_or(invalid)?, frame),
            ]);
        }
        let lengths = self
            .hydraulics
            .iter()
            .map(|m| {
                let a = position(&self.bodies[m.a], m.anchor_a);
                let b = position(&self.bodies[m.b], m.anchor_b);
                (a - b).norm_squared().sqrt()
            })
            .collect();
        let markers = HydraulicMarkers { joints, lengths };
        markers.check(self).ok_or(invalid)?;
        Ok(markers)
    }
}

impl HydraulicMarkers {
    pub(in crate::physics::hydraulic_implicit) fn check(&self, world: &System) -> Option<()> {
        if self.joints.len() != world.joints.len() || self.lengths.len() != world.hydraulics.len() {
            return None;
        }
        for (&length, m) in self.lengths.iter().zip(&world.hydraulics) {
            if !length.is_normal()
                || length <= 0.
                || (length - m.initial_length).abs() > 1e-10 * m.initial_length
            {
                return None;
            }
        }
        let mut rows = 0;
        for (&[a, b], &joint) in self.joints.iter().zip(&world.joints) {
            let (first, second, local_a, local_b) = match joint {
                Joint::Anchored {
                    a,
                    b,
                    local_a,
                    local_b,
                    ..
                }
                | Joint::Prismatic {
                    a,
                    b,
                    local_a,
                    local_b,
                    ..
                } => (a, b, local_a, local_b),
                _ => return None,
            };
            let fixed_a = world.bodies.get(first)?.fixed;
            let fixed_b = world.bodies.get(second)?.fixed;
            if first == second
                || (fixed_a && fixed_b)
                || !local_a.is_finite()
                || !local_b.is_finite()
                || !valid(a)
                || !valid(b)
                || (a.position - local_a).norm() > 1e-10
                || (b.position - local_b).norm() > 1e-10
            {
                return None;
            }
            rows += match direct(joint) {
                Joint::Prismatic {
                    axis_a, relative, ..
                } => {
                    // Both local marker rotations must reproduce the installed
                    // relative attitude and the positive slide direction on A.
                    if !axis_a.is_finite()
                        || (basis(a.rotation).columns()[2] - axis_a).norm() > 1e-10
                        || !relative.is_finite()
                        || (product(a.rotation, b.rotation.conjugate()) - relative).norm() > 1e-10
                    {
                        return None;
                    }
                    5
                }
                Joint::Anchored {
                    rotation: Rotation::Free,
                    ..
                } => 3,
                Joint::Anchored {
                    rotation: Rotation::Hinge { axis_a, axis_b },
                    ..
                } => {
                    if !axis_a.is_finite()
                        || !axis_b.is_finite()
                        || (basis(a.rotation).columns()[2] - axis_a).norm() > 1e-10
                        || (basis(b.rotation).columns()[2] - axis_b).norm() > 1e-10
                    {
                        return None;
                    }
                    5
                }
                _ => return None,
            };
        }
        (rows <= MAX_ROWS).then_some(())
    }
}

// ChLinkLock::UpdateCqw converts from quaternion derivatives only after
// combining the marker and gap terms in the four-column Jacobian.
fn local_rates(first: Matrix34, second: Option<Matrix34>, rates: Matrix34) -> [Vec3; 3] {
    let mut cq = first;
    if let Some(second) = second {
        for (x, y) in
            cq.0.iter_mut()
                .flatten()
                .zip(second.0.into_iter().flatten())
        {
            *x += y;
        }
    }
    (cq * rates.transpose())
        .0
        .map(|[x, y, z]| Vec3::new(x, y, z) * 0.25)
}

// Keep E1, E2 and E3 of the relative quaternion. The four-component
// rate Jacobians are projected onto the body-local angular rates by Gl.
fn angular_rates(left: Matrix44, right: Matrix44, rates: Matrix34) -> [Vec3; 3] {
    // ChLinkLock::UpdateState uses Eigen's pairwise four-term reduction
    // for the star matrices. Transform_Cq_to_Cqw then sums in order.
    let cols = right.transpose().0;
    let [_, x, y, z] = left.0;
    let jac =
        [x, y, z].map(|r| cols.map(|c| (r[0] * c[0] + r[1] * c[1]) + (r[2] * c[2] + r[3] * c[3])));
    local_rates(Matrix(jac), None, rates)
}

impl Anchors {
    pub(in crate::physics::hydraulic_implicit) fn refresh_markers(
        &mut self,
        joints: &[Joint],
        bodies: &[Body],
        markers: &HydraulicMarkers,
    ) -> Option<()> {
        self.rows.clear();
        self.marker_order = true;
        for (&joint, &[p, q]) in joints.iter().zip(&markers.joints) {
            // ChLinkLock uses the second marker as its reference frame.
            let (a, b, p, q, lock_axes) = match direct(joint) {
                Joint::Anchored {
                    a,
                    b,
                    rotation: Rotation::Hinge { .. },
                    ..
                } => (a, b, p, q, 0),
                Joint::Anchored {
                    a,
                    b,
                    rotation: Rotation::Free,
                    ..
                } => (a, b, p, q, 3),
                Joint::Prismatic { a, b, .. } => (b, a, q, p, 2),
                _ => return None,
            };
            let first = bodies.get(a)?;
            let second = bodies.get(b)?;
            if a == b || (first.fixed && second.fixed) {
                return None;
            }
            let qa = rotation(first);
            let qb = rotation(second);
            let ra = basis(qa);
            let rb = basis(qb);
            let delta = position(first, p.position) - position(second, q.position);
            if !delta.is_finite() {
                return None;
            }
            let mut add = |linear: Vec3, spin_a: Vec3, spin_b: Vec3, gap: f64| {
                self.rows.push(Row {
                    bodies: [a, b],
                    jac: [
                        Rates {
                            linear,
                            spin: spin_a,
                        },
                        Rates {
                            linear: -linear,
                            spin: spin_b,
                        },
                    ],
                    gap,
                })
            };
            if lock_axes > 0 {
                let m2 = basis(q.rotation).transpose();
                let c = multiply(m2, rb.transpose());
                let d = rb.transpose() * delta;
                let gap = m2 * d;
                let ga = gl(qa);
                let gb = gl(qb);
                let ja = local_rates(
                    multiply(multiply(multiply(c, ra), star33(p.position)), ga),
                    None,
                    ga,
                );
                let jb = local_rates(
                    multiply(multiply(multiply(c, rb), star33(q.position)), gb),
                    Some(multiply(multiply(m2, star33(d)), gb)),
                    gb,
                );
                for (i, x) in [gap.x, gap.y, gap.z]
                    .into_iter()
                    .take(lock_axes)
                    .enumerate()
                {
                    let [l, m, n] = c.0[i];
                    add(Vec3::new(l, m, n), -ja[i], jb[i], x);
                }
                if lock_axes == 2 {
                    let u = q.rotation.conjugate();
                    let v = qb.conjugate();
                    let w = product(qa, p.rotation);
                    let relative = product(u, product(v, w));
                    let sa = angular_rates(
                        star44(product(u, v)),
                        star44(p.rotation).semi_transpose(),
                        ga,
                    );
                    let sb = angular_rates(star44(u), star44(w).semi_transpose().semi_negate(), gb);
                    for (i, x) in [relative.x, relative.y, relative.z].into_iter().enumerate() {
                        add(Vec3::ZERO, sa[i], sb[i], x);
                    }
                }
            } else {
                let ja = (ra * star33(p.position)).transpose().columns();
                let jb = (rb * star33(q.position)).transpose().columns();
                for (i, n) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                    add(-n, ja[i], -jb[i], -delta.dot(n));
                }
                let x = basis(product(qa, p.rotation)).columns();
                let z = basis(product(qb, q.rotation)).columns()[2];
                let b = (rb * star33(basis(q.rotation).columns()[2])).transpose();
                for (local, axis) in basis(p.rotation).columns().into_iter().zip(x).take(2) {
                    let a = (ra * star33(local)).transpose();
                    add(Vec3::ZERO, -(a * z), -(b * axis), axis.dot(z));
                }
            }
        }
        self.forces.resize(self.rows.len(), 0.);
        Some(())
    }
}
