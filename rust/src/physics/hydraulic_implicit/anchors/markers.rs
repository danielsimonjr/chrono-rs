//! Absolute marker placement and frame-based Jacobians for the complete
//! linearized hydraulic descriptor. Preserve the arithmetic of ChFrame,
//! ChLinkRevolute and ChLinkLock spherical and prismatic constraints.
use super::super::{linearized::product, Error, System};
use super::{direct, Anchors, Body, Joint, Rates, Rotation, Row, Vec3, MAX_ROWS};
use crate::{
    joints::{
        contact::rotation,
        lock::{cqw_row, lock_jacobians},
    },
    math::{Frame, Quat},
    mbd_matrix::{gl, star33, Matrix, Matrix33},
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
                let jac = lock_jacobians(
                    [(p.position, p.rotation), (q.position, q.rotation)],
                    (first.position, qa),
                    (second.position, qb),
                    None,
                );
                if !jac.rel_pos.is_finite() {
                    return None;
                }
                let (ga, gb) = (gl(qa).0, gl(qb).0);
                let t = jac.rel_pos;
                let r = jac.rel_rot;
                let gaps = [t.x, t.y, t.z, r.w, r.x, r.y, r.z];
                // A prismatic lock permits Z translation and constrains the
                // three imaginary components of the relative quaternion.
                let rows: &[usize] = if lock_axes == 2 {
                    &[0, 1, 4, 5, 6]
                } else {
                    &[0, 1, 2]
                };
                for &i in rows {
                    let [x, y, z, ax, ay, az] = cqw_row(&jac.cq1[i], &ga);
                    let [_, _, _, bx, by, bz] = cqw_row(&jac.cq2[i], &gb);
                    add(
                        Vec3::new(x, y, z),
                        Vec3::new(ax, ay, az),
                        Vec3::new(bx, by, bz),
                        gaps[i],
                    );
                }
            } else {
                let ra = basis(qa);
                let rb = basis(qb);
                let delta = position(first, p.position) - position(second, q.position);
                if !delta.is_finite() {
                    return None;
                }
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rotation::quat_from_angle_axis;

    #[test]
    fn hydraulic_marker_rows_match_the_compiled_lock_blocks() {
        // Cases 1 and 5 of src/tests/rust/link-lock.sh. The two different
        // world frames make the second body's gap moment observable.
        let quat = |a, v: Vec3| quat_from_angle_axis(a, v.normalized()).unwrap();
        let mut first = Body::new(1., Vec3::new(0.3, -0.2, 0.5)).unwrap();
        first.orientation = quat(0.7, Vec3::new(1., 2., 3.));
        let mut second = Body::new(1., Vec3::new(1.1, 0.4, -0.3)).unwrap();
        second.orientation = quat(1.1, Vec3::new(-2., 1., 0.5));
        let p = local(
            &first,
            Frame::new(Vec3::new(0.7, 0.1, 0.2), quat(0.4, Vec3::new(0., 0.6, 0.8))),
        );
        let q = local(
            &second,
            Frame::new(
                Vec3::new(0.75, 0.05, 0.1),
                quat(-0.3, Vec3::new(0.8, 0., 0.6)),
            ),
        );
        let qa = first.orientation;
        let qb = second.orientation;
        let jac = lock_jacobians(
            [(p.position, p.rotation), (q.position, q.rotation)],
            (first.position, qa),
            (second.position, qb),
            None,
        );
        // Bring the two attachment points together without changing either
        // lever arm. The second Cq block then loses only its gap term.
        let shift = position(&second, q.position) - position(&first, p.position);
        let closed = lock_jacobians(
            [(p.position, p.rotation), (q.position, q.rotation)],
            (first.position + shift, qa),
            (second.position, qb),
            None,
        );
        assert!(closed.rel_pos.norm() < 1e-14);
        assert_eq!(closed.cq1, jac.cq1);
        let open_spin = cqw_row(&jac.cq2[1], &gl(qb).0);
        let closed_spin = cqw_row(&closed.cq2[1], &gl(qb).0);
        assert!((open_spin[3] - closed_spin[3]).abs() > 1e-3);
        let spherical = Joint::Anchored {
            a: 0,
            b: 1,
            local_a: p.position,
            local_b: q.position,
            rotation: Rotation::Free,
        };
        // In the hydraulic prismatic API the guide (C++ body 2) comes first.
        let slider = Joint::Prismatic {
            a: 1,
            b: 0,
            local_a: q.position,
            local_b: p.position,
            axis_a: basis(q.rotation).columns()[2],
            relative: product(q.rotation, p.rotation.conjugate()),
        };
        let markers = HydraulicMarkers {
            joints: vec![[p, q], [q, p]],
            lengths: vec![],
        };
        let mut anchors = Anchors::default();
        anchors
            .refresh_markers(&[spherical, slider], &[first, second], &markers)
            .unwrap();
        assert_eq!(anchors.rows.len(), 8);
        let mut seen = [false; 8];
        for line in include_str!("../../../../tests/link-lock.csv")
            .lines()
            .filter(|line| line.starts_with("1,1,") || line.starts_with("1,5,"))
        {
            let values: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            assert_eq!(values.len(), 34);
            let index = values[2] as usize + if values[1] == 1. { 0 } else { 3 };
            assert!(!seen[index]);
            seen[index] = true;
            let row = &anchors.rows[index];
            let component = [0, 1, 2, 0, 1, 4, 5, 6][index];
            assert_eq!(row.bodies, [0, 1]);
            assert!((row.gap - values[3]).abs() < 1e-12);
            for (side, (cq, rot)) in [(&jac.cq1[component], qa), (&jac.cq2[component], qb)]
                .into_iter()
                .enumerate()
            {
                let converted = cqw_row(cq, &gl(rot).0);
                let Rates { linear: v, spin: w } = row.jac[side];
                let actual = [v.x, v.y, v.z, w.x, w.y, w.z];
                assert_eq!(actual, converted);
                for (i, &x) in cq.iter().enumerate() {
                    assert!((x - values[8 + 7 * side + i]).abs() < 1e-12);
                }
                for (i, &x) in actual.iter().enumerate() {
                    assert!((x - values[22 + 6 * side + i]).abs() < 1e-12);
                }
            }
        }
        assert_eq!(seen, [true; 8]);
    }
}
