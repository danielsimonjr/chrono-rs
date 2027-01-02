//! Row multipliers and body loads of the joints that append their own rows.
//! Each joint reports the multiplier of every row it owns, divided by the
//! step (force per row), and the wrench that the rows apply to both bodies.
use super::{pair, perpendiculars, AnchorReaction, Joint, Rotation};
use crate::{
    math::{Vec3, Wrench},
    physics::Body,
    solver::Constraint,
};

/// Last step's row multipliers and loads of a joint with its own rows.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkReaction {
    /// Lagrange multiplier of each row, divided by the step, in the order
    /// of the C++ constraints. Newtons for a force row, newton-metres for a
    /// torque row. The wrench on body i of row r is J_i(r)^T * multiplier.
    pub multipliers: Vec<f64>,
    /// World loads on body A and body B. Each force acts at the joint
    /// anchor of its own body and each moment is reported about the anchor
    /// and about the mass center. The anchor and center are at the accepted pose.
    pub loads: [AnchorReaction; 2],
}

/// The multipliers of the rows of one joint, divided by the step.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum RowMultipliers {
    /// Of the rows that a step solves, see [crate::physics::ConstraintRow].
    Step(Vec<f64>),
    /// A guide's solved multipliers and world wrenches about the two mass centers.
    Guide {
        values: Vec<f64>,
        wrenches: Box<[Wrench; 2]>,
    },
    /// Of the rows of the compiled link, from a file of `ChCheckpoint`. A joint whose rows differ from the compiled
    /// ones keeps them until the next step, for the next file only.
    Compiled(Vec<f64>),
}

impl Default for RowMultipliers {
    fn default() -> Self {
        Self::Step(Vec::new())
    }
}

impl RowMultipliers {
    /// The values for the rows of a step; None for those of the compiled link.
    pub(crate) fn of_step(&self) -> Option<&[f64]> {
        match self {
            Self::Step(values) | Self::Guide { values, .. } => Some(values),
            Self::Compiled(_) => None,
        }
    }
}

/// Where the rows of one joint start in the constraint list.
#[derive(Clone, Copy)]
pub(super) struct LinkRows {
    pub index: usize,
    pub start: usize,
    pub count: usize,
}

impl Joint {
    pub(crate) fn reports_guide_output(self) -> bool {
        matches!(
            self,
            Self::Screw { .. }
                | Self::Slide {
                    marker_b: Some(_),
                    ..
                }
                | Self::RevolutePrismatic {
                    marker_b: Some(_),
                    ..
                }
        )
    }

    /// ChSystem::WriteOutput uses the rotating lock markers for spherical
    /// and revolute joints. Keep the compact solver's world basis here.
    pub(crate) fn compact_output_loads(
        self,
        bodies: &[Body],
        lambda: &[f64],
    ) -> Option<[AnchorReaction; 2]> {
        let Self::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation,
        } = self
        else {
            return None;
        };
        let (first, second) = pair(a, b, bodies)?;
        let [x, y, z, angular @ ..] = lambda else {
            return None;
        };
        let force = Vec3::new(*x, *y, *z);
        let couple = match (rotation, angular) {
            (Rotation::Free, []) => Vec3::ZERO,
            (Rotation::Hinge { axis_a, axis_b }, [u, v]) => {
                let axis = first.frame().rotation.rotate(axis_a.normalized());
                let other = second.frame().rotation.rotate(axis_b.normalized());
                let [p, q] = perpendiculars(axis);
                let transverse = p * *u + q * *v;
                // The two ChLinkLock tilt rows apply a couple perpendicular
                // to the sum of the marker Z axes. Retain the compact solver's
                // projection onto A's transverse plane. For unit axes the
                // sum dotted with A is half its squared length.
                let sum = axis + other;
                let squared = sum.dot(sum);
                if squared <= 4. * f64::EPSILON {
                    // Opposed axes do not determine the axial component.
                    transverse
                } else {
                    transverse - axis * (2. * transverse.dot(other - axis) / squared)
                }
            }
            (Rotation::Locked(_), [x, y, z]) => Vec3::new(*x, *y, *z),
            _ => return None,
        };
        let pa = first.point_to_world(local_a);
        let pb = second.point_to_world(local_b);
        // ChLinkLock reports the opposite wrench about marker B, with
        // the force acting at A. Only transport the reported moment.
        // The older locked rows retain their independent point loads.
        let moment_b = match rotation {
            Rotation::Free | Rotation::Hinge { .. } => couple + (pb - pa).cross(force),
            _ => couple,
        };
        Some([
            AnchorReaction::new(pa, first.position, force, -couple).ok()?,
            AnchorReaction::new(pb, second.position, -force, moment_b).ok()?,
        ])
    }

    /// Bodies and body-local anchors of a joint whose rows report a [LinkReaction].
    pub(super) fn link_mounts(self) -> Option<([usize; 2], [Vec3; 2])> {
        match self {
            Self::RevoluteTranslational { a, b, p1, p2, .. } => Some(([a, b], [p1, p2])),
            Self::Marker(link) => Some(([link.a, link.b], [link.p1, link.p2])),
            Self::MotionImposed(link) => Some(([link.a, link.b], [link.p1, link.p2])),
            Self::RotationSpeed(link) => {
                Some(([link.mate.a, link.mate.b], [link.mate.p1, link.mate.p2]))
            }
            Self::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation,
            } if rotation.reports_multipliers() => Some(([a, b], [local_a, local_b])),
            _ => None,
        }
    }
}

/// `constraints` holds the rows of all joints. Apply the transpose of the row Jacobians to both bodies. Translations
/// are in world axes and rotations in the principal axes at the start of
/// the step, so the torque rotates with that incoming orientation.
pub(super) fn reaction(
    rows: LinkRows,
    joint: Joint,
    previous: &[Body],
    bodies: &[Body],
    constraints: &[Constraint],
    dt: f64,
) -> Result<[AnchorReaction; 2], ()> {
    let (ids, local) = joint.link_mounts().ok_or(())?;
    let [a, b] = ids;
    let wrenches = world_wrenches(
        ids,
        previous,
        &constraints[rows.start..rows.start + rows.count],
        dt,
    )
    .ok_or(())?;
    let load = |side: usize, id: usize| {
        let center = bodies[id].position;
        let anchor = bodies[id].point_to_world(local[side]);
        let Wrench { force, torque } = wrenches[side];
        let about_anchor = torque - (anchor - center).cross(force);
        AnchorReaction::new(anchor, center, force, about_anchor)
    };
    Ok([load(0, a)?, load(1, b)?])
}

/// Apply the solved Jacobians to both bodies before changing the output axes.
pub(super) fn world_wrenches(
    ids: [usize; 2],
    previous: &[Body],
    rows: &[Constraint],
    dt: f64,
) -> Option<[Wrench; 2]> {
    let (a, b) = pair(ids[0], ids[1], previous)?;
    let mut force = [Vec3::ZERO; 2];
    let mut torque = [Vec3::ZERO; 2];
    for row in rows {
        let multiplier = row.lambda / dt;
        for &(slot, value) in row.jacobian() {
            let Some(side) = ids.iter().position(|&id| id == slot / 6) else {
                continue;
            };
            let part = value * multiplier;
            match slot % 6 {
                0 => force[side].x += part,
                1 => force[side].y += part,
                2 => force[side].z += part,
                3 => torque[side].x += part,
                4 => torque[side].y += part,
                _ => torque[side].z += part,
            }
        }
    }
    Some(std::array::from_fn(|side| Wrench {
        force: force[side],
        torque: [a, b][side].frame().rotation.rotate(torque[side]),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::{Frame, Quat},
        physics::System,
    };

    const DT: f64 = 1e-3;

    fn link(kind: usize, bodies: &[Body]) -> Joint {
        let turn = Quat::from_axis_angle(Vec3::new(1., 2., 0.).normalized(), 0.3);
        let frame = Frame::new(Vec3::X * 1.5, turn);
        match kind {
            0 => Joint::mate(1, 2, frame, frame, [true; 6], bodies),
            1 => Joint::mate(
                1,
                2,
                frame,
                frame,
                [true, true, true, true, true, false],
                bodies,
            ),
            2 => Joint::revolute_translational(1, 2, frame, 0.2, bodies),
            4 => Joint::weld_at(1, 2, frame.position, bodies),
            5 => Joint::lock_spherical(1, 2, frame.position, bodies),
            6 => Joint::lock_revolute(1, 2, frame, bodies),
            _ => {
                let pin = Frame::new(frame.position + turn.rotate(Vec3::X * 0.101), turn);
                Joint::clearance(1, 2, pin, frame, 0.1, bodies)
            }
        }
        .unwrap()
    }

    /// A link behind other joints reads its own rows: its load moves the bodies that hang on it, in every joint order.
    #[test]
    fn the_load_of_a_link_does_not_depend_on_the_joint_order() {
        for kind in 0..7 {
            for place in 0..3 {
                let mut world = System::new(Vec3::new(1., 2., -9.81));
                for i in 0..4 {
                    let mut body = Body::new(1. + i as f64, Vec3::X * i as f64).unwrap();
                    body.fixed = i == 0;
                    world.add_body(body);
                }
                let hinge = Joint::revolute(0, 1, Vec3::X * 0.5, Vec3::Y, world.bodies()).unwrap();
                let weld = Joint::weld(2, 3, world.bodies()).unwrap();
                let link = link(kind, world.bodies());
                world.joints = vec![hinge, weld];
                world.joints.insert(place, link);
                world.step(DT).unwrap();
                let need = [2, 3].map(|i| {
                    let body = world.body(i).unwrap();
                    (body.velocity / DT - Vec3::new(1., 2., -9.81)) * (1. + i as f64)
                });
                let reaction = world.link_reaction(place).unwrap();
                let gap = reaction.loads[1].force - need[0] - need[1];
                // The lock joints map their multipliers through the Jacobians of the end pose, as GetReaction2 of
                // ChLinkLockLock and ChLinkLockSpherical does; the momentum of the step went through those of the
                // start pose, so the two differ by the turn of the step (2.4e-6 of the load here).
                let bound = if kind >= 4 {
                    1e-5 * reaction.loads[1].force.norm()
                } else {
                    1e-6
                };
                assert!(gap.norm() < bound, "{kind} {place}: {gap:?}");
                assert!(reaction.loads[1].force.norm() > 1., "{kind} {place}");
            }
        }
    }
}
