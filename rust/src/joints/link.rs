//! Row multipliers and body loads of the joints that append their own rows.
//! Each joint reports the multiplier of every row it owns, divided by the
//! step (force per row), and the wrench that the rows apply to both bodies.
use super::{pair, AnchorReaction, Joint};
use crate::{math::Vec3, physics::Body, solver::Constraint};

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

/// Where the rows of one joint start in the constraint list.
#[derive(Clone, Copy)]
pub(super) struct LinkRows {
    pub index: usize,
    pub start: usize,
    pub count: usize,
}

impl Joint {
    /// Bodies and body-local anchors of a joint whose rows report a [LinkReaction].
    pub(super) fn link_mounts(self) -> Option<([usize; 2], [Vec3; 2])> {
        match self {
            Self::RevoluteTranslational { a, b, p1, p2, .. } => Some(([a, b], [p1, p2])),
            Self::Marker(link) => Some(([link.a, link.b], [link.p1, link.p2])),
            Self::MotionImposed(link) => Some(([link.a, link.b], [link.p1, link.p2])),
            _ => None,
        }
    }
}

/// Apply the transpose of the row Jacobians to both bodies. Translations
/// are in world axes and rotations in the principal axes at the start of
/// the step, so the torque rotates with that incoming orientation.
pub(super) fn reaction(
    rows: LinkRows,
    joint: Joint,
    previous: &[Body],
    bodies: &[Body],
    constraints: &[Constraint],
    dt: f64,
) -> Result<LinkReaction, ()> {
    let ([a, b], local) = joint.link_mounts().ok_or(())?;
    pair(a, b, previous).ok_or(())?;
    let mut force = [Vec3::ZERO; 2];
    let mut torque = [Vec3::ZERO; 2];
    let mut multipliers = Vec::with_capacity(rows.count);
    for row in &constraints[rows.start..rows.start + rows.count] {
        let multiplier = row.lambda / dt;
        multipliers.push(multiplier);
        for &(slot, value) in row.jacobian() {
            let Some(side) = [a, b].iter().position(|&id| id == slot / 6) else {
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
    let load = |side: usize, id: usize| {
        let center = bodies[id].position;
        let anchor = bodies[id].point_to_world(local[side]);
        let about_center = previous[id].frame().rotation.rotate(torque[side]);
        let about_anchor = about_center - (anchor - center).cross(force[side]);
        AnchorReaction::new(anchor, center, force[side], about_anchor)
    };
    Ok(LinkReaction {
        multipliers,
        loads: [load(0, a)?, load(1, b)?],
    })
}
