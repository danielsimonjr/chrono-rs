//! ChLinkRevoluteTranslational: a revolute pivot on body A joined by a
//! rigid connector of fixed length to a point that slides on a line fixed
//! to body B. The four rows follow src/chrono/physics/ChLinkRevoluteTranslational.cpp.
use super::{components, pair, row, Joint};
use crate::{
    math::{Frame, Vec3},
    physics::Body,
    solver::Constraint,
};

fn unit(v: Vec3) -> Option<Vec3> {
    (v.is_finite() && v.norm() >= f64::MIN_POSITIVE).then(|| v.normalized())
}

/// A row: the violation, the direction of the translation of B (that of A is its opposite), and the rotations of A and B
/// in their own axes.
type SliderRow = (f64, Option<Vec3>, Vec3, Vec3);

impl Joint {
    /// ChLinkRevoluteTranslational from one world frame. Frame Z is the
    /// revolute axis on A, frame X is the connector and frame Y completes
    /// the two guide directions on B. The pivot on A is the frame origin
    /// and the point on B lies `distance` metres along frame X. The distance
    /// is in metres and may be negative.
    pub fn revolute_translational(
        a: usize,
        b: usize,
        frame: Frame,
        distance: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        let q = frame.rotation;
        if !q.is_finite() || q.norm() < f64::MIN_POSITIVE || !distance.is_finite() {
            return None;
        }
        let q = q.normalized();
        let (x, y, z) = (q.rotate(Vec3::X), q.rotate(Vec3::Y), q.rotate(Vec3::Z));
        Self::revolute_translational_at(
            a,
            b,
            frame.position,
            z,
            frame.position + x * distance,
            x,
            y,
            Some(distance),
            bodies,
        )
    }

    /// ChLinkRevoluteTranslational from world-space points and directions.
    /// `pivot` and `axis_z` are the revolute pivot and axis on A. `point`,
    /// `dir_x` and `dir_y` are the slider point and the two guide directions
    /// on B. A `None` distance keeps the initial separation along `dir_x`.
    /// The three directions need not be perpendicular, as in C++. Each
    /// is normalised. The row residuals measure the real directions.
    #[allow(clippy::too_many_arguments)]
    pub fn revolute_translational_at(
        a: usize,
        b: usize,
        pivot: Vec3,
        axis_z: Vec3,
        point: Vec3,
        dir_x: Vec3,
        dir_y: Vec3,
        distance: Option<f64>,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let (z1, x2, y2) = (unit(axis_z)?, unit(dir_x)?, unit(dir_y)?);
        let distance = distance.unwrap_or_else(|| (point - pivot).dot(x2));
        if !pivot.is_finite() || !point.is_finite() || !distance.is_finite() {
            return None;
        }
        let joint = Self::RevoluteTranslational {
            a,
            b,
            p1: first.point_to_local(pivot),
            z1: first.direction_to_local(z1),
            p2: second.point_to_local(point),
            x2: second.direction_to_local(x2),
            y2: second.direction_to_local(y2),
            distance,
        };
        joint.rev_trans_valid().then_some(joint)
    }

    pub(super) fn rev_trans_valid(self) -> bool {
        let Self::RevoluteTranslational {
            p1,
            z1,
            p2,
            x2,
            y2,
            distance,
            ..
        } = self
        else {
            return false;
        };
        [p1, p2].iter().all(|v| v.is_finite())
            && [z1, x2, y2]
                .iter()
                .all(|v| v.is_finite() && (v.norm() - 1.).abs() <= 1e-10)
            && distance.is_finite()
    }
}

/// The rows par1, par2, dot and dist of `Update` for the points on both bodies, the directions Z1 on A and X2 and Y2 on
/// B, and the frames of the bodies.
pub(super) fn slider_rows(
    [p1, p2]: [Vec3; 2],
    [z1, x2, y2]: [Vec3; 3],
    distance: f64,
    [first, second]: [Frame; 2],
) -> [SliderRow; 4] {
    let (qa, qb) = (first.rotation, second.rotation);
    let p1_abs = first.position + qa.rotate(p1);
    let p2_abs = second.position + qb.rotate(p2);
    let z1_abs = qa.rotate(z1);
    let x2_abs = qb.rotate(x2);
    let y2_abs = qb.rotate(y2);
    let d12 = p2_abs - p1_abs;
    let z1_in_b = qb.conjugate().rotate(z1_abs);
    let x2_in_a = qa.conjugate().rotate(x2_abs);
    let y2_in_a = qa.conjugate().rotate(y2_abs);
    let d12_in_a = qa.conjugate().rotate(d12);
    let d12_in_b = qb.conjugate().rotate(d12);
    // (violation, translation direction on B, rotation on A, rotation on B)
    [
        (
            z1_abs.dot(x2_abs),
            None,
            z1.cross(x2_in_a),
            x2.cross(z1_in_b),
        ),
        (
            z1_abs.dot(y2_abs),
            None,
            z1.cross(y2_in_a),
            y2.cross(z1_in_b),
        ),
        (
            d12.dot(z1_abs),
            Some(z1_abs),
            z1.cross(d12_in_a) - p1.cross(z1),
            p2.cross(z1_in_b),
        ),
        (
            d12.dot(x2_abs) - distance,
            Some(x2_abs),
            -p1.cross(x2_in_a),
            x2.cross(d12_in_b) + p2.cross(x2),
        ),
    ]
}

/// The four rows in the order of the C++ constraints: par1, par2, dot, dist.
/// `speed` is the largest correction rate in m/s (or rad/s) of each row.
pub(super) fn append(
    joint: Joint,
    previous: &[Body],
    dt: f64,
    speed: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let Joint::RevoluteTranslational {
        a,
        b,
        p1,
        z1,
        p2,
        x2,
        y2,
        distance,
    } = joint
    else {
        return Err(());
    };
    if !joint.rev_trans_valid() {
        return Err(());
    }
    let (first, second) = pair(a, b, previous).ok_or(())?;
    let rows = slider_rows(
        [p1, p2],
        [z1, x2, y2],
        distance,
        [first.frame(), second.frame()],
    );
    for (violation, direction, angular_a, angular_b) in rows {
        let mut jac = Vec::with_capacity(12);
        if let Some(n) = direction {
            jac.extend(row(a, -n));
            jac.extend(row(b, n));
        }
        jac.extend(components(6 * a + 3, angular_a));
        jac.extend(components(6 * b + 3, angular_b));
        let bias = (violation / dt).clamp(-speed, speed);
        if !bias.is_finite() {
            return Err(());
        }
        constraints.push(Constraint::bilateral(jac, bias));
    }
    Ok(())
}
