//! Position rows of the ChLinkLock classes that re-place marker 2 at every
//! update. Marker 1 sits at a point of body A. Marker 2 sits at a point of
//! body B and carries the master axes. Each active row is
//! `C = n_i . (P - Q) - delta_i` with `n_i` the world direction of marker 2
//! axis i. The Jacobian is the one of ChLinkLock::UpdateState, which treats
//! the marker as rigid on its body at the instant of the update.
//! C++ body 1 is A and C++ body 2 is B (the joint solver of the older lock
//! joints names them the other way round).
use super::{components, pair, row, Joint};
use crate::{math::Vec3, physics::Body, shaft::MotorFunction, solver::Constraint};

/// How marker 2 is aimed and what the imposed relative position is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MarkerRule {
    /// ChLinkLockLinActuator. Marker 2 aims its X axis at marker 1. The
    /// separation along X is `law(t) + offset`, so the link is a rod of
    /// length `law(t) + offset` with the end speed `law'(t)`.
    Actuator { law: MotorFunction, offset: f64 },
}

/// Marker pair of a ChLinkLock subclass with imposed relative position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MarkerLink {
    pub(super) a: usize,
    pub(super) b: usize,
    pub(super) p1: Vec3,
    pub(super) p2: Vec3,
    pub(super) mask: [bool; 3],
    pub(super) rule: MarkerRule,
}

impl MarkerLink {
    pub(super) fn valid(&self) -> bool {
        let rule_ok = match self.rule {
            MarkerRule::Actuator { law, offset } => {
                self.mask == [true, false, false] && offset.is_finite() && law.sample(0.).is_some()
            }
        };
        rule_ok && self.p1.is_finite() && self.p2.is_finite()
    }
}

impl Joint {
    /// ChLinkLockLinActuator. Marker 1 is the world point `point_a` on body
    /// A and marker 2 is `point_b` on body B. The distance between the two
    /// markers follows `law(t) + offset` in metres, with `t` the simulation
    /// time at the start of the step. C++ defaults the offset to 0.1 m.
    /// The offset must keep the distance positive: at distance zero the
    /// aim direction is +X, as in Chrono.
    pub fn lin_actuator(
        a: usize,
        b: usize,
        point_a: Vec3,
        point_b: Vec3,
        law: MotorFunction,
        offset: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let link = MarkerLink {
            a,
            b,
            p1: first.point_to_local(point_a),
            p2: second.point_to_local(point_b),
            mask: [true, false, false],
            rule: MarkerRule::Actuator { law, offset },
        };
        link.valid().then_some(Self::Marker(link))
    }
}

/// Rows in the order of the C++ mask: X, Y, Z. `time` is the simulation time
/// at the start of the step and `speed` the per-row recovery clamp in m/s.
pub(super) fn append(
    link: MarkerLink,
    previous: &[Body],
    time: f64,
    dt: f64,
    speed: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    if !link.valid() {
        return Err(());
    }
    let (first, second) = pair(link.a, link.b, previous).ok_or(())?;
    let (qa, qb) = (first.frame().rotation, second.frame().rotation);
    let r1 = qa.rotate(link.p1);
    let r2 = qb.rotate(link.p2);
    let d = (first.position + r1) - (second.position + r2);
    // Marker 2 axes in world coordinates, imposed position and its rate.
    let (axes, delta, rate) = match link.rule {
        MarkerRule::Actuator { law, offset } => {
            // Only X is active. Y and Z of C++ depend on the previous marker
            // orientation, but they never enter the X row.
            let x = d.normalized();
            let [value, rate] = law.sample(time).ok_or(())?;
            (
                [x, Vec3::ZERO, Vec3::ZERO],
                [value + offset, 0., 0.],
                [rate, 0., 0.],
            )
        }
    };
    for i in 0..3 {
        if !link.mask[i] {
            continue;
        }
        let n = axes[i];
        let mut jac = row(link.a, n);
        jac.extend(components(
            6 * link.a + 3,
            qa.conjugate().rotate(r1.cross(n)),
        ));
        jac.extend(row(link.b, -n));
        jac.extend(components(
            6 * link.b + 3,
            qb.conjugate().rotate(-(r2 + d).cross(n)),
        ));
        // C is clamped alone. The prescribed rate (Ct) is added afterwards.
        let bias = ((d.dot(n) - delta[i]) / dt).clamp(-speed, speed) - rate[i];
        if !bias.is_finite() {
            return Err(());
        }
        constraints.push(Constraint::bilateral(jac, bias));
    }
    Ok(())
}
