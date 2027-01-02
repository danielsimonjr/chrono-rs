//! Non-smooth contact rows following ChContactNSC. The friction solver
//! bounds sliding, rolling and spinning by the unilateral normal impulse.

use super::{components, pair, perpendiculars};
use crate::{
    math::{Quat, Vec3},
    physics::{
        contact_material::CompositeNsc, Body, ContactCompliance, ContactLoad, ContactResistance,
        Hit, Nsc,
    },
    solver::Constraint,
};

// The quaternion that ChBody stores: the raw product of the last step, or the
// quaternion supplied by the caller as given (ChFrame::SetRot does not
// normalize it), so that a pose a few ulps off unit integrates as compiled.
// A quaternion further than 1e-12 from unit is normalized.
pub(crate) fn rotation(body: &Body) -> Quat {
    if let Some(q) = body.raw_quaternion() {
        return q;
    }
    let q = body.orientation;
    if (q.norm() - 1.).abs() <= 1e-12 {
        q
    } else {
        q.normalized()
    }
}

// ChFrameMoving::SetAngVelParent forms the quaternion derivative before
// GetAngVelLocal applies Gl. Keep the order of ChQuaternion::Cross and
// the sequential Gl reduction, since BB can change iterates on a one-ulp shift.
pub(crate) fn local_spin(body: &Body, spin: Vec3) -> Vec3 {
    if spin == body.angular_velocity {
        if let Some((q, derivative)) = body.rotation_state() {
            return local_rate(q, derivative);
        }
    }
    local_from_parent(rotation(body), spin)
}

fn local_from_parent(q: Quat, spin: Vec3) -> Vec3 {
    let Quat { w, x, y, z } = q;
    let Vec3 { x: a, y: b, z: c } = spin;
    let dw = 0.5 * (-a * x - b * y - c * z);
    let dx = 0.5 * (a * w - c * y + b * z);
    let dy = 0.5 * (b * w + c * x - a * z);
    let dz = 0.5 * (c * w - b * x + a * y);
    local_rate(q, Quat::new(dw, dx, dy, dz))
}

fn local_rate(q: Quat, derivative: Quat) -> Vec3 {
    let Quat { w, x, y, z } = q;
    let Quat {
        w: dw,
        x: dx,
        y: dy,
        z: dz,
    } = derivative;
    2. * Vec3::new(
        -x * dw + w * dx + z * dy - y * dz,
        -y * dw - z * dx + w * dy + x * dz,
        -z * dw + y * dx - x * dy + w * dz,
    )
}

// IntStateIncrement then IntStateScatter. Form the rotation increment
// from a local rotation vector. Scatter angular velocity at the updated
// attitude via SetAngVelLocal and GetAngVelParent.
pub(crate) fn scatter(body: &mut Body, q: Quat, omega: Vec3, dt: f64) {
    let v = omega * dt;
    let theta2 = v.norm_squared();
    let (r, k) = if theta2 > 1e-30 {
        let theta = if theta2.is_finite() {
            theta2.sqrt()
        } else {
            v.norm()
        };
        let (s, c) = crate::math::increment_sin_cos(theta * 0.5);
        (c, s / theta)
    } else {
        (1., 0.5)
    };
    let Vec3 { x: i, y: j, z: l } = v * k;
    let Quat { w, x, y, z } = q;
    let next = Quat::new(
        w * r - x * i - y * j - z * l,
        w * i + x * r - z * j + y * l,
        w * j + y * r + z * i - x * l,
        w * l + z * r - y * i + x * j,
    );
    let Quat { w, x, y, z } = next;
    let Vec3 { x: a, y: b, z: c } = omega;
    let dw = 0.5 * (-x * a - y * b - z * c);
    let dx = 0.5 * (w * a - z * b + y * c);
    let dy = 0.5 * (w * b + z * a - x * c);
    let dz = 0.5 * (w * c - y * a + x * b);
    let derivative = Quat::new(dw, dx, dy, dz);
    body.orientation = next.normalized();
    body.angular_velocity = parent_rate(next, derivative);
    body.rotation_state = Some((next, Some(derivative)));
}

fn parent_rate(q: Quat, derivative: Quat) -> Vec3 {
    let Quat { w, x, y, z } = q;
    let Quat {
        w: dw,
        x: dx,
        y: dy,
        z: dz,
    } = derivative;
    2. * Vec3::new(
        -x * dw + w * dx - z * dy + y * dz,
        -y * dw + z * dx + w * dy - x * dz,
        -z * dw - y * dx + x * dy + w * dz,
    )
}

impl Body {
    // ChTimestepperEulerImplicitLinearized assembles the local momentum
    // before applying inverse inertia. A world-space round trip here changes
    // which iterate the contact solver retains near its iteration limit.
    pub(crate) fn free_contact_spin(&self, spin: Vec3, mut torque: Vec3, dt: f64) -> Vec3 {
        let w = local_spin(self, spin);
        let i = self.inertia;
        let momentum = Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z);
        if self.use_gyro_torque {
            torque -= w.cross(momentum);
        }
        let t = momentum + dt * torque;
        Vec3::new(t.x * i.x.recip(), t.y * i.y.recip(), t.z * i.z.recip())
    }

    /// A fixed body can become free again before the next step. A checkpoint
    /// keeps the same rotation it would use after that transition.
    pub(crate) fn retained_rotation(&self) -> Option<(Quat, Option<Quat>)> {
        let (q, derivative) = self.rotation_state?;
        ((q.norm() - 1.).abs() <= 1e-12
            && (self.orientation == q.normalized() || self.orientation == q))
            .then_some(())?;
        let Some(d) = derivative else {
            return Some((q, None));
        };
        let norm = d.norm();
        let dot = q.w * d.w + q.vector().dot(d.vector());
        (norm.is_finite() && dot.abs() <= 1e-12 * norm).then_some(())?;
        Some((q, (self.angular_velocity == parent_rate(q, d)).then_some(d)))
    }

    pub(crate) fn rotation_state(&self) -> Option<(Quat, Quat)> {
        if self.fixed {
            return None;
        }
        let (q, derivative) = self.retained_rotation()?;
        Some((q, derivative?))
    }

    /// ChFrameMoving::SetAngVelParent changes the derivative without
    /// normalizing the quaternion stored by ChBody.
    pub(crate) fn raw_quaternion(&self) -> Option<Quat> {
        if self.fixed {
            return None;
        }
        Some(self.retained_rotation()?.0)
    }

    pub(crate) fn continue_rotation(&self, next: &mut Body, dt: f64) {
        if self.fixed {
            return;
        }
        if let Some((q, derivative)) = self.retained_rotation() {
            // Recompute a stale derivative at q from the edited spin, even
            // for a stopped body. The next contact needs the raw product.
            let spin = match derivative {
                Some(d) => local_rate(q, d),
                None => local_from_parent(q, self.angular_velocity),
            };
            scatter(next, q, spin, dt);
        } else if self.mesh.is_some() && self.angular_velocity != Vec3::ZERO {
            // Initialize qdot before the first impact of a spinning mesh.
            scatter(
                next,
                rotation(self),
                local_spin(self, self.angular_velocity),
                dt,
            );
        }
    }
}

// ChContact sets the contact plane from the normal and global Y.
fn axes(n: Vec3, coupled: bool) -> [Vec3; 3] {
    if !coupled {
        let [u, v] = perpendiculars(n);
        return [n, u, v];
    }
    crate::math::contact_axes(n)
}

// Rows of ChMatrix33::SetFromQuaternion for a world-to-body rotation.
fn local_rows(q: Quat) -> [Vec3; 3] {
    let Quat { w, x, y, z } = q;
    [
        Vec3::new(
            2. * (w * w + x * x) - 1.,
            2. * (x * y - w * z),
            2. * (x * z + w * y),
        ),
        Vec3::new(
            2. * (x * y + w * z),
            2. * (w * w + y * y) - 1.,
            2. * (y * z - w * x),
        ),
        Vec3::new(
            2. * (x * z - w * y),
            2. * (y * z + w * x),
            2. * (w * w + z * z) - 1.,
        ),
    ]
}

// ChBody::ComputeJacobianForContactPart explicitly rotates both vectors
// before crossing them, using a left-to-right sum for each projection.
pub(crate) fn angular_row(q: Quat, arm: Vec3, n: Vec3, coupled: bool) -> Vec3 {
    if !coupled {
        return q.rotate(arm.cross(n));
    }
    let [x, y, z] = local_rows(q);
    let transform = |v| Vec3::new(x.dot(v), y.dot(v), z.dot(v));
    transform(arm).cross(transform(n))
}

// ComputeJacobianForRollingContactPart uses Eigen's small matrix product
// contact_plane.transpose() * GetRotMat(). Its three-term scalar reduction
// groups the final two products before adding the first.
pub(crate) fn torque_row(q: Quat, n: Vec3) -> Vec3 {
    let [x, y, z] = local_rows(q).map(|r| n.x * r.x + (n.y * r.y + n.z * r.z));
    Vec3::new(x, y, z)
}

/// ChBody::GetContactPointSpeed, which reads the stored speed of a fixed body too (ChBody.cpp:732-735).
fn point_velocity(body: &Body, arm: Vec3) -> Vec3 {
    let (v, w) = body.limited_velocities();
    v + w.cross(arm)
}

// ChContactNSC::Reset builds the coupled cone rows at each body's own
// witness. The fixed-normal disk solver uses a common point so tangential
// impulses conserve total angular momentum even during overlap.
fn arms(hit: &Hit, a: &Body, b: &Body, coupled: bool) -> (Vec3, Vec3) {
    let contact = hit.contact;
    if coupled {
        (contact.point_a - a.position, contact.point_b - b.position)
    } else {
        let midpoint = contact.point_a * 0.5 + contact.point_b * 0.5;
        (midpoint - a.position, midpoint - b.position)
    }
}

// A rolling contact contributes a second triple of angular rows in the
// same contact frame. Keep three rows for the default sliding-only case.
fn has_resistance([_, rolling, spinning]: [f64; 3]) -> bool {
    rolling > 0. || spinning > 0.
}

/// The rebound speed of ChContactNSC::ContIntLoadConstraint_C for the normal speed of B relative to A: Some when it
/// exceeds `threshold` and closes the gap within `step`. None is the settling contact.
pub(crate) fn rebound(
    speed: f64,
    restitution: f64,
    threshold: f64,
    gap: f64,
    step: f64,
) -> Option<f64> {
    let rebound = -speed * restitution;
    (rebound > threshold && gap < rebound * step).then_some(rebound)
}

/// 1 / (h (h + alpha)), which scales the compliances of a contact row. None unless the product is positive and finite.
pub(crate) fn compliance_scale(step: f64, damping: f64) -> Option<f64> {
    let denominator = step * (step + damping);
    (denominator.is_finite() && denominator > 0.).then(|| denominator.recip())
}

pub(super) fn append(
    hit: &Hit,
    (material, composite): (Nsc, Option<&CompositeNsc>),
    previous: &[Body],
    dt: f64,
    constraints: &mut Vec<Constraint>,
    coupled: bool,
) -> Result<[f64; 3], ()> {
    let (a, b) = pair(hit.a, hit.b, previous).ok_or(())?;
    // ChContactMaterialNSC combines the raw per-contact impulse in
    // single precision. Keep the rigid zero bound for one-sided settings.
    let (material, resistance, c, cohesion) = match composite {
        None => (
            a.material.nsc(b.material, material),
            a.resistance.combine(b.resistance),
            a.compliance.combine(b.compliance).ok_or(())?,
            a.cohesion_impulse.min(b.cohesion_impulse) as f32,
        ),
        Some(m) => (
            Nsc {
                friction: m.static_friction.into(),
                restitution: m.restitution.into(),
                ..material
            },
            ContactResistance {
                rolling: m.rolling_friction.into(),
                spinning: m.spinning_friction.into(),
            },
            ContactCompliance {
                normal: m.compliance.into(),
                tangential: m.compliance_t.into(),
                rolling: m.compliance_rolling.into(),
                spinning: m.compliance_spinning.into(),
                damping: m.dampingf.into(),
            },
            m.cohesion,
        ),
    };
    let friction = [material.friction, resistance.rolling, resistance.spinning];
    let contact = hit.contact;
    let normal = contact.normal;
    if !dt.is_finite()
        || dt <= 0.0
        || !contact.depth.is_finite()
        || !normal.is_finite()
        || (normal.norm_squared() - 1.0).abs() > 1e-9
    {
        return Err(());
    }

    let (ra, rb) = arms(hit, a, b, coupled);
    let speed = normal.dot(point_velocity(b, rb) - point_velocity(a, ra));
    if !speed.is_finite() || !ra.is_finite() || !rb.is_finite() {
        return Err(());
    }
    // ChContactNSC::ContIntLoadConstraint_C tests rebound speed, not
    // approach speed. Bounce replaces both recovery and linear compliance.
    let bounce = rebound(
        speed,
        material.restitution,
        material.bounce_threshold,
        contact.depth,
        dt,
    );
    let compliant = c.normal > 0. && bounce.is_none();
    let damped_dt = dt + c.damping;
    let target = if compliant {
        // ChContactNSC multiplies the gap by the same rounded reciprocal
        // on each step. Direct division shifts the settling impulse.
        (-contact.depth * damped_dt.recip()).min(material.max_recovery_speed)
    } else if !coupled && c.normal == 0. && contact.depth < 0. {
        // Preserve the disk solver's penetration recovery and bounce rule.
        material
            .separation_speed(speed, -contact.depth, dt)
            .ok_or(())?
    } else if let Some(rebound) = bounce {
        rebound
    } else if contact.depth >= 0. {
        // Permit closure up to the gap in this step. A cohesive contact
        // instead resists separation without pulling across a resting gap.
        if cohesion > 0. {
            0.
        } else {
            -contact.depth / dt
        }
    } else {
        (-contact.depth * material.recovery / dt).min(material.max_recovery_speed)
    };
    if !target.is_finite() {
        return Err(());
    }

    // ChContactNSCrolling applies rotational compliance independently,
    // even on a bouncing step. Rx resists spin, Ru and Rv resist roll.
    let angular = has_resistance(friction) && (c.spinning > 0. || c.rolling > 0.);
    let mut terms = [0.; 4];
    if compliant || angular {
        let scale = compliance_scale(dt, c.damping).ok_or(())?;
        if compliant {
            terms[0] = scale * c.normal;
            terms[1] = scale * c.tangential;
        }
        if angular {
            terms[2] = scale * c.spinning;
            terms[3] = scale * c.rolling;
        }
        if !terms.iter().all(|x| x.is_finite()) {
            return Err(());
        }
    }
    let [normal_c, tangent_c, spin_c, roll_c] = terms;

    // A positive impulse pushes B along the normal. Angular coefficients
    // must be expressed in the principal axes of the previous pose.
    let local = |body: &Body| {
        if coupled {
            rotation(body)
        } else {
            body.frame().rotation
        }
    };
    let to_a = local(a).conjugate();
    let to_b = local(b).conjugate();
    let jacobian = |n: Vec3| {
        let mut jac = Vec::with_capacity(12);
        jac.extend(components(6 * hit.a, -n));
        jac.extend(components(
            6 * hit.a + 3,
            angular_row(to_a, ra, -n, coupled),
        ));
        jac.extend(components(6 * hit.b, n));
        jac.extend(components(6 * hit.b + 3, angular_row(to_b, rb, n, coupled)));
        jac
    };
    let [normal, u, v] = axes(normal, coupled);
    let mut row = if cohesion > 0. {
        Constraint::bounded(
            jacobian(normal),
            -target,
            -f64::from(cohesion),
            f64::INFINITY,
        )
    } else {
        Constraint::unilateral(jacobian(normal), -target)
    };
    row.compliance = normal_c;
    constraints.push(row);

    for tangent in [u, v] {
        let mut row = Constraint::bilateral(jacobian(tangent), 0.0);
        row.compliance = tangent_c;
        constraints.push(row);
    }
    if has_resistance(friction) {
        // Relative angular velocity B - A. A pure couple contributes
        // no translation or moment arm. Spin first, then the rolling disk.
        for (direction, compliance) in [(normal, spin_c), (u, roll_c), (v, roll_c)] {
            let mut jac = Vec::with_capacity(if coupled { 12 } else { 6 });
            if coupled {
                // Preserve both complete ChConstraintTuple_1vars<6> blocks
                // for the same rigid-body reductions as the sliding rows.
                jac.extend(components(6 * hit.a, Vec3::ZERO));
                jac.extend(components(6 * hit.a + 3, -torque_row(to_a, direction)));
                jac.extend(components(6 * hit.b, Vec3::ZERO));
                jac.extend(components(6 * hit.b + 3, torque_row(to_b, direction)));
            } else {
                jac.extend(components(6 * hit.a + 3, to_a.rotate(-direction)));
                jac.extend(components(6 * hit.b + 3, to_b.rotate(direction)));
            }
            let mut row = Constraint::bilateral(jac, 0.0);
            row.compliance = compliance;
            constraints.push(row);
        }
    }
    Ok(friction)
}

// ChFeeder::IntLoadConstraint_Ct: the feeders of `hit` write the Ct terms of its three sliding rows.
pub(super) fn feed(
    hit: &Hit,
    swapped: bool,
    feeders: &[crate::physics::Feeder],
    coupled: bool,
    rows: &mut [Constraint],
) {
    if !feeders.is_empty() {
        let axes = axes(hit.contact.normal, coupled);
        crate::physics::feed(feeders, hit, swapped, axes, rows);
    }
}

// Transform both solved impulses back to world coordinates using the pose
// that defined the rows, including on fixed supports.
pub(super) fn accumulate(
    hits: &[Hit],
    friction: &[[f64; 3]],
    mut constraints: &[Constraint],
    previous: &[Body],
    dt: f64,
    (loads, reactions): (&mut [ContactLoad], &mut [ContactLoad]),
    coupled: bool,
) -> Result<(), ()> {
    if hits.len() != reactions.len()
        || hits.len() != friction.len()
        || previous.len() != loads.len()
    {
        return Err(());
    }
    for ((hit, &coefficients), reaction) in hits.iter().zip(friction).zip(reactions) {
        let [n, u, v] = axes(hit.contact.normal, coupled);
        let load = |[normal, first, second]: &[Constraint; 3]| {
            if coupled {
                // ChTimestepper scales local reactions before the contact
                // plane maps both the force and pure couple to world axes.
                let scale = dt.recip();
                n * (normal.lambda * scale)
                    + u * (first.lambda * scale)
                    + v * (second.lambda * scale)
            } else {
                (n * normal.lambda + u * first.lambda + v * second.lambda) / dt
            }
        };
        let (linear, rest) = constraints.split_first_chunk().ok_or(())?;
        constraints = rest;
        let force = load(linear);
        reaction.force = force;
        let (ra, rb) = arms(hit, &previous[hit.a], &previous[hit.b], coupled);
        loads[hit.a].add(-force, ra);
        loads[hit.b].add(force, rb);
        if has_resistance(coefficients) {
            let (angular, rest) = constraints.split_first_chunk().ok_or(())?;
            constraints = rest;
            let torque = load(angular);
            reaction.torque = torque;
            loads[hit.a].torque -= torque;
            loads[hit.b].torque += torque;
        }
    }
    constraints.is_empty().then_some(()).ok_or(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{geometry::Contact, math::Quat, solver::Psor};

    #[test]
    fn small_spin_increments_match_chrono() {
        // ChQuaternion<double>::SetFromRotVec({2*x, 0, 0}), Linux x86_64.
        // Compare the raw product, before normalizing Body::orientation.
        let edge = 1.0_f64 / 64.;
        for (x, i, r) in [
            (1e-8, 1e-8, 1.),
            // The scalar-cohesion slip row. Dropping the quartic term
            // rounds the cosine down and changes the reported spin.
            (
                3.3333333047230955e-5,
                3.333333304105812e-5,
                0.9999999994444445,
            ),
            // Two half-angles observed during external_loads_turn_with_the_chassis.
            // Rounding extended-precision sin/cos to double changes one bit.
            (
                0.002627156795578405,
                0.002627153773494069,
                0.9999965490255706,
            ),
            (
                1.4995303640569781e-5,
                1.4995303640007809e-5,
                0.9999999998875705,
            ),
            (0.0012, 0.0011999997120000206, 0.9999992800000864),
            (0.0045, 0.004499984812515377, 0.9999898750170859),
            (edge.next_down(), 0.01562436422488337, 0.9998779321710066),
            (edge, 0.015624364224883372, 0.9998779321710066),
        ] {
            let mut body = Body::new(1., Vec3::ZERO).unwrap();
            for sign in [-1., 1.] {
                let spin = Vec3::new(sign * 2. * x, 0., 0.);
                scatter(&mut body, Quat::IDENTITY, spin, 1.);
                let (raw, _) = body.rotation_state().unwrap();
                assert_eq!(raw, Quat::new(r, sign * i, 0., 0.), "half-angle {x}");
            }
        }
        let larger = std::hint::black_box(edge.next_up());
        assert_eq!(crate::math::increment_sin_cos(larger), larger.sin_cos());
    }

    /// ChBody integrates and collides at the quaternion as stored: a pose 4e-16 off unit stays raw, and the first
    /// increment is the raw product q_old * rel_q of ChBody::IntStateIncrement.
    #[test]
    fn a_pose_a_few_ulps_off_unit_stays_raw() {
        let scale = 1. + 4e-16;
        let q = Quat::new(0.6 * scale, 0.8 * scale, 0., 0.);
        assert!((q.norm() - 1.).abs() > f64::EPSILON);
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.orientation = q;
        body.angular_velocity = Vec3::new(0.3, -2., 1.5);
        assert_eq!(rotation(&body), q);
        let spin = Vec3::new(0.3, -2., 1.5);
        let mut next = body.clone();
        scatter(&mut next, rotation(&body), spin, 1e-3);
        let (raw, _) = next.rotation_state().unwrap();
        let v = spin * 1e-3;
        let half = 0.5 * v.norm();
        let rel = Quat::new(half.cos(), 0., 0., 0.);
        let k = half.sin() / v.norm();
        let rel = Quat::new(rel.w, v.x * k, v.y * k, v.z * k);
        let expected = q * rel;
        for (a, e) in [raw.w, raw.x, raw.y, raw.z]
            .into_iter()
            .zip([expected.w, expected.x, expected.y, expected.z])
        {
            assert!(
                (a - e).abs() <= 4. * f64::EPSILON,
                "{raw:?} vs {expected:?}"
            );
        }
        assert_ne!(raw, raw.normalized());
        // A quaternion far from unit is normalized.
        body.orientation = Quat::new(0.6, 0.8, 0., 1e-5);
        assert_eq!(rotation(&body), body.orientation.normalized());
    }

    /// ChFrameMoving::SetAngVelParent keeps the stored quaternion: a new angular velocity on a stepped body keeps the
    /// raw quaternion of the step and gives the derivative of the new velocity.
    #[test]
    fn a_new_angular_velocity_keeps_the_raw_quaternion() {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.orientation = Quat::new(0.6, 0.8, 0., 0.);
        let q = rotation(&body);
        scatter(&mut body, q, Vec3::new(0.3, -2., 1.5), 1e-3);
        let (raw, _) = body.rotation_state().unwrap();
        let spin = Vec3::new(-4., 0.5, 2.);
        body.angular_velocity = spin;
        assert_eq!(body.raw_quaternion(), Some(raw));
        assert_eq!(rotation(&body), raw);
        // The spin in body axes is taken at the raw quaternion.
        let local = local_spin(&body, spin);
        assert!((raw.normalized().rotate(local) - spin).norm() <= 1e-14);
        assert_eq!(body.collision_rotation(), raw);
        // A changed orientation drops it.
        body.orientation = Quat::new(1., 0., 0., 0.);
        assert!(body.raw_quaternion().is_none());
    }

    fn material() -> Nsc {
        Nsc {
            friction: 0.6,
            restitution: 0.5,
            bounce_threshold: 0.4,
            recovery: 0.2,
            max_recovery_speed: 0.5,
        }
    }

    fn hit() -> Hit {
        Hit {
            a: 0,
            b: 1,
            contact: Contact {
                point_a: Vec3::X * 0.05,
                point_b: -Vec3::X * 0.05,
                normal: Vec3::X,
                depth: -0.1,
                effective_radius: 0.5,
            },
        }
    }

    #[test]
    fn uses_larger_of_restitution_and_capped_penetration_correction() {
        let mut base = Body::new(1., -Vec3::X).unwrap();
        base.fixed = true;
        base.angular_velocity = Vec3::Y;
        let mut bodies = [base, Body::new(1., Vec3::X).unwrap()];
        for (floor, speed, step, target) in [
            (0., -3., 0.01, 1.5),
            (0., -0.4, 0.2, 0.1),
            (0., -0.2, 0.01, 0.5),
            (0., 2., 0.1, 0.2),
            // The stored speed of the fixed body is a part of the approach speed (ChContactNSC.cpp:219-223).
            (20., -3., 0.01, 11.5),
            (20., 2., 0.1, 9.),
            (-20., -3., 0.01, 0.5),
        ] {
            bodies[0].velocity = Vec3::X * floor;
            bodies[1].velocity = Vec3::X * speed;
            let mut rows = Vec::new();
            append(&hit(), (material(), None), &bodies, step, &mut rows, false).unwrap();
            assert_eq!(rows.len(), 3);
            assert!((rows[0].bias + target).abs() < 1e-12);
            assert_eq!(rows[1].bias, 0.);
            assert_eq!(rows[2].bias, 0.);
            let mut inv = [1.; 12];
            inv[..6].fill(0.);
            let mut free = [0.; 12];
            free[6] = speed;
            let result = Psor::default().solve(&inv, &free, &mut rows).unwrap();
            assert!((result.velocity[6] - speed.max(target)).abs() < 1e-12);
        }
    }

    #[test]
    fn separated_contacts_allow_gap_closure_until_rebound_crosses() {
        let mut bodies = [
            Body::new(1., -Vec3::X).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        bodies[0].fixed = true;
        let mut candidate = hit();
        for coupled in [false, true] {
            // dt=1/8, restitution=1/2. At speed -2 the predicted rebound
            // travels exactly the gap, so the strict crossing test is false.
            for (gap, speed, target) in [
                (0.125, -0.25, -1.),
                (0.125, -2., -1.),
                (0.125, -2.5, 1.25),
                (0., -0.5, 0.),
                (0., -1., 0.5),
            ] {
                candidate.contact.depth = gap;
                candidate.contact.point_a = Vec3::ZERO;
                candidate.contact.point_b = Vec3::X * gap;
                bodies[1].velocity = Vec3::X * speed;
                let mut rows = Vec::new();
                append(
                    &candidate,
                    (material(), None),
                    &bodies,
                    0.125,
                    &mut rows,
                    coupled,
                )
                .unwrap();
                assert_eq!(rows[0].bias, -target);
                let mut inv = [1.; 12];
                inv[..6].fill(0.);
                let mut free = [0.; 12];
                free[6] = speed;
                let result = Psor::default().solve(&inv, &free, &mut rows).unwrap();
                assert_eq!(result.velocity[6], speed.max(target));
            }
        }
    }

    #[test]
    fn only_rigid_cohesive_contacts_clamp_a_positive_gap_to_zero() {
        let mut candidate = hit();
        candidate.contact.depth = 0.125;
        candidate.contact.point_a = Vec3::ZERO;
        candidate.contact.point_b = Vec3::X * 0.125;
        for coupled in [false, true] {
            let mut bodies = [
                Body::new(1., -Vec3::X).unwrap(),
                Body::new(1., Vec3::X).unwrap(),
            ];
            bodies[0].cohesion_impulse = 1.;
            let row = |bodies: &[Body]| {
                let mut rows = Vec::new();
                append(
                    &candidate,
                    (material(), None),
                    bodies,
                    0.125,
                    &mut rows,
                    coupled,
                )
                .unwrap();
                (rows[0].bias, rows[0].compliance)
            };
            assert_eq!(row(&bodies), (1., 0.));
            bodies[1].cohesion_impulse = 0.5;
            assert_eq!(row(&bodies), (0., 0.));
            for body in &mut bodies {
                body.compliance.normal = 1. / 64.;
                body.compliance.damping = 0.125;
            }
            assert_eq!(row(&bodies), (0.5, 1.));
            bodies[1].velocity = -Vec3::X * 2.5;
            assert_eq!(row(&bodies), (-1.25, 0.));
        }
    }

    #[test]
    fn compliant_settling_and_bounce_map_all_six_rows() {
        use crate::physics::{ContactCompliance, ContactResistance};
        let mut a = Body::new(1., -Vec3::X).unwrap();
        let mut b = Body::new(1., Vec3::X).unwrap();
        a.fixed = true;
        a.resistance = ContactResistance {
            rolling: 1.,
            spinning: 1.,
        };
        b.resistance = a.resistance;
        a.compliance = ContactCompliance {
            normal: 1. / 64.,
            tangential: 2. / 64.,
            spinning: 4. / 64.,
            rolling: 3. / 64.,
            damping: 0.125,
        };
        b.compliance = a.compliance;
        b.compliance.damping = 0.25;
        let mut bodies = [a, b];
        // h=1/8, min(alpha)=1/8, so 1/(h*(h+alpha))=32.
        // At the rebound threshold the contact still settles.
        for coupled in [false, true] {
            for (speed, target, expected) in [
                (-0.8, 0.4, [1., 2., 2., 4., 3., 3.]),
                (-0.9, 0.45, [0., 0., 0., 4., 3., 3.]),
            ] {
                bodies[1].velocity = Vec3::X * speed;
                let mut rows = Vec::new();
                append(
                    &hit(),
                    (material(), None),
                    &bodies,
                    0.125,
                    &mut rows,
                    coupled,
                )
                .unwrap();
                assert!((rows[0].bias + target).abs() < 1e-12);
                assert_eq!(
                    rows.iter().map(|r| r.compliance).collect::<Vec<_>>(),
                    expected
                );
            }
            bodies[1].velocity = Vec3::ZERO;
            let mut rows = Vec::new();
            append(
                &hit(),
                (material(), None),
                &bodies,
                1. / 32.,
                &mut rows,
                coupled,
            )
            .unwrap();
            assert_eq!(rows[0].bias, -material().max_recovery_speed);
        }
    }

    #[test]
    fn normal_compliance_controls_the_tangents_and_softens_the_impulse() {
        use crate::joints::{project, Solver};
        let mut base = Body::new(1., -Vec3::X).unwrap();
        base.fixed = true;
        let mut moving = Body::new(2., Vec3::X).unwrap();
        moving.compliance.tangential = 1.;
        let mut previous = [base, moving];
        let dt = 0.125;
        let mut rows = Vec::new();
        append(&hit(), (material(), None), &previous, dt, &mut rows, false).unwrap();
        assert!(rows.iter().all(|r| r.compliance == 0.));
        previous[1].compliance.normal = 1. / 64.;
        for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
            let mut trial = previous.clone();
            let mut loads = [ContactLoad::default(); 2];
            project(
                (solver, Default::default()),
                (&[], &[]),
                None,
                Some(crate::joints::ContactStep {
                    material: material(),
                    hits: &[hit()],
                    loads: &mut loads,
                    reactions: &mut [ContactLoad::default()],
                    feeders: &[],
                    feeder_swaps: &[],
                    composites: &[],
                    local_spins: &[],
                }),
                &previous,
                &mut trial,
                dt,
            )
            .unwrap();
            // Target is capped at 0.5, inverse mass is 0.5 and the added
            // diagonal is (1/64)/dt²=1. The resulting impulse is 1/3.
            assert!((trial[1].velocity.x - 1. / 6.).abs() < 1e-9);
            assert!((loads[1].force.x * dt - 1. / 3.).abs() < 1e-9);
        }
        let mut rows = Vec::new();
        assert!(append(
            &hit(),
            (material(), None),
            &previous,
            1e-200,
            &mut rows,
            false
        )
        .is_err());
        assert!(rows.is_empty());
    }

    #[test]
    fn rotating_contact_drives_restitution_and_respects_principal_inertia() {
        let mut bodies = [
            Body::new(1., -Vec3::X).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        bodies[0].fixed = true;
        bodies[1].orientation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        bodies[1].angular_velocity = Vec3::Z * 2.;
        let mut event = hit();
        event.contact.point_a += Vec3::Y;
        event.contact.point_b += Vec3::Y;
        let mut rows = Vec::new();
        append(&event, (material(), None), &bodies, 0.1, &mut rows, false).unwrap();
        assert!((rows[0].bias + 1.).abs() < 1e-12);
        let mut inv = [0.; 12];
        inv[6..].copy_from_slice(&[1., 1., 1., 0.5, 0.25, 0.125]);
        let mut free = [0.; 12];
        free[9] = -2.; // world Z corresponds to local -X
        let result = Psor::default().solve(&inv, &free, &mut rows[..1]).unwrap();
        // Effective inverse mass 1 + 1/2. A 3 m/s velocity change needs 2 N s.
        assert!((result.velocity[6] - 2.).abs() < 1e-12);
        assert!((result.velocity[9] + 1.).abs() < 1e-12);
    }

    #[test]
    fn solved_loads_match_both_momenta_and_accumulate_on_a_fixed_support() {
        use crate::joints::{project, Joint, Solver};

        let mut support = Body::new(1., -Vec3::X).unwrap();
        support.fixed = true;
        let mut first = Body::new(2., Vec3::X).unwrap();
        first.inertia = Vec3::new(2., 3., 4.);
        first.orientation = Quat::from_axis_angle(Vec3::Y, 0.6);
        first.velocity = Vec3::new(-1., 3., 4.);
        let mut second = Body::new(3., Vec3::X + Vec3::Y).unwrap();
        second.velocity = Vec3::new(-2., -4., -1.);
        let mut guided = Body::new(1., Vec3::ZERO).unwrap();
        guided.velocity = Vec3::X;
        let previous = [support, first, second, guided];
        let mut trial = previous.clone();
        let mut hits = [hit(), hit()];
        hits[1].b = 2;
        hits[1].contact.point_a += Vec3::Y;
        hits[1].contact.point_b += Vec3::Y;
        // These two preceding rows must not contribute to contact loads.
        let guide = Joint::Guide {
            body: 3,
            origin: Vec3::ZERO,
            axis: Vec3::Y,
        };
        let mut loads = [ContactLoad::default(); 4];
        let dt = 0.05;
        project(
            (Solver::Psor, Default::default()),
            (&[guide], &[]),
            None,
            Some(crate::joints::ContactStep {
                material: material(),
                hits: &hits,
                loads: &mut loads,
                reactions: &mut [ContactLoad::default(); 2],
                feeders: &[],
                feeder_swaps: &[],
                composites: &[],
                local_spins: &[],
            }),
            &previous,
            &mut trial,
            dt,
        )
        .unwrap();

        let near = |a: Vec3, b: Vec3| assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
        for i in [1, 2] {
            let old = &previous[i];
            let impulse = (trial[i].velocity - old.velocity) * old.mass();
            near(loads[i].force * dt, impulse);
            let q = old.orientation;
            let w = q.conjugate().rotate(trial[i].angular_velocity);
            let moment = old.inertia;
            let angular = q.rotate(Vec3::new(w.x * moment.x, w.y * moment.y, w.z * moment.z));
            near(loads[i].torque * dt, angular);
        }
        assert!(loads[1].force.y < 0. && loads[1].force.z < 0.);
        near(loads[0].force, -loads[1].force - loads[2].force);
        near(
            loads[0].torque,
            Vec3::X.cross(-loads[1].force) + (Vec3::X + Vec3::Y).cross(-loads[2].force),
        );
        assert_eq!(loads[3].force, Vec3::ZERO);
        assert_eq!(loads[3].torque, Vec3::ZERO);
    }

    #[test]
    fn mixed_blocks_limit_roll_and_spin_independently_in_world_axes() {
        use crate::{
            joints::{project, Solver},
            physics::ContactResistance,
        };

        let mut support = Body::new(1., -Vec3::X).unwrap();
        support.fixed = true;
        support.resistance = ContactResistance {
            rolling: 0.25,
            spinning: 0.5,
        };
        let mut previous = vec![support];
        let mut hits = Vec::new();
        for (rolling, spinning) in [(0.5, 0.), (0., 0.), (0., 0.125), (0.5, 0.125)] {
            let mut body = Body::new(2., Vec3::X).unwrap();
            body.velocity = -Vec3::X;
            body.angular_velocity = Vec3::new(1., 3., 4.);
            // World principal moments (4,2,2).
            body.inertia = Vec3::new(2., 2., 4.);
            body.orientation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
            body.resistance = ContactResistance { rolling, spinning };
            hits.push(Hit {
                b: previous.len(),
                ..hit()
            });
            previous.push(body);
        }
        let mut loads = vec![ContactLoad::default(); previous.len()];
        let mut trial = previous.clone();
        let material = Nsc {
            friction: 0.,
            recovery: 0.,
            restitution: 0.,
            ..Nsc::default()
        };
        let dt = 0.1;
        project(
            (Solver::Psor, Default::default()),
            (&[], &[]),
            None,
            Some(crate::joints::ContactStep {
                material,
                hits: &hits,
                loads: &mut loads,
                reactions: &mut vec![ContactLoad::default(); hits.len()],
                feeders: &[],
                feeder_swaps: &[],
                composites: &[],
                local_spins: &[],
            }),
            &previous,
            &mut trial,
            dt,
        )
        .unwrap();

        // Each 2 N s normal impulse bounds roll to 0.5 N m s and spin to
        // 0.25 N m s. Roll opposes (0,3,4) with a circular bound.
        let roll = Vec3::new(0., -0.3, -0.4);
        let spin = -Vec3::X * 0.25;
        for (i, impulse) in [roll, Vec3::ZERO, spin, roll + spin]
            .into_iter()
            .enumerate()
        {
            let k = i + 1;
            assert!((loads[k].force * dt - Vec3::X * 2.).norm() < 1e-10);
            assert!((loads[k].torque * dt - impulse).norm() < 1e-10);
            let change = trial[k].angular_velocity - previous[k].angular_velocity;
            let expected = Vec3::new(impulse.x / 4., impulse.y / 2., impulse.z / 2.);
            assert!((change - expected).norm() < 1e-10);
        }
        assert!((loads[0].torque * dt + (roll + spin) * 2.).norm() < 1e-10);
    }

    #[test]
    fn sticking_angular_rows_equalize_relative_rotation_with_opposite_torques() {
        use crate::{
            joints::{project, Solver},
            physics::ContactResistance,
        };

        let mut a = Body::new(1., -Vec3::X).unwrap();
        let mut b = Body::new(1., Vec3::X).unwrap();
        a.resistance = ContactResistance {
            rolling: 0.5,
            spinning: 0.5,
        };
        b.resistance = a.resistance;
        a.velocity = Vec3::X;
        b.velocity = -Vec3::X;
        a.orientation = Quat::from_axis_angle(Vec3::Y + Vec3::Z, 0.72);
        b.orientation = Quat::from_axis_angle(Vec3::X + Vec3::Z, -0.84);
        a.angular_velocity = Vec3::new(0.3, 0.4, -0.1);
        b.angular_velocity = Vec3::new(0.1, 0., -0.3);
        let average = (a.angular_velocity + b.angular_velocity) * 0.5;
        let previous = [a, b];
        let mut trial = previous.clone();
        let mut loads = [ContactLoad::default(); 2];
        let material = Nsc {
            friction: 0.,
            recovery: 0.,
            restitution: 0.,
            ..Nsc::default()
        };
        let dt = 0.1;
        project(
            (Solver::Psor, Default::default()),
            (&[], &[]),
            None,
            Some(crate::joints::ContactStep {
                material,
                hits: &[hit()],
                loads: &mut loads,
                reactions: &mut [ContactLoad::default()],
                feeders: &[],
                feeder_swaps: &[],
                composites: &[],
                local_spins: &[],
            }),
            &previous,
            &mut trial,
            dt,
        )
        .unwrap();
        for i in 0..2 {
            assert!((trial[i].angular_velocity - average).norm() < 1e-9);
            assert!((loads[i].torque * dt + previous[i].angular_velocity - average).norm() < 1e-9);
        }
        assert!((loads[0].torque + loads[1].torque).norm() < 1e-12);
    }

    #[test]
    fn coupled_sticking_uses_surface_witnesses_for_slip_and_moments() {
        use crate::joints::{project, Solver};
        let mut a = Body::new(1., -Vec3::X).unwrap();
        let mut b = Body::new(1., Vec3::X).unwrap();
        a.velocity = Vec3::X;
        b.velocity = -Vec3::X + Vec3::Y;
        let previous = [a, b];
        let dt = 0.1;
        let material = Nsc {
            recovery: 0.,
            friction: 0.5,
            restitution: 0.,
            ..Nsc::default()
        };
        for (solver, arm) in [(Solver::Psor, 1.), (Solver::BarzilaiBorweinContact, 1.05)] {
            let mut trial = previous.clone();
            let mut loads = [ContactLoad::default(); 2];
            project(
                (solver, Default::default()),
                (&[], &[]),
                None,
                Some(crate::joints::ContactStep {
                    material,
                    hits: &[hit()],
                    loads: &mut loads,
                    reactions: &mut [ContactLoad::default()],
                    feeders: &[],
                    feeder_swaps: &[],
                    composites: &[],
                    local_spins: &[],
                }),
                &previous,
                &mut trial,
                dt,
            )
            .unwrap();
            // Two equal bodies with unit mass and unit inertia. The tangent
            // impulse removes 1 m/s of slip at the chosen contact radius.
            let tangent = 1. / (2. * (1. + arm * arm));
            let spin = arm * tangent;
            for i in 0..2 {
                assert!((loads[i].force.y.abs() * dt - tangent).abs() < 1e-8);
                assert!((loads[i].torque.z * dt - spin).abs() < 1e-8);
                assert!((trial[i].angular_velocity.z - spin).abs() < 1e-8);
            }
            let slip = trial[1].velocity.y
                - trial[0].velocity.y
                - arm * (trial[0].angular_velocity.z + trial[1].angular_velocity.z);
            assert!(slip.abs() < 1e-8);
        }
    }

    #[test]
    fn coupled_torque_rows_use_body_local_axes_and_the_global_y_fallback() {
        use crate::physics::ContactResistance;
        let mut a = Body::new(1., -Vec3::Y).unwrap();
        let mut b = Body::new(1., Vec3::Y).unwrap();
        a.resistance = ContactResistance {
            rolling: 1.,
            spinning: 1.,
        };
        b.resistance = a.resistance;
        // B's local XYZ axes are world YZX, respectively.
        b.orientation = Quat::new(0.5, 0.5, 0.5, 0.5);
        let bodies = [a, b];
        let mut event = hit();
        event.contact.normal = Vec3::Y;
        event.contact.point_a = Vec3::Y * 0.05;
        event.contact.point_b = -Vec3::Y * 0.05;
        let mut rows = Vec::new();
        append(&event, (material(), None), &bodies, 0.125, &mut rows, true).unwrap();
        assert_eq!(rows.len(), 6);
        // ChContact's fallback basis for n=Y is (Y,X,-Z). Solve each
        // pure couple alone with unit inverse inertia on both bodies.
        for (row, world, local) in [
            (3, Vec3::Y, Vec3::X),
            (4, Vec3::X, Vec3::Z),
            (5, -Vec3::Z, -Vec3::Y),
        ] {
            let mut free = [0.; 12];
            free[..3].copy_from_slice(&[1., 2., 3.]);
            free[6..9].copy_from_slice(&[4., 5., 6.]);
            free[9..].copy_from_slice(&[2. * local.x, 2. * local.y, 2. * local.z]);
            let result = Psor::default()
                .solve(&[1.; 12], &free, &mut rows[row..=row])
                .unwrap();
            let v = result.velocity;
            assert_eq!(&v[..3], &free[..3]);
            assert_eq!(&v[6..9], &free[6..9]);
            assert!((rows[row].lambda + 1.).abs() < 1e-10);
            assert!((Vec3::new(v[3], v[4], v[5]) - world).norm() < 1e-10);
            assert!((Vec3::new(v[9], v[10], v[11]) - local).norm() < 1e-10);
        }
    }

    #[test]
    fn coupled_load_combines_witness_moment_and_direct_torque() {
        use crate::physics::ContactResistance;
        let mut a = Body::new(1., -Vec3::X * 2.).unwrap();
        let mut b = Body::new(1., Vec3::X).unwrap();
        a.fixed = true;
        a.resistance = ContactResistance {
            rolling: 1.,
            spinning: 1.,
        };
        b.resistance = a.resistance;
        let previous = [a, b];
        let mut rows = Vec::new();
        let dt = 0.125;
        let mu = append(&hit(), (material(), None), &previous, dt, &mut rows, true).unwrap();
        for (row, impulse) in rows.iter_mut().zip([20., 3., -4., 5., 6., 7.]) {
            row.lambda = impulse;
        }
        let mut loads = [ContactLoad::default(); 2];
        let mut reactions = [ContactLoad::default()];
        accumulate(
            &[hit()],
            &[mu],
            &rows,
            &previous,
            dt,
            (&mut loads, &mut reactions),
            true,
        )
        .unwrap();
        // Both BB triples use ChContact's (X, Y, Z) contact plane.
        let impulse = Vec3::new(20., 3., -4.);
        let couple = Vec3::new(5., 6., 7.);
        assert_eq!(reactions[0].force * dt, impulse);
        assert_eq!(reactions[0].torque * dt, couple);
        assert_eq!(loads[0].force * dt, -impulse);
        assert_eq!(loads[1].force * dt, impulse);
        assert!((loads[0].torque * dt - (Vec3::X * 2.05).cross(-impulse) + couple).norm() < 1e-12);
        assert!((loads[1].torque * dt - (-Vec3::X * 1.05).cross(impulse) - couple).norm() < 1e-12);
    }

    #[test]
    fn tangent_impulses_conserve_angular_momentum_about_the_origin() {
        let bodies = [
            Body::new(1., -Vec3::X).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        let mut rows = Vec::new();
        append(&hit(), (material(), None), &bodies, 0.1, &mut rows, false).unwrap();
        let mut free = [0.; 12];
        free[7] = 1.;
        let solved = Psor::default().solve(&[1.; 12], &free, &mut rows).unwrap();
        let v = solved.velocity;
        assert!((v[1] + v[7] - 1.).abs() < 1e-12);
        assert!((-v[1] + v[7] + v[5] + v[11] - 1.).abs() < 1e-12);
        assert!((v[1] + v[5] - v[7] + v[11]).abs() < 1e-12);
        assert!(v[1] > 0.);
    }
}
