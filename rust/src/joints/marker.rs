//! Position rows of the ChLinkLock classes that re-place marker 2 at every
//! update. Marker 1 sits at a point of body A. Marker 2 sits on body B and
//! carries the master axes. Each active row is
//! `C = n_i . (P - Q) - delta_i` with `n_i` the world direction of marker 2
//! axis i. The Jacobian is the one of ChLinkLock::UpdateState, which treats
//! the marker as rigid on its body at the instant of the update.
//! C++ body 1 is A and C++ body 2 is B (the joint solver of the older lock
//! joints names them the other way round).
use super::{components, pair, row, Joint};
use crate::{math::Vec3, physics::Body, shaft::MotorFunction, solver::Constraint};

/// A straight line in body axes with parameter u in [0, 1], as ChLineSegment.
/// Evaluation, tangent and nearest-point search copy ChLine, including its
/// finite-difference tangent, so the marker axes agree with C++ to rounding.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LineSegment {
    pub a: Vec3,
    pub b: Vec3,
}

impl LineSegment {
    fn is_finite(self) -> bool {
        self.a.is_finite() && self.b.is_finite()
    }

    /// ChLineSegment::Evaluate. The parameter is not clamped.
    pub fn evaluate(self, u: f64) -> Vec3 {
        self.a * (1. - u) + self.b * u
    }

    /// ChLine::GetTangent: a forward difference of 1e-8 in u, backward above 0.5.
    pub fn tangent(self, u: f64) -> Vec3 {
        let bdf = 10e-9;
        let (low, high) = if u > 0.5 { (u - bdf, u) } else { (u, u + bdf) };
        (self.evaluate(high) - self.evaluate(low)) * (1. / bdf)
    }

    /// ChLine::FindNearestLinePoint for an open line of complexity 2:
    /// eight samples, then at most twelve bisection steps.
    pub fn nearest(self, point: Vec3, tolerance: f64) -> f64 {
        let points = 8.;
        let (mut best_u, mut best) = (0., 9_999_999.);
        for i in 0..=8 {
            let mu = f64::from(i) / points;
            let dist = (self.evaluate(mu) - point).norm();
            if dist < best {
                best = dist;
                best_u = mu;
            }
        }
        let mut step = 1. / points;
        let mut nr_u = best_u;
        let mut u1 = (nr_u - step).max(0.);
        let mut vp1 = self.evaluate(u1);
        let mut d1 = (vp1 - point).norm();
        let mut u2 = (nr_u + step).min(1.);
        let mut vp2 = self.evaluate(u2);
        let mut d2 = (vp2 - point).norm();
        let mut iters = 0;
        loop {
            iters += 1;
            nr_u = nr_u.clamp(0., 1.);
            let at = self.evaluate(nr_u);
            let dist = (at - point).norm();
            best_u = nr_u;
            if d1 < d2 {
                u2 = nr_u;
                d2 = dist;
                vp2 = at;
                step /= 2.;
                nr_u -= step;
                if d1 < dist {
                    best_u = u1;
                }
            } else {
                u1 = nr_u;
                d1 = dist;
                vp1 = at;
                step /= 2.;
                nr_u += step;
                if d2 < dist {
                    best_u = u2;
                }
            }
            if (vp1 - vp2).norm() <= tolerance || dist <= tolerance || iters > 11 {
                return best_u;
            }
        }
    }
}

/// Axes of Vx = direction and a suggested Y (ChVector3::GetDirectionAxesAsX).
fn axes_as_x(direction: Vec3, suggested_y: Vec3) -> [Vec3; 3] {
    let min = f64::MIN_POSITIVE;
    let x = if direction.norm() < min {
        Vec3::X
    } else {
        direction.normalized()
    };
    let mut suggested = [suggested_y.x, suggested_y.y, suggested_y.z];
    let mut idx = 0;
    loop {
        let z = x.cross(Vec3::new(suggested[0], suggested[1], suggested[2]));
        if z.norm() >= min {
            let z = z.normalized();
            return [x, z.cross(x), z];
        }
        if idx == 3 {
            return [Vec3::X, Vec3::Y, Vec3::Z];
        }
        suggested[idx] += 1.;
        idx += 1;
    }
}

/// How marker 2 is aimed and what the imposed relative position is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MarkerRule {
    /// ChLinkLockLinActuator. Marker 2 aims its X axis at marker 1. The
    /// separation along X is `law(t) + offset`, so the link is a rod of
    /// length `law(t) + offset` with the end speed `law'(t)`.
    Actuator { law: MotorFunction, offset: f64 },
    /// ChLinkLockTrajectory. Marker 2 is the frame of body B. Marker 1 is
    /// held at `line(s(t))` in B's axes, with `s = law(t)` (reduced with fmod
    /// by one when `modulo`). The rate is the central difference of C++ over 2e-4 s.
    Trajectory {
        line: LineSegment,
        law: MotorFunction,
        modulo: bool,
    },
    /// ChLinkLockPointSpline. Marker 2 sits at the line point nearest to
    /// marker 1, with X along the tangent. Marker 1 is held on the line.
    PointSpline { line: LineSegment, tolerance: f64 },
    /// ChLinkLockPulley. The shafts are points and axes in the body axes.
    /// Marker 1 and marker 2 sit on the upper belt tangent points of the two
    /// pulleys, re-placed from the body poses at every step, with X along the
    /// belt. The row holds the belt length: the speeds of the two tangent
    /// points along the belt are equal.
    ///
    /// C++ never holds that length. `ChLinkLockLock::UpdateTime` resets
    /// `deltaC.pos` to the motion function (zero) after
    /// `ChLinkLockPulley::Update` sets it to minus the belt length, so the
    /// compiled link drives the tangent points together at the recovery speed.
    /// This rule implements the documented constraint.
    Pulley {
        shaft_a: Vec3,
        axis_a: Vec3,
        shaft_b: Vec3,
        axis_b: Vec3,
        radius_a: f64,
        radius_b: f64,
    },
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
            MarkerRule::Trajectory { line, law, .. } => {
                self.mask == [true; 3]
                    && self.p2 == Vec3::ZERO
                    && line.is_finite()
                    && law.sample(0.).is_some()
            }
            MarkerRule::Pulley {
                shaft_a,
                axis_a,
                shaft_b,
                axis_b,
                radius_a,
                radius_b,
            } => {
                self.mask == [true, false, false]
                    && self.p1 == shaft_a
                    && self.p2 == shaft_b
                    && shaft_a.is_finite()
                    && shaft_b.is_finite()
                    && axis_a.is_finite()
                    && axis_b.is_finite()
                    && axis_a.norm() > 0.
                    && axis_b.norm() > 0.
                    && radius_a.is_finite()
                    && radius_b.is_finite()
                    && radius_a > 0.
                    && radius_b > 0.
            }
            MarkerRule::PointSpline { line, tolerance } => {
                self.mask == [false, true, true]
                    && self.p2 == Vec3::ZERO
                    && line.is_finite()
                    && tolerance.is_finite()
                    && tolerance >= 0.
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

    /// ChLinkLockTrajectory. Marker 1 is the point `local_a` of body A
    /// (C++ takes it in A's axes). Marker 2 is body B's frame. The line is in
    /// B's axes and `law` gives its parameter s(t). C++ evaluates the line at
    /// s without clamping, so s outside [0, 1] extends the segment. With
    /// `modulo` the parameter is reduced with fmod by one first.
    pub fn trajectory(
        a: usize,
        b: usize,
        local_a: Vec3,
        line: LineSegment,
        law: MotorFunction,
        modulo: bool,
        bodies: &[Body],
    ) -> Option<Self> {
        pair(a, b, bodies)?;
        let link = MarkerLink {
            a,
            b,
            p1: local_a,
            p2: Vec3::ZERO,
            mask: [true; 3],
            rule: MarkerRule::Trajectory { line, law, modulo },
        };
        link.valid().then_some(Self::Marker(link))
    }

    /// ChLinkLockPulley with the belt length held (see `MarkerRule::Pulley`).
    /// Each shaft is a world point and axis (the Z axis of the C++ shaft
    /// frame) on its body. `radius_a` and `radius_b` are the pulley radii in
    /// metres. The step fails when the shafts are closer than the radius
    /// difference, because no open belt exists then. C++ `SetEnforcePhase`
    /// is not supported.
    #[allow(clippy::too_many_arguments)]
    pub fn pulley(
        a: usize,
        b: usize,
        shaft_a: Vec3,
        axis_a: Vec3,
        shaft_b: Vec3,
        axis_b: Vec3,
        radius_a: f64,
        radius_b: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if !(axis_a.is_finite() && axis_b.is_finite() && axis_a.norm() > 0. && axis_b.norm() > 0.) {
            return None;
        }
        let link = MarkerLink {
            a,
            b,
            p1: first.point_to_local(shaft_a),
            p2: second.point_to_local(shaft_b),
            mask: [true, false, false],
            rule: MarkerRule::Pulley {
                shaft_a: first.point_to_local(shaft_a),
                axis_a: first.direction_to_local(axis_a).normalized(),
                shaft_b: second.point_to_local(shaft_b),
                axis_b: second.direction_to_local(axis_b).normalized(),
                radius_a,
                radius_b,
            },
        };
        link.valid().then_some(Self::Marker(link))
    }

    /// ChLinkLockPointSpline. Marker 1 is the world point `point_a` on A.
    /// The line is in B's axes. `tolerance` is the nearest-point tolerance in
    /// metres (C++ default 1e-6). Rows Y and Z hold marker 1 on the line.
    pub fn point_spline(
        a: usize,
        b: usize,
        point_a: Vec3,
        line: LineSegment,
        tolerance: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, _) = pair(a, b, bodies)?;
        let link = MarkerLink {
            a,
            b,
            p1: first.point_to_local(point_a),
            p2: Vec3::ZERO,
            mask: [false, true, true],
            rule: MarkerRule::PointSpline { line, tolerance },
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
    let mut r1 = qa.rotate(link.p1);
    let mut p = first.position + r1;
    // Marker 2 offset from body B's center, its axes, the imposed position
    // delta (C++ deltaC.pos) and its time derivative (deltaC_dt.pos).
    let (r2, axes, delta, rate) = match link.rule {
        MarkerRule::Actuator { law, offset } => {
            let r2 = qb.rotate(link.p2);
            // Only X is active. Y and Z of C++ depend on the previous marker
            // orientation, but they never enter the X row.
            let x = (p - (second.position + r2)).normalized();
            let [value, rate] = law.sample(time).ok_or(())?;
            (
                r2,
                [x, Vec3::ZERO, Vec3::ZERO],
                [value + offset, 0., 0.],
                [rate, 0., 0.],
            )
        }
        MarkerRule::Trajectory { line, law, modulo } => {
            let h = 1e-4;
            let s = |t: f64| -> Result<f64, ()> {
                let v = law.sample(t).ok_or(())?[0];
                Ok(if modulo { v % 1. } else { v })
            };
            let (here, before, after) = (
                line.evaluate(s(time)?),
                line.evaluate(s(time - h)?),
                line.evaluate(s(time + h)?),
            );
            (
                Vec3::ZERO,
                [qb.rotate(Vec3::X), qb.rotate(Vec3::Y), qb.rotate(Vec3::Z)],
                [here.x, here.y, here.z],
                {
                    let v = (after - before) * (1. / (2. * h));
                    [v.x, v.y, v.z]
                },
            )
        }
        MarkerRule::Pulley {
            shaft_a,
            axis_a,
            shaft_b,
            axis_b: _,
            radius_a,
            radius_b,
        } => {
            // ChLinkLockPulley::Update: belt tangent points on the upper side.
            let s1 = first.position + qa.rotate(shaft_a);
            let s2 = second.position + qb.rotate(shaft_b);
            let z1 = qa.rotate(axis_a).normalized();
            let across = s2 - s1;
            let d21 = across - z1 * z1.dot(across);
            let dir = d21.normalized();
            let gamma = ((radius_a - radius_b) / d21.norm()).acos();
            let upper = dir * gamma.cos() + z1.cross(dir) * gamma.sin();
            let up1 = s1 + upper * radius_a;
            let up2 = s1 + d21 + upper * radius_b;
            r1 = up1 - first.position;
            p = up1;
            let belt = up2 - up1;
            (
                up2 - second.position,
                [belt.normalized(), Vec3::ZERO, Vec3::ZERO],
                [-belt.norm(), 0., 0.],
                [0.; 3],
            )
        }
        MarkerRule::PointSpline { line, tolerance } => {
            let u = line.nearest(second.point_to_local(p), tolerance);
            let point = line.evaluate(u);
            let direction = line.tangent(u).normalized();
            let ahead = (u + 1e-4).min(1.);
            let direction2 = line.tangent(ahead).normalized();
            let normal = direction2.cross(direction);
            let local = if normal.norm() < 1e-7 {
                axes_as_x(direction, -Vec3::Z)
            } else {
                let normal = normal.normalized();
                [direction, normal, direction.cross(normal).normalized()]
            };
            (
                qb.rotate(point),
                local.map(|v| qb.rotate(v)),
                [0.; 3],
                [0.; 3],
            )
        }
    };
    let d = p - (second.position + r2);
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
