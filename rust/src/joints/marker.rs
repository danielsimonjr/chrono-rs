//! Position rows of the ChLinkLock classes that re-place marker 2 at every
//! update. Marker 1 sits at a point of body A. Marker 2 sits on body B and
//! carries the master axes. Each active row is
//! `C = n_i . (P - Q) - delta_i` with `n_i` the world direction of marker 2
//! axis i. The Jacobian is the one of ChLinkLock::UpdateState, which treats
//! the marker as rigid on its body at the instant of the update.
//! C++ body 1 is A and C++ body 2 is B (the joint solver of the older lock
//! joints names them the other way round).
use super::{
    angular_rows, components,
    gear::{GearSpec, GearState},
    pair, perpendiculars, row, Joint, Rotation,
};
use crate::{
    line_spline::Line,
    math::{Frame, Quat, Vec3, Wrench},
    physics::Body,
    shaft::MotorFunction,
    solver::Constraint,
};

/// A straight line in body axes with parameter u in [0, 1], as ChLineSegment.
/// It is `Copy` so that a [Joint] stays `Copy`; longer lines need a side table.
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
}

/// The nearest-point search and the finite-difference tangent are the default
/// methods of [Line]; the segment only supplies the curve.
impl Line for LineSegment {
    fn evaluate(&self, t: f64) -> Option<Vec3> {
        Some(LineSegment::evaluate(*self, t))
    }

    fn complexity(&self) -> usize {
        2
    }

    fn is_closed(&self) -> bool {
        false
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
    /// Since #507 the C++ link preserves the tangent span during UpdateTime.
    /// This rule uses the unphased belt. See [super::LinkLockPulley] for phase control.
    Pulley {
        shaft_a: Vec3,
        axis_a: Vec3,
        shaft_b: Vec3,
        axis_b: Vec3,
        radius_a: f64,
        radius_b: f64,
    },
    /// ChLinkLockClearance. A pin of body A in a hole of body B. Marker 2 sits
    /// at the hole center and turns about its Z axis at every step, so that X
    /// points to the pin center. Two rows hold the Z axes parallel, and one
    /// limit row holds the pin inside the circle of radius `clearance`. The pin
    /// is free to turn and free along the hole axis.
    ///
    /// C++ stores a friction and a restitution coefficient, but no code reads
    /// them: `UpdateForces` adds friction only when the X row of the lock mask
    /// is active, which the constructor turns off, and it replaces the parent
    /// function that evaluates the spring of the limit. The compiled link has a
    /// frictionless wall without rebound, and so has this rule.
    Clearance {
        marker_a: Quat,
        axis_b: Vec3,
        clearance: f64,
    },
    /// ChLinkLockGear. Marker 1 on A and marker 2 on B sit where the last update placed them, rigid on their bodies; the
    /// X row holds the tangential speeds of the two pitch circles equal. See [GearState].
    Gear(GearState),
}

/// Marker pair of a ChLinkLock subclass with imposed relative position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MarkerLink {
    pub(super) a: usize,
    pub(super) b: usize,
    // Body-local rotation of the first output marker. The actuator and
    // spline constructors start it in world axes, independently of body A.
    pub(super) output_a: Quat,
    pub(super) p1: Vec3,
    pub(super) p2: Vec3,
    pub(super) mask: [bool; 3],
    pub(super) rule: MarkerRule,
}

// Express the closest point and the frame used by both the solver rows
// and ChSystem::WriteOutput in body B's coordinates.
fn spline_frame(line: LineSegment, tolerance: f64, p: Vec3) -> Option<(Vec3, [Vec3; 3])> {
    let u = line.nearest(p, tolerance)?.parameter;
    let point = line.evaluate(u);
    let direction = line.finite_tangent(u)?.normalized();
    let ahead = (u + 1e-4).min(1.);
    let direction2 = line.finite_tangent(ahead)?.normalized();
    let normal = direction2.cross(direction);
    let local = if normal.norm() < 1e-7 {
        direction.direction_axes_as_x(Some(-Vec3::Z))?
    } else {
        let normal = normal.normalized();
        [direction, normal, direction.cross(normal).normalized()]
    };
    Some((point, local))
}

impl MarkerLink {
    // ChLinkLock::GetConstraintViolation includes the mask rows, excluding unilateral stops.
    pub(crate) fn has_clearance_stop(&self) -> bool {
        matches!(self.rule, MarkerRule::Clearance { .. })
    }

    /// Translation multipliers act in marker 2's axes. Marker 1 carries
    /// the force at its origin. Marker 2 also carries the moment about its
    /// own origin, including any separation transverse to the line.
    pub(crate) fn output_reactions(
        &self,
        bodies: &[Body],
        multipliers: &[f64],
    ) -> Option<[Wrench; 2]> {
        let (a, b) = pair(self.a, self.b, bodies)?;
        let p = a.point_to_world(self.p1);
        let (world, f, arm) = match (self.rule, multipliers) {
            (MarkerRule::Trajectory { .. }, &[x, y, z]) => {
                let f = Vec3::new(x, y, z);
                (b.orientation.rotate(f), f, b.point_to_local(p))
            }
            (MarkerRule::Actuator { .. }, &[x]) => {
                let axis = (p - b.point_to_world(self.p2)).normalized();
                (axis * x, Vec3::X * x, Vec3::ZERO)
            }
            (
                MarkerRule::Clearance {
                    marker_a, axis_b, ..
                },
                &[rx, ry, upper],
            ) => {
                let d = p - b.point_to_world(self.p2);
                let [x, y, z] = clearance_axes(b.orientation.rotate(axis_b), d);
                let hole = Quat::from_axes(x, y, z);
                let delta = hole.conjugate() * (a.orientation * marker_a);
                let moment = super::lock_rotation_gradient(delta, Vec3::new(rx, ry, 0.));
                // The upper stop pushes the hole along its local X at the pin's origin.
                let force = Vec3::X * upper;
                return Some([
                    Wrench {
                        force: delta.conjugate().rotate(-force),
                        torque: delta.conjugate().rotate(moment),
                    },
                    Wrench {
                        force,
                        torque: hole.conjugate().rotate(d).cross(force) - moment,
                    },
                ]);
            }
            (MarkerRule::Gear(state), &[x]) => {
                // The phase correction separates the markers. Transport the
                // tooth load to marker 2 in its own frame, even after a scatter.
                let axes = b.orientation * state.output_b?;
                let f = Vec3::X * x;
                let arm = axes.conjugate().rotate(p - b.point_to_world(self.p2));
                (axes.rotate(f), f, arm)
            }
            (MarkerRule::Pulley { .. }, &[x]) => {
                // Both markers are reoriented along the upper belt tangent.
                // Their separation is parallel to the force, so there is no
                // moment at either tangent point, even for unequal radii.
                let force = Vec3::X * x;
                return Some([force, -force].map(|force| Wrench {
                    force,
                    torque: Vec3::ZERO,
                }));
            }
            (MarkerRule::PointSpline { line, tolerance }, &[y, z]) => {
                let local = b.point_to_local(p);
                let (point, axes) = spline_frame(line, tolerance, local)?;
                let d = local - point;
                let arm = Vec3::new(d.dot(axes[0]), d.dot(axes[1]), d.dot(axes[2]));
                let world = b.orientation.rotate(axes[1] * y + axes[2] * z);
                (world, Vec3::new(0., y, z), arm)
            }
            _ => return None,
        };
        Some([
            Wrench {
                force: (a.orientation * self.output_a).conjugate().rotate(world),
                torque: Vec3::ZERO,
            },
            Wrench {
                force: -f,
                torque: arm.cross(-f),
            },
        ])
    }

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
            MarkerRule::Gear(state) => self.mask == [true, false, false] && state.valid(),
            MarkerRule::PointSpline { line, tolerance } => {
                self.mask == [false, true, true]
                    && self.p2 == Vec3::ZERO
                    && line.is_finite()
                    && tolerance.is_finite()
                    && tolerance >= 0.
            }
            MarkerRule::Clearance {
                marker_a,
                axis_b,
                clearance,
            } => {
                self.mask == [true, false, false]
                    && (marker_a.norm() - 1.).abs() <= 1e-10
                    && (axis_b.norm() - 1.).abs() <= 1e-10
                    && clearance.is_finite()
                    && clearance > 0.
            }
        };
        rule_ok
            && (self.output_a.norm() - 1.).abs() <= 1e-10
            && self.p1.is_finite()
            && self.p2.is_finite()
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
            output_a: first.frame().rotation.conjugate(),
            a,
            b,
            p1: first.point_to_local(point_a),
            p2: second.point_to_local(point_b),
            mask: [true, false, false],
            rule: MarkerRule::Actuator { law, offset },
        };
        link.valid().then_some(Self::Marker(link))
    }

    /// ChLinkLockClearance (C++ `Initialize(body1, body2, false, frame1, frame2)`).
    /// `frame_a` is the pin on body A and `frame_b` the hole on body B, both in
    /// world axes at the current poses, with Z along the axis of the pin and of
    /// the hole. `clearance` is the difference of the radii in metres (C++
    /// default 0.1). The [LinkReaction](super::LinkReaction) of the joint holds
    /// two moments of the parallel axes and the normal force of the wall.
    pub fn clearance(
        a: usize,
        b: usize,
        frame_a: Frame,
        frame_b: Frame,
        clearance: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if [frame_a, frame_b]
            .iter()
            .any(|f| !f.rotation.is_finite() || f.rotation.norm() == 0.)
        {
            return None;
        }
        let local = |body: &Body, q: Quat| body.frame().rotation.conjugate() * q.normalized();
        let link = MarkerLink {
            output_a: Quat::IDENTITY,
            a,
            b,
            p1: first.point_to_local(frame_a.position),
            p2: second.point_to_local(frame_b.position),
            mask: [true, false, false],
            rule: MarkerRule::Clearance {
                marker_a: local(first, frame_a.rotation).normalized(),
                axis_b: local(second, frame_b.rotation).rotate(Vec3::Z).normalized(),
                clearance,
            },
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
            output_a: Quat::IDENTITY,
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
    /// difference, because no open belt exists then.
    /// [super::LinkLockPulley] also enforces a phase.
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
            output_a: Quat::IDENTITY,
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
            output_a: first.frame().rotation.conjugate(),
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

/// The open belt of ChLinkLockPulley::Update in the plane of pulley 1, in world axes.
pub(super) struct Belt {
    /// The ends of the upper and of the lower segment, on pulley 1 and on pulley 2.
    pub upper: [Vec3; 2],
    pub lower: [Vec3; 2],
    /// Unit direction from shaft 1 to the upper end on pulley 1.
    pub radial: Vec3,
    /// Distance of the shafts across the direction of shaft 1.
    pub distance: f64,
}

/// The [Belt] about the shaft points `s1` and `s2` with the unit direction `z1` of shaft 1. Its points are not finite
/// when the shafts are closer than the difference of the radii.
pub(super) fn belt(s1: Vec3, z1: Vec3, s2: Vec3, [ra, rb]: [f64; 2]) -> Belt {
    let across = s2 - s1;
    let d21 = across - z1 * z1.dot(across);
    let dir = d21.normalized();
    let distance = d21.norm();
    let gamma = ((ra - rb) / distance).acos();
    let side = z1.cross(dir) * gamma.sin();
    let (up, low) = (dir * gamma.cos() + side, dir * gamma.cos() - side);
    Belt {
        upper: [s1 + up * ra, s1 + d21 + up * rb],
        lower: [s1 + low * ra, s1 + d21 + low * rb],
        radial: up,
        distance,
    }
}

/// Axes of marker 2 of ChLinkLockClearance: Z is the hole axis and X points
/// from the hole center to the pin center. For a centered or purely axial offset
/// choose a tangent perpendicular to Z, including when Z lies along world X.
pub(super) fn clearance_axes(z: Vec3, d: Vec3) -> [Vec3; 3] {
    let across = z.cross(d);
    let y = if across.norm() > 16. * f64::EPSILON * d.norm() {
        across.normalized()
    } else {
        let x = Vec3::X - z * z.x;
        if x.norm() > 1e-6 {
            z.cross(x.cross(z)).normalized()
        } else {
            perpendiculars(z)[0]
        }
    };
    [y.cross(z).normalized(), y, z]
}

/// Rows in the order of the C++ mask: X, Y, Z. The clearance link has the rows
/// E1, E2 and the limit on X. `time` is the simulation time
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
    // The limit of the clearance link pushes only.
    let limited = matches!(link.rule, MarkerRule::Clearance { .. });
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
            let s1 = first.position + qa.rotate(shaft_a);
            let s2 = second.position + qb.rotate(shaft_b);
            let belt = belt(s1, qa.rotate(axis_a).normalized(), s2, [radius_a, radius_b]);
            let [up1, up2] = belt.upper;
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
        MarkerRule::Gear(state) => (
            qb.rotate(link.p2),
            [qb.rotate(state.axis_b), Vec3::ZERO, Vec3::ZERO],
            [0.; 3],
            [0.; 3],
        ),
        MarkerRule::PointSpline { line, tolerance } => {
            let (point, local) =
                spline_frame(line, tolerance, second.point_to_local(p)).ok_or(())?;
            (
                qb.rotate(point),
                local.map(|v| qb.rotate(v)),
                [0.; 3],
                [0.; 3],
            )
        }
        MarkerRule::Clearance {
            marker_a,
            axis_b,
            clearance,
        } => {
            let r2 = qb.rotate(link.p2);
            let axes = clearance_axes(qb.rotate(axis_b), p - (second.position + r2));
            let start = constraints.len();
            let rotation = Rotation::LockRevolute {
                marker_a,
                marker_b: qb.conjugate() * Quat::from_axes(axes[0], axes[1], axes[2]),
            };
            angular_rows(rotation, [link.a, link.b], [qa, qb], dt, constraints)?;
            for row in &mut constraints[start..] {
                row.bias = row.bias.clamp(-speed, speed);
            }
            (r2, axes, [clearance, 0., 0.], [0.; 3])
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
        let gap = d.dot(n) - delta[i];
        // C is clamped alone. The prescribed rate (Ct) is added afterwards.
        // The free distance of a limit is never clamped.
        let bias = if limited {
            jac.iter_mut().for_each(|(_, value)| *value = -*value);
            (-gap / dt).max(-speed)
        } else {
            (gap / dt).clamp(-speed, speed) - rate[i]
        };
        if !bias.is_finite() {
            return Err(());
        }
        constraints.push(if limited {
            Constraint::unilateral(jac, bias)
        } else {
            Constraint::bilateral(jac, bias)
        });
    }
    Ok(())
}

/// The settings of a ChLinkLock subclass with a law, read back from a [Joint] (the getters of the C++ classes).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LinkParameters {
    /// ChLinkLockScrew: `GetThread` (m per turn) and `GetTransmissionRatio` (the thread over 2π, m/rad).
    Screw {
        thread: f64,
        transmission_ratio: f64,
    },
    /// ChLinkLockLinActuator: `GetActuatorFunction` and `GetDistanceOffset` (m).
    LinActuator { law: MotorFunction, offset: f64 },
    /// ChLinkLockTrajectory: `GetTrajectory` (in the axes of B), `GetTimeLaw` and `GetModulationS`.
    Trajectory {
        line: LineSegment,
        law: MotorFunction,
        modulo: bool,
    },
    /// ChLinkLockPointSpline: `GetTrajectory` (in the axes of B) and the nearest-point tolerance.
    PointSpline { line: LineSegment, tolerance: f64 },
    /// ChLinkLockPulley: `GetRadius1/2` (m), `GetTransmissionRatio` (r1 / r2), and `GetPosShaft1/2` and
    /// `GetDirShaft1/2`, the shaft points and unit directions in world axes at the poses of the bodies.
    Pulley {
        radii: [f64; 2],
        transmission_ratio: f64,
        positions: [Vec3; 2],
        directions: [Vec3; 2],
    },
    /// ChLinkLockClearance: `GetClearance` (m).
    Clearance { clearance: f64 },
    /// ChLinkLockGear: the options (`GetTransmissionRatio`, `GetPressureAngle`, `GetPitchAngle`, `GetEpicyclic`,
    /// `GetEnforcePhase`, `GetPhase`), `GetFrameShaft1/2` (in the axes of A and B) and `GetPosShaft1/2` and
    /// `GetDirShaft1/2` in world axes.
    Gear {
        spec: GearSpec,
        frames: [Frame; 2],
        positions: [Vec3; 2],
        directions: [Vec3; 2],
    },
}

impl Joint {
    /// The [LinkParameters] of a screw or of a lock joint with a law, at the poses `bodies`. None for another joint or
    /// a body index out of range.
    pub fn link_parameters(&self, bodies: &[Body]) -> Option<LinkParameters> {
        if let Self::Screw { lead, .. } = *self {
            return Some(LinkParameters::Screw {
                thread: lead,
                transmission_ratio: lead / std::f64::consts::TAU,
            });
        }
        let Self::Marker(link) = *self else {
            return None;
        };
        let (first, second) = pair(link.a, link.b, bodies)?;
        Some(match link.rule {
            MarkerRule::Actuator { law, offset } => LinkParameters::LinActuator { law, offset },
            MarkerRule::Trajectory { line, law, modulo } => {
                LinkParameters::Trajectory { line, law, modulo }
            }
            MarkerRule::PointSpline { line, tolerance } => {
                LinkParameters::PointSpline { line, tolerance }
            }
            MarkerRule::Pulley {
                shaft_a,
                axis_a,
                shaft_b,
                axis_b,
                radius_a,
                radius_b,
            } => LinkParameters::Pulley {
                radii: [radius_a, radius_b],
                transmission_ratio: radius_a / radius_b,
                positions: [
                    first.point_to_world(shaft_a),
                    second.point_to_world(shaft_b),
                ],
                directions: [
                    first.direction_to_world(axis_a),
                    second.direction_to_world(axis_b),
                ],
            },
            MarkerRule::Clearance { clearance, .. } => LinkParameters::Clearance { clearance },
            MarkerRule::Gear(state) => {
                let frames = [state.shaft_a, state.shaft_b];
                let world = [first.frame() * frames[0], second.frame() * frames[1]];
                LinkParameters::Gear {
                    spec: state.spec,
                    frames,
                    positions: world.map(|f| f.position),
                    directions: world.map(|f| f.rotation.rotate(Vec3::Z)),
                }
            }
        })
    }
}
