//! Rigid constraints following ChLinkDistance, ChLinkRevolute and ChLinkLock.
//! Velocities combine world translations with body-local angular components,
//! keeping the principal inertia block diagonal even for rotated bodies.
use crate::{
    math::{Quat, Vec3},
    physics::Body,
    solver::{Bb, Constraint, Psor},
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mode {
    Rod,
    MaxDistance,
    MinDistance,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Joint {
    Distance {
        a: usize,
        b: usize,
        length: f64,
        mode: Mode,
    },
    /// Coincident local anchor points with optional angular restrictions.
    Anchored {
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        rotation: Rotation,
    },
    /// Constrain the center to a fixed line, leaving rotation free.
    Guide {
        body: usize,
        origin: Vec3,
        axis: Vec3,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Rotation {
    Free,
    /// Unit hinge axes in the respective body frames.
    Hinge {
        axis_a: Vec3,
        axis_b: Vec3,
    },
    /// Initial orientation of B relative to A.
    Locked(Quat),
}

fn pair(a: usize, b: usize, bodies: &[Body]) -> Option<(&Body, &Body)> {
    let (first, second) = (bodies.get(a)?, bodies.get(b)?);
    if a == b
        || (first.fixed && second.fixed)
        || [first, second].iter().any(|body| {
            !body.position.is_finite()
                || !body.orientation.is_finite()
                || body.orientation.norm() == 0.0
        })
    {
        return None;
    }
    Some((first, second))
}

impl Joint {
    fn anchored(
        a: usize,
        b: usize,
        point: Vec3,
        bodies: &[Body],
        rotation: Rotation,
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let local_a = first.frame().inverse_transform_point(point);
        let local_b = second.frame().inverse_transform_point(point);
        (local_a.is_finite() && local_b.is_finite()).then_some(Self::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation,
        })
    }

    /// Keep a world point shared between two bodies, allowing free rotation.
    pub fn spherical(a: usize, b: usize, point: Vec3, bodies: &[Body]) -> Option<Self> {
        Self::anchored(a, b, point, bodies, Rotation::Free)
    }

    /// Allow relative rotation about a world axis through the specified point.
    pub fn revolute(a: usize, b: usize, point: Vec3, axis: Vec3, bodies: &[Body]) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE {
            return None;
        }
        let axis = axis.normalized();
        let rotation = Rotation::Hinge {
            axis_a: first.frame().rotation.conjugate().rotate(axis),
            axis_b: second.frame().rotation.conjugate().rotate(axis),
        };
        Self::anchored(a, b, point, bodies, rotation)
    }

    /// Preserve the initial relative pose, constraining all six relative DOFs.
    pub fn weld(a: usize, b: usize, bodies: &[Body]) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        // Prefer the moving body's center when welding to ground, eliminating
        // coupling between angular and linear constraint rows.
        let point = if first.fixed {
            second.position
        } else if second.fixed {
            first.position
        } else {
            first.position * 0.5 + second.position * 0.5
        };
        let relative = first.frame().rotation.conjugate() * second.frame().rotation;
        Self::anchored(a, b, point, bodies, Rotation::Locked(relative))
    }
}

/// Algorithm for projecting the trial rigid-body velocities.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Solver {
    #[default]
    Psor,
    BarzilaiBorwein,
}

fn components(base: usize, n: Vec3) -> [(usize, f64); 3] {
    [(base, n.x), (base + 1, n.y), (base + 2, n.z)]
}

fn row(id: usize, n: Vec3) -> Vec<(usize, f64)> {
    components(6 * id, n).to_vec()
}

fn perpendiculars(axis: Vec3) -> [Vec3; 2] {
    let u = axis
        .cross(if axis.x.abs() < 0.8 { Vec3::X } else { Vec3::Y })
        .normalized();
    [u, axis.cross(u)]
}

fn angular_rows(
    rotation: Rotation,
    indices: [usize; 2],
    orientations: [Quat; 2],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let [a, b] = indices;
    let [qa, qb] = orientations;
    let mut add = |n: Vec3, error: Vec3| {
        let mut jac = components(6 * a + 3, qa.conjugate().rotate(-n)).to_vec();
        jac.extend(components(6 * b + 3, qb.conjugate().rotate(n)));
        constraints.push(Constraint::bilateral(jac, error.dot(n) / dt));
    };
    match rotation {
        Rotation::Free => (),
        Rotation::Hinge { axis_a, axis_b } => {
            if !axis_a.is_finite()
                || !axis_b.is_finite()
                || axis_a.norm() == 0.
                || axis_b.norm() == 0.
            {
                return Err(());
            }
            let x = qa.rotate(axis_a.normalized());
            let y = qb.rotate(axis_b.normalized());
            let basis = perpendiculars(x);
            let cross = x.cross(y);
            let dot = x.dot(y);
            let error = if cross.norm() > 0.0 {
                cross.normalized() * cross.norm().atan2(dot)
            } else if dot < 0.0 {
                basis[0] * std::f64::consts::PI
            } else {
                Vec3::ZERO
            };
            for n in basis {
                add(n, error);
            }
        }
        Rotation::Locked(relative) => {
            if !relative.is_finite() || relative.norm() == 0. {
                return Err(());
            }
            let delta = qb * (qa * relative.normalized()).conjugate();
            // Shortest rotation mapping the desired frame into the actual one.
            let v = if delta.w < 0.0 {
                -delta.vector()
            } else {
                delta.vector()
            };
            let error = v.normalized() * (2.0 * v.norm().atan2(delta.w.abs()));
            for n in [Vec3::X, Vec3::Y, Vec3::Z] {
                add(n, error);
            }
        }
    }
    Ok(())
}

// Solve J*v + C(q)/dt = 0 (or >= 0 for limits), then correct the trial drift.
pub(crate) fn project(
    solver: Solver,
    joints: &[Joint],
    previous: &[Body],
    bodies: &mut [Body],
    dt: f64,
) -> Result<(), ()> {
    if joints.is_empty() {
        return Ok(());
    }
    let mut inv = Vec::with_capacity(6 * bodies.len());
    let mut free = Vec::with_capacity(6 * bodies.len());
    let initial = |id: usize| previous.get(id).map(|body| body.position).ok_or(());
    for (body, old) in bodies.iter().zip(previous) {
        if body.fixed {
            free.extend([0.; 6]);
            inv.extend([0.; 6]);
        } else {
            let v = body.velocity;
            let w = old
                .frame()
                .rotation
                .conjugate()
                .rotate(body.angular_velocity);
            free.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
            inv.extend([1.0 / body.mass(); 3]);
            let i = body.inertia;
            inv.extend([1.0 / i.x, 1.0 / i.y, 1.0 / i.z]);
        }
    }
    let mut constraints = Vec::new();
    for &joint in joints {
        match joint {
            Joint::Distance { a, b, length, mode } => {
                let delta = initial(a)? - initial(b)?;
                let d = delta.norm();
                if a == b || !length.is_finite() || length <= 0.0 || !d.is_finite() {
                    return Err(());
                }
                let sign = if mode == Mode::MaxDistance { -1.0 } else { 1.0 };
                let n = if d == 0.0 {
                    let trial = bodies[a].position - bodies[b].position;
                    if mode != Mode::MaxDistance {
                        return Err(());
                    }
                    if trial.norm() <= length {
                        continue;
                    }
                    trial.normalized() * sign
                } else {
                    delta * (sign / d)
                };
                let mut jac = row(a, n);
                jac.extend(row(b, -n));
                let bias = sign * (d - length) / dt;
                constraints.push(if mode == Mode::Rod {
                    Constraint::bilateral(jac, bias)
                } else {
                    Constraint::unilateral(jac, bias)
                });
            }
            Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation,
            } => {
                let (first, second) = pair(a, b, previous).ok_or(())?;
                let qa = first.frame().rotation;
                let qb = second.frame().rotation;
                let ra = qa.rotate(local_a);
                let rb = qb.rotate(local_b);
                let error = (first.position - second.position) + (ra - rb);
                // d(p + R*r)/dt = v + omega x (R*r). Transform the
                // angular Jacobian into each body's principal frame.
                for n in [Vec3::X, Vec3::Y, Vec3::Z] {
                    let mut jac = row(a, n);
                    jac.extend(components(6 * a + 3, qa.conjugate().rotate(ra.cross(n))));
                    jac.extend(row(b, -n));
                    jac.extend(components(6 * b + 3, qb.conjugate().rotate(rb.cross(-n))));
                    constraints.push(Constraint::bilateral(jac, error.dot(n) / dt));
                }
                angular_rows(rotation, [a, b], [qa, qb], dt, &mut constraints)?;
            }
            Joint::Guide { body, origin, axis } => {
                let offset = initial(body)? - origin;
                if !origin.is_finite() || !axis.norm().is_finite() || axis.norm() == 0.0 {
                    return Err(());
                }
                let axis = axis.normalized();
                for n in perpendiculars(axis) {
                    constraints.push(Constraint::bilateral(row(body, n), offset.dot(n) / dt));
                }
            }
        }
    }
    if constraints.is_empty() {
        return Ok(());
    }
    let solution = match solver {
        Solver::Psor => Psor {
            tolerance: 1e-10,
            max_iterations: 256,
            ..Psor::default()
        }
        .solve(&inv, &free, &mut constraints),
        Solver::BarzilaiBorwein => Bb {
            max_iterations: 256,
            ..Bb::default()
        }
        .solve(&inv, &free, &mut constraints),
    }
    .map_err(|_| ())?;
    if !solution.converged {
        return Err(());
    }
    for ((body, old), v) in bodies
        .iter_mut()
        .zip(previous)
        .zip(solution.velocity.chunks_exact(6))
    {
        if !body.fixed {
            let velocity = Vec3::new(v[0], v[1], v[2]);
            body.position = old.position + velocity * dt;
            let q = old.frame().rotation;
            let omega = Vec3::new(v[3], v[4], v[5]);
            let angle = omega.norm() * dt;
            if !angle.is_finite() {
                return Err(());
            }
            body.angular_velocity = q.rotate(omega);
            body.orientation = (q * Quat::from_axis_angle(omega, angle)).normalized();
            body.velocity = velocity;
            if !body.position.is_finite() {
                return Err(());
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::System;

    fn fixture(position: Vec3) -> System {
        let mut system = System::default();
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        system.add_body(ground);
        system.add_body(Body::new(2., position).unwrap());
        system
    }

    #[test]
    fn spherical_pendulum_uses_parallel_axis_inertia() {
        for solver in [Solver::Psor, Solver::BarzilaiBorwein] {
            let mut system = fixture(Vec3::X);
            system.joint_solver = solver;
            system.gravity = -Vec3::Y * 9.;
            let joint = Joint::spherical(0, 1, Vec3::ZERO, system.bodies()).unwrap();
            system.joints.push(joint);
            system.step(0.001).unwrap();
            let bob = system.body(1).unwrap();
            // Torque -18 Nm, inertia about pivot 1 + 2 kg m².
            assert!((bob.angular_velocity.z + 0.006).abs() < 1e-9);
            assert!((bob.velocity.y + 0.006).abs() < 1e-9);
            for _ in 0..500 {
                system.step(0.001).unwrap();
            }
            let bob = system.body(1).unwrap();
            assert!(bob.position.y < -0.5);
            assert!(bob.frame().transform_point(-Vec3::X).norm() < 1e-5);
        }
    }

    #[test]
    fn revolute_uses_local_inertia_and_only_permits_axis_spin() {
        let mut system = fixture(Vec3::ZERO);
        let body = system.body_mut(1).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        body.inertia = Vec3::new(2., 3., 4.);
        body.apply_torque(Vec3::new(4., 2., 6.));
        let joint = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, system.bodies()).unwrap();
        system.joints.push(joint);
        system.step(0.1).unwrap();
        let body = system.body(1).unwrap();
        assert!((body.angular_velocity - Vec3::Z * 0.3).norm() < 1e-10);
        let expected = Vec3::new(0.03_f64.cos(), 0.03_f64.sin(), 0.);
        assert!((body.orientation.rotate(Vec3::Z) - expected).norm() < 1e-10);
    }

    #[test]
    fn weld_preserves_initial_transform_and_transmits_torque() {
        let mut system = fixture(Vec3::X);
        system.body_mut(0).unwrap().fixed = false;
        let relative = Quat::from_axis_angle(Vec3::X, 0.7);
        system.body_mut(1).unwrap().orientation = relative;
        let joint = Joint::weld(0, 1, system.bodies()).unwrap();
        system.joints.push(joint);
        system.body_mut(0).unwrap().apply_torque(Vec3::Z * 10.);
        for _ in 0..100 {
            system.step(0.001).unwrap();
        }
        let a = system.body(0).unwrap();
        let b = system.body(1).unwrap();
        assert!(b.angular_velocity.z > 0.);
        assert!((a.angular_velocity - b.angular_velocity).norm() < 1e-9);
        assert!((a.frame().transform_point(Vec3::X) - b.position).norm() < 1e-9);
        assert!(
            ((a.orientation * relative).rotate(Vec3::Y) - b.orientation.rotate(Vec3::Y)).norm()
                < 1e-9
        );
    }

    #[test]
    fn rejects_invalid_joint_definitions() {
        let s = fixture(Vec3::ZERO);
        assert!(Joint::weld(0, 0, s.bodies()).is_none());
        assert!(Joint::spherical(0, 2, Vec3::ZERO, s.bodies()).is_none());
        assert!(Joint::revolute(0, 1, Vec3::ZERO, Vec3::ZERO, s.bodies()).is_none());
    }
}
