//! Center-of-mass variant of ChLinkDistance and world-axis translation guides.
use crate::{
    math::Vec3,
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
    /// Constrain the center to a fixed line, leaving rotation free.
    Guide {
        body: usize,
        origin: Vec3,
        axis: Vec3,
    },
}

/// Algorithm for projecting the trial rigid-body velocities.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Solver {
    #[default]
    Psor,
    BarzilaiBorwein,
}

fn row(id: usize, n: Vec3) -> Vec<(usize, f64)> {
    vec![(3 * id, n.x), (3 * id + 1, n.y), (3 * id + 2, n.z)]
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
    let mut inv = Vec::with_capacity(3 * bodies.len());
    let mut free = Vec::with_capacity(3 * bodies.len());
    let initial = |id: usize| previous.get(id).map(|body| body.position).ok_or(());
    for body in bodies.iter() {
        let v = if body.fixed {
            Vec3::ZERO
        } else {
            body.velocity
        };
        free.extend([v.x, v.y, v.z]);
        inv.extend([if body.fixed { 0.0 } else { 1.0 / body.mass() }; 3]);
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
            Joint::Guide { body, origin, axis } => {
                let offset = initial(body)? - origin;
                if !origin.is_finite() || !axis.norm().is_finite() || axis.norm() == 0.0 {
                    return Err(());
                }
                let axis = axis.normalized();
                let u = axis
                    .cross(if axis.x.abs() < 0.8 { Vec3::X } else { Vec3::Y })
                    .normalized();
                for n in [u, axis.cross(u)] {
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
            ..Psor::default()
        }
        .solve(&inv, &free, &mut constraints),
        Solver::BarzilaiBorwein => Bb::default().solve(&inv, &free, &mut constraints),
    }
    .map_err(|_| ())?;
    if !solution.converged {
        return Err(());
    }
    for (body, v) in bodies.iter_mut().zip(solution.velocity.chunks_exact(3)) {
        if !body.fixed {
            let velocity = Vec3::new(v[0], v[1], v[2]);
            body.position += (velocity - body.velocity) * dt;
            body.velocity = velocity;
            if !body.position.is_finite() {
                return Err(());
            }
        }
    }
    Ok(())
}
