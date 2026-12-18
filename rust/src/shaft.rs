//! One-dimensional rotational dynamics from ChShaft, ChShaftsGear and
//! ChShaftsClutch in src/chrono/physics. Uses the velocity-level constraint
//! formulation with a projected impulse solve and semi-implicit Euler.

use crate::solver::{Constraint, Psor, SolveError};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shaft {
    /// Rotational inertia in kg·m².
    pub inertia: f64,
    /// Radians, unwrapped.
    pub angle: f64,
    /// Radians per second.
    pub speed: f64,
    /// Applied torque in N·m. Persists until changed.
    pub torque: f64,
    /// Lock to ground, overriding the initial speed.
    pub fixed: bool,
}

#[derive(Clone, Copy, Debug)]
pub enum Link {
    /// Ideal gear. The signed ratio is speed_b / speed_a.
    Gear { a: usize, b: usize, ratio: f64 },
    /// Symmetric friction torque limit in N·m, multiplied by modulation between zero and one.
    Clutch {
        a: usize,
        b: usize,
        capacity: f64,
        modulation: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidStep,
    InvalidShaft(usize),
    InvalidLink(usize),
    Solve(SolveError),
    NoConvergence,
    Overflow,
}

/// Advance coupled shafts by dt seconds. Returns the reaction multiplier
/// per link in N·m. The reaction on b is minus this value, and on a it is
/// this value times the gear ratio (one for clutches). Two grounded shafts
/// have zero link reaction by convention. Errors leave all shafts unchanged.
pub fn step(shafts: &mut [Shaft], links: &[Link], dt: f64) -> Result<Vec<f64>, Error> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err(Error::InvalidStep);
    }
    let mut inverse = Vec::with_capacity(shafts.len());
    let mut free = Vec::with_capacity(shafts.len());
    for (i, shaft) in shafts.iter().enumerate() {
        if !shaft.inertia.is_finite()
            || shaft.inertia <= 0.0
            || !shaft.speed.is_finite()
            || !shaft.angle.is_finite()
            || !shaft.torque.is_finite()
        {
            return Err(Error::InvalidShaft(i));
        }
        if shaft.fixed {
            inverse.push(0.0);
            free.push(0.0);
        } else {
            inverse.push(1.0 / shaft.inertia);
            free.push(shaft.speed + dt * shaft.torque / shaft.inertia);
        }
    }
    let mut rows = Vec::new();
    let mut active = Vec::new();
    for (i, &link) in links.iter().enumerate() {
        let (a, b, row) = match link {
            Link::Gear { a, b, ratio } => {
                if !ratio.is_finite() || ratio == 0.0 {
                    return Err(Error::InvalidLink(i));
                }
                (
                    a,
                    b,
                    Constraint::bilateral(vec![(a, ratio), (b, -1.0)], 0.0),
                )
            }
            Link::Clutch {
                a,
                b,
                capacity,
                modulation,
            } => {
                let limit = capacity * modulation * dt;
                if !limit.is_finite() || capacity < 0.0 || !(0.0..=1.0).contains(&modulation) {
                    return Err(Error::InvalidLink(i));
                }
                (
                    a,
                    b,
                    Constraint::bounded(vec![(a, 1.0), (b, -1.0)], 0.0, -limit, limit),
                )
            }
        };
        if a >= shafts.len() || b >= shafts.len() || a == b {
            return Err(Error::InvalidLink(i));
        }
        if !shafts[a].fixed || !shafts[b].fixed {
            active.push(i);
            rows.push(row);
        }
    }

    let solver = Psor {
        tolerance: 1e-10,
        max_iterations: 500,
        ..Psor::default()
    };
    let result = solver
        .solve(&inverse, &free, &mut rows)
        .map_err(Error::Solve)?;
    if !result.converged {
        return Err(Error::NoConvergence);
    }
    let mut reactions = vec![0.0; links.len()];
    for (i, row) in active.into_iter().zip(rows) {
        reactions[i] = row.lambda / dt;
        if !reactions[i].is_finite() {
            return Err(Error::Overflow);
        }
    }
    if shafts
        .iter()
        .zip(&result.velocity)
        .any(|(s, v)| !(s.angle + dt * v).is_finite())
    {
        return Err(Error::Overflow);
    }
    for (shaft, speed) in shafts.iter_mut().zip(result.velocity) {
        shaft.speed = speed;
        shaft.angle += dt * speed;
    }
    Ok(reactions)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SHAFT: Shaft = Shaft {
        inertia: 1.0,
        angle: 0.0,
        speed: 0.0,
        torque: 0.0,
        fixed: false,
    };

    #[test]
    fn reversed_gear_reflects_output_inertia() {
        let mut shafts = [
            Shaft {
                torque: 10.0,
                ..SHAFT
            },
            SHAFT,
        ];
        let links = [Link::Gear {
            a: 0,
            b: 1,
            ratio: -2.0,
        }];
        let reaction = step(&mut shafts, &links, 0.5).unwrap();
        // Reflected inertia is 1 + 2² = 5. Acceleration is 2 rad/s².
        assert_eq!(reaction, [4.0]);
        assert_eq!(shafts[0].speed, 1.0);
        assert_eq!(shafts[1].speed, -2.0);
        assert_eq!(shafts[1].angle, -1.0);
    }

    #[test]
    fn clutch_slips_then_sticks_without_reversing() {
        let mut shafts = [
            Shaft {
                speed: 3.0,
                ..SHAFT
            },
            SHAFT,
        ];
        let links = [Link::Clutch {
            a: 0,
            b: 1,
            capacity: 4.0,
            modulation: 0.5,
        }];
        assert_eq!(step(&mut shafts, &links, 0.5).unwrap(), [-2.0]);
        assert_eq!([shafts[0].speed, shafts[1].speed], [2.0, 1.0]);
        assert_eq!(step(&mut shafts, &links, 0.5).unwrap(), [-1.0]);
        assert_eq!([shafts[0].speed, shafts[1].speed], [1.5, 1.5]);
    }

    #[test]
    fn clutch_brakes_a_gear_train_against_ground() {
        let mut shafts = [
            Shaft {
                torque: 12.0,
                ..SHAFT
            },
            SHAFT,
            Shaft {
                fixed: true,
                ..SHAFT
            },
        ];
        let links = [
            Link::Gear {
                a: 0,
                b: 1,
                ratio: 1.0,
            },
            Link::Clutch {
                a: 1,
                b: 2,
                capacity: 4.0,
                modulation: 1.0,
            },
        ];
        let reaction = step(&mut shafts, &links, 0.5).unwrap();
        assert_eq!(reaction, [-8.0, -4.0]);
        assert_eq!(shafts.map(|s| s.speed), [2.0, 2.0, 0.0]);
    }

    #[test]
    fn invalid_link_and_overflow_leave_state_intact() {
        let mut shafts = [Shaft {
            speed: f64::MAX,
            ..SHAFT
        }];
        let initial = shafts;
        let bad = Link::Gear {
            a: 0,
            b: 2,
            ratio: 2.0,
        };
        assert_eq!(step(&mut shafts, &[bad], 1.0), Err(Error::InvalidLink(0)));
        assert_eq!(step(&mut shafts, &[], 2.0), Err(Error::Overflow));
        assert_eq!(shafts, initial);
    }
}
