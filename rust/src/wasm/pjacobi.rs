//! Standalone projected Jacobi. INPUT holds little-endian f64 values:
//! inverse masses, free velocities, then each row's flags, lower, upper, bias,
//! compliance, initial impulse, entry count and (index, coefficient) pairs.
//! Contact solves append one slide coefficient per contact or the triple
//! (slide, roll, spin) per contact for the resistance entry point.

use super::geometry::{index, DATA, INPUT};
use crate::solver::{Constraint, PJacobi, SolveError};

#[no_mangle]
pub extern "C" fn solve_pjacobi(
    n: usize,
    rows: usize,
    entries: usize,
    max_iterations: usize,
    tolerance: f64,
    omega: f64,
    sharpness: f64,
    warm_start: u32,
) -> i32 {
    solve_pjacobi_contacts(
        n,
        rows,
        entries,
        max_iterations,
        tolerance,
        omega,
        sharpness,
        warm_start,
        0,
    )
}

macro_rules! contact_export {
    ($name:ident, $width:literal) => {
        #[no_mangle]
        pub extern "C" fn $name(
            n: usize,
            rows: usize,
            entries: usize,
            max_iterations: usize,
            tolerance: f64,
            omega: f64,
            sharpness: f64,
            warm_start: u32,
            contacts: usize,
        ) -> i32 {
            if !(1..=100_000).contains(&n)
                || rows > 100_000
                || contacts > rows / 3
                || entries > 1_000_000
                || !(1..=100_000).contains(&max_iterations)
                || rows + entries > 100_000_000 / max_iterations
                || warm_start > 1
            {
                return -1;
            }
            let solver = PJacobi {
                max_iterations,
                tolerance,
                omega,
                sharpness,
                warm_start: warm_start != 0,
            };
            INPUT.with_borrow(|input| {
                if input.len() != 8 * (2 * n + 7 * rows + 2 * entries + $width * contacts) {
                    return -1;
                }
                solve(input, n, rows, entries, contacts, $width, solver).unwrap_or(-1)
            })
        }
    };
}

contact_export!(solve_pjacobi_contacts, 1);
contact_export!(solve_pjacobi_resistance, 3);

fn solve(
    input: &[u8],
    n: usize,
    rows: usize,
    mut entries: usize,
    contacts: usize,
    width: usize,
    solver: PJacobi,
) -> Option<i32> {
    let mut values = input
        .as_chunks::<8>()
        .0
        .iter()
        .map(|v| f64::from_le_bytes(*v));
    let inverse_mass: Vec<_> = values.by_ref().take(n).collect();
    let free: Vec<_> = values.by_ref().take(n).collect();
    let mut constraints = Vec::with_capacity(rows);
    for _ in 0..rows {
        // Bit 0 selects unilateral. Bits 1 and 2 indicate finite bounds.
        let flags = index(values.next()?)?;
        let lower = values.next()?;
        let upper = values.next()?;
        if !lower.is_finite()
            || !upper.is_finite()
            || (flags & 2 == 0 && lower != 0.)
            || (flags & 4 == 0 && upper != 0.)
        {
            return None;
        }
        let bias = values.next()?;
        let compliance = values.next()?;
        let lambda = values.next()?;
        let count = index(values.next()?)?;
        entries = entries.checked_sub(count)?;
        if count > n || !lambda.is_finite() {
            return None;
        }
        let mut jacobian = Vec::with_capacity(count);
        for _ in 0..count {
            jacobian.push((index(values.next()?)?, values.next()?));
        }
        let mut row = match flags {
            0 => Constraint::bilateral(jacobian, bias),
            1 => Constraint::unilateral(jacobian, bias),
            2 => Constraint::bounded(jacobian, bias, lower, f64::INFINITY),
            4 => Constraint::bounded(jacobian, bias, f64::NEG_INFINITY, upper),
            6 => Constraint::bounded(jacobian, bias, lower, upper),
            _ => return None,
        };
        row.compliance = compliance;
        row.lambda = lambda;
        constraints.push(row);
    }
    if entries != 0 {
        return None;
    }
    let solution = if contacts == 0 {
        solver.solve(&inverse_mass, &free, &mut constraints)
    } else if width == 3 {
        let mut joint_rows = rows;
        let mut friction = Vec::with_capacity(contacts);
        for _ in 0..contacts {
            let mu = [values.next()?, values.next()?, values.next()?];
            joint_rows = joint_rows.checked_sub(if mu[1] > 0. || mu[2] > 0. { 6 } else { 3 })?;
            friction.push(mu);
        }
        solver.solve_resistance(
            &inverse_mass,
            &free,
            &mut constraints,
            joint_rows,
            &friction,
        )
    } else {
        let friction: Vec<_> = values.collect();
        solver.solve_contacts(
            &inverse_mass,
            &free,
            &mut constraints,
            rows - 3 * contacts,
            &friction,
        )
    };
    let result = match solution {
        Ok(result) => result,
        Err(SolveError::SingularConstraint(_)) => return Some(-2),
        Err(SolveError::NumericalOverflow) => return Some(-3),
        Err(_) => return None,
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            result.iterations as f64,
            result.max_violation,
            result.max_delta,
            f64::from(result.converged),
        ]);
        out.extend(result.velocity);
        out.extend(constraints.iter().map(|row| row.lambda));
        Some(out.len() as i32)
    })
}
