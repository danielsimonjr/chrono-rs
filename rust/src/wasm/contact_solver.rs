//! Standalone coupled contact solve. The rigid world is never borrowed.

use super::geometry::DATA;
use crate::solver::{Bb, Constraint};

/// DATA contains the inverse masses, free velocities, dense rows (Jacobian,
/// bias, compliance, initial impulse, cohesion), then slide/roll/spin triples.
/// On success replace it with velocities, impulses, iterations, relative
/// residual and convergence flag. Return zero on error without changing DATA.
#[no_mangle]
pub extern "C" fn solve_contact_rows(
    dofs: usize,
    rows: usize,
    contacts: usize,
    max_iterations: usize,
    tolerance: f64,
    warm_start: u32,
) -> usize {
    // Bound both the input size and the expanded (index, value) Jacobian
    // before any dimension products or allocations on wasm32.
    if !(1..=4096).contains(&dofs)
        || !(1..=4096).contains(&rows)
        || dofs * rows > 1_048_576
        || !(1..=rows / 3).contains(&contacts)
        || !(1..=10_000).contains(&max_iterations)
        || !tolerance.is_finite()
        || tolerance < 0.
        || warm_start > 1
    {
        return 0;
    }
    let solver = Bb {
        max_iterations,
        tolerance,
        warm_start: warm_start != 0,
        precondition: false,
    };
    DATA.with_borrow_mut(|data| solve(data, dofs, rows, contacts, solver).unwrap_or(0))
}

fn solve(
    data: &mut Vec<f64>,
    dofs: usize,
    rows: usize,
    contacts: usize,
    solver: Bb,
) -> Option<usize> {
    let width = dofs + 4;
    if data.len() != 2 * dofs + rows * width + 3 * contacts || !data.iter().all(|x| x.is_finite()) {
        return None;
    }
    let (inverse_mass, rest) = data.split_at(dofs);
    let (free_velocity, rest) = rest.split_at(dofs);
    let (matrix, coefficients) = rest.split_at(rows * width);
    let friction = coefficients.as_chunks::<3>().0;
    let mut records = matrix.chunks_exact(width);
    let mut constraints = Vec::new();
    constraints.try_reserve_exact(rows).ok()?;
    for &[slide, roll, spin] in friction {
        if slide < 0. || roll < 0. || spin < 0. {
            return None;
        }
        let size = if roll > 0. || spin > 0. { 6 } else { 3 };
        for i in 0..size {
            let (values, tail) = records.next()?.split_at(dofs);
            let &[bias, compliance, lambda, cohesion] = tail else {
                return None;
            };
            if cohesion < 0. || (i != 0 && cohesion != 0.) {
                return None;
            }
            // Preserve zero entries and their order for the solver's
            // six-component rigid body dot products.
            let mut jacobian = Vec::new();
            jacobian.try_reserve_exact(dofs).ok()?;
            jacobian.extend(values.iter().copied().enumerate());
            let mut row = if i == 0 {
                Constraint::bounded(jacobian, bias, -cohesion, f64::INFINITY)
            } else {
                Constraint::bilateral(jacobian, bias)
            };
            row.compliance = compliance;
            row.lambda = lambda;
            constraints.push(row);
        }
    }
    if records.next().is_some() {
        return None;
    }
    let result = solver
        .solve_contacts(inverse_mass, free_velocity, &mut constraints, 0, friction)
        .ok()?;
    data.clear();
    data.extend(result.velocity);
    data.extend(constraints.iter().map(|row| row.lambda));
    data.extend([
        result.iterations as f64,
        result.max_violation,
        f64::from(result.converged),
    ]);
    Some(data.len())
}
