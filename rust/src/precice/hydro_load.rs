//! One step of a [System] that carries the added mass of
//! `ChLoadHydrodynamics` ([AddedMass]) on some of its bodies.
//!
//! The added mass acts on the bodies as the generalized force
//! `F = f_c - M_a (u⁺ - u) / h`, with the velocity-dependent part `f_c` and
//! the matrix `M_a` at the start of the step, which the Euler implicit
//! linearized step of the C++ solves together with the other rows. Without
//! contacts the end velocities of a step are affine in the applied forces,
//! `u⁺ = u₀ + G F`, so `F` follows from the dense system
//! `(I + M_a G / h) F = f_c - M_a (u₀ - u) / h`. The columns of `G` are the
//! responses of trial copies of the system to one load each. The step with
//! `F` applied must then give the acceleration that `F` was solved for; a
//! system whose response is not affine (contacts) fails that check and is
//! rejected with the state unchanged.
use super::Error;
use crate::dense::solve_general;
use crate::math::Vec3;
use crate::physics::System;
use crate::tdpf::added_mass::{AddedMass, Pose};

/// Largest accepted mismatch between the applied reaction and the one of the
/// accelerations of the step, relative to the largest reaction component.
const RESIDUAL: f64 = 1e-8;

/// Velocity coordinates of ChBody: COM velocity in world axes and angular
/// velocity in COM axes.
fn velocities(system: &System, ids: &[usize], rotations: &[Pose]) -> Vec<f64> {
    let mut out = Vec::with_capacity(6 * ids.len());
    for (&id, pose) in ids.iter().zip(rotations) {
        let b = &system.bodies()[id];
        let w = pose.com.rotation.conjugate().rotate(b.angular_velocity);
        out.extend([b.velocity.x, b.velocity.y, b.velocity.z, w.x, w.y, w.z]);
    }
    out
}

/// Advances `system` by `h` (s) with the added mass on the bodies `ids`;
/// `advance` is the step without it. A failure leaves the system unchanged.
pub(super) fn step(
    system: &mut System,
    load: &AddedMass,
    ids: &[usize],
    h: f64,
    advance: &dyn Fn(&mut System, f64) -> Result<(), Error>,
) -> Result<(), Error> {
    let mut poses = Vec::with_capacity(ids.len());
    let mut active = Vec::new();
    for (k, &id) in ids.iter().enumerate() {
        let b = system.body(id).ok_or(Error::State)?;
        // Inactive bodies have no velocity unknowns.
        let moving = b.is_active();
        if moving {
            // A speed limit clamps the velocities before the step.
            if b.limit_speed {
                return Err(Error::Solver);
            }
            active.extend(6 * k..6 * k + 6);
        }
        poses.push(Pose {
            com: crate::math::Frame::new(b.position, b.orientation.normalized()),
            reference: b.reference_moving_frame().frame,
            angular_velocity: if moving {
                b.angular_velocity
            } else {
                Vec3::ZERO
            },
        });
    }
    let n6 = 6 * ids.len();
    let m = load.matrix(&poses).ok_or(Error::State)?;
    let fc = load.force(&poses).ok_or(Error::State)?;
    let start = velocities(system, ids, &poses);
    let run = |force: &[f64]| -> Result<System, Error> {
        let mut trial = system.clone();
        for (k, &id) in ids.iter().enumerate() {
            let f = &force[6 * k..6 * k + 6];
            let b = trial.body_mut(id).ok_or(Error::State)?;
            b.apply_force(Vec3::new(f[0], f[1], f[2]));
            b.apply_torque(poses[k].com.rotation.rotate(Vec3::new(f[3], f[4], f[5])));
        }
        advance(&mut trial, h)?;
        Ok(trial)
    };
    // -M_a (u - u_start) / h of the active rows.
    let reaction = |u: &[f64]| -> Vec<f64> {
        active
            .iter()
            .map(|&r| {
                active
                    .iter()
                    .fold(0., |s, &c| s - m[r * n6 + c] * (u[c] - start[c]) / h)
            })
            .collect()
    };
    let free = velocities(&run(&vec![0.; n6])?, ids, &poses);
    let n = active.len();
    let mut a = vec![0.; n * n];
    for (j, &c) in active.iter().enumerate() {
        // A load that alone changes its velocity by one unit.
        let b = &system.bodies()[ids[c / 6]];
        let inertia = [
            b.mass(),
            b.mass(),
            b.mass(),
            b.inertia.x,
            b.inertia.y,
            b.inertia.z,
        ][c % 6];
        let size = inertia / h;
        let mut unit = vec![0.; n6];
        unit[c] = size;
        let u = velocities(&run(&unit)?, ids, &poses);
        for (i, &r) in active.iter().enumerate() {
            a[i * n + j] = active.iter().fold(f64::from(i == j), |s, &q| {
                s + m[r * n6 + q] * (u[q] - free[q]) / (h * size)
            });
        }
    }
    // The reaction that the accelerations of the step ask for, per active row.
    let target = |u: &[f64]| -> Vec<f64> {
        let mut out = reaction(u);
        for (x, &r) in out.iter_mut().zip(&active) {
            *x += fc[r];
        }
        out
    };
    let mut force = vec![0.; n6];
    let mut end = run(&force)?;
    let mut mismatch = target(&free);
    // The second pass refines the first: an added mass far above the body
    // mass leaves its rounding in the small difference of large forces.
    for _ in 0..2 {
        if n == 0 {
            break;
        }
        let change = solve_general(&a, &mismatch, n).ok_or(Error::Solver)?;
        for (&r, x) in active.iter().zip(&change) {
            force[r] += x;
        }
        end = run(&force)?;
        mismatch = target(&velocities(&end, ids, &poses));
        for (x, &r) in mismatch.iter_mut().zip(&active) {
            *x -= force[r];
        }
    }
    let scale = force.iter().fold(0f64, |s, x| s.max(x.abs()));
    // False for a NaN as well.
    if !mismatch.iter().all(|x| x.abs() <= RESIDUAL * scale) {
        return Err(Error::Solver);
    }
    *system = end;
    Ok(())
}
