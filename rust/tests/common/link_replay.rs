//! Shared replay of a link table against the C++ reference. The table has one row per
//! sampled step: scene, step, time, then for both bodies position, rotation (w x y z),
//! velocity and world angular velocity, then the multipliers of link 0, then for both bodies
//! the constraint force (world axes) and torque (body axes at the start of the step) that
//! follow from the momentum change. A fixed body reports zero loads.
//!
//! Each scene also checks the loads of the link against the momentum balance, restarts from
//! a checkpoint at `restart` and expects the continuation to match bit for bit, and reports
//! every sample outside the tolerance at the end. Pose and velocity use `state_tolerance`.
//! A multiplier or load is mass * dv / dt, so its tolerance is the velocity tolerance times
//! the largest mass over the step, plus 1e-11 relative.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::System,
};

pub const DT: f64 = 5e-4;
pub const G: f64 = -9.80665;

pub struct Spec {
    pub name: &'static str,
    pub csv: &'static str,
    pub steps: u32,
    pub restart: u32,
    pub stride: u32,
    /// Multiplier count of each scene; the last entry applies to the remaining scenes.
    pub multipliers: &'static [usize],
    pub state_tolerance: f64,
}

/// [replay_impacts] without a separate limit for impact rows.
#[allow(dead_code)]
pub fn replay(spec: &Spec, worlds: impl IntoIterator<Item = System>) {
    replay_impacts(spec, None, worlds);
}

/// Replay the table. `impact` is the column of a one-sided multiplier and a velocity tolerance. That tolerance replaces
/// `state_tolerance` for the velocities, multipliers and loads of an impact row: the multiplier is zero in the row before and
/// not zero in this row. Returns the number of impact rows in each scene.
pub fn replay_impacts(
    spec: &Spec,
    impact: Option<(usize, f64)>,
    worlds: impl IntoIterator<Item = System>,
) -> Vec<usize> {
    let mut impacts = Vec::new();
    let mut rows = spec.csv.lines();
    let (mut worst, mut worst_load) = (0_f64, 0_f64);
    let mut failures = Vec::new();
    for (scene, mut world) in worlds.into_iter().enumerate() {
        let max_mass = (0..2)
            .map(|i| world.body(i).unwrap().mass())
            .fold(0., f64::max);
        let tolerance = |i: usize, expected: f64, velocity: f64| match i {
            0..=1 => 0.,
            10..=15 | 23..=28 => velocity,
            2..=28 => spec.state_tolerance,
            _ => velocity * max_mass / DT + 1e-11 * expected.abs(),
        };
        let mut before = None;
        impacts.push(0);
        assert!(world.link_reaction(0).is_none());
        let mut restarted: Option<System> = None;
        for step in 1..=spec.steps {
            let incoming: Vec<(Vec3, Quat)> = (0..2)
                .map(|i| {
                    let b = world.body(i).unwrap();
                    (b.velocity, b.orientation)
                })
                .collect();
            world.step(DT).unwrap();
            let reaction = world.link_reaction(0).unwrap();
            assert_eq!(
                reaction.multipliers.len(),
                spec.multipliers[scene.min(spec.multipliers.len() - 1)]
            );
            if step == spec.restart {
                let restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
                assert!(restored.link_reaction(0).is_none());
                restarted = Some(restored);
            } else if let Some(other) = &mut restarted {
                other.step(DT).unwrap();
                for i in 0..2 {
                    assert_eq!(
                        other.body(i).unwrap().moving_frame(),
                        world.body(i).unwrap().moving_frame()
                    );
                }
                assert_eq!(other.link_reaction(0).as_ref(), Some(&reaction));
            }
            // The loads follow Newton and Euler for each free body.
            let mut loads = Vec::new();
            for (i, &(v0, q0)) in incoming.iter().enumerate() {
                let b = world.body(i).unwrap();
                if b.fixed {
                    loads.extend([Vec3::ZERO; 2]);
                    continue;
                }
                let force = reaction.loads[i].force;
                let torque = q0.conjugate().rotate(reaction.loads[i].center_torque);
                let mass = b.mass();
                let m_force = (b.velocity - v0) * (mass / DT) - Vec3::new(0., 0., G * mass);
                assert!((force - m_force).norm() < 1e-8 * (1. + m_force.norm()));
                loads.extend([force, torque]);
            }
            if step != 1 && step % spec.stride != 0 {
                continue;
            }
            let mut values = vec![scene as f64, f64::from(step), world.time()];
            for i in 0..2 {
                let b = world.body(i).unwrap();
                let q = b.orientation;
                values.extend([b.position.x, b.position.y, b.position.z]);
                values.extend([q.w, q.x, q.y, q.z]);
                values.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
                values.extend([
                    b.angular_velocity.x,
                    b.angular_velocity.y,
                    b.angular_velocity.z,
                ]);
            }
            values.extend(reaction.multipliers.iter().copied());
            for l in loads {
                values.extend([l.x, l.y, l.z]);
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), values.len());
            let mut velocity = spec.state_tolerance;
            if let Some((wall, limit)) = impact {
                if before == Some(0.) && row[wall] != 0. {
                    velocity = limit;
                    impacts[scene] += 1;
                }
                before = Some(row[wall]);
            }
            let mut bad = Vec::new();
            for (i, (actual, expected)) in values.into_iter().zip(row).enumerate() {
                let error = (actual - expected).abs();
                if (2..=28).contains(&i) {
                    worst = worst.max(error);
                } else if i > 28 {
                    worst_load = worst_load.max(error);
                }
                if error > tolerance(i, expected, velocity) {
                    bad.push(format!("field {i}: {actual} vs {expected}"));
                }
            }
            if !bad.is_empty() {
                failures.push(format!("scene {scene}, step {step}: {}", bad.join("; ")));
            }
        }
    }
    assert!(rows.next().is_none());
    if std::env::var_os("REPORT_ERRORS").is_some() {
        eprintln!(
            "{} native worst error: state {worst:e}, loads {worst_load:e}, {} failing samples",
            spec.name,
            failures.len()
        );
    }
    assert!(
        failures.is_empty(),
        "{}",
        failures[..failures.len().min(5)].join("\n")
    );
    impacts
}
