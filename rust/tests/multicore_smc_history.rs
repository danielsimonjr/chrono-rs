//! Replays `multicore-smc-history.csv` from `src/tests/rust/multicore-smc-history.sh`: steps of
//! `ChIterativeSolverMulticoreSMC::ProcessContacts` with the multistep displacement model, where
//! contacts end, start again, separate and overflow the history slots of one body. Each step
//! compares the per-body forces and torques, the overflow counts and every slot in use.

use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::smc::{
    body_forces, new_history, AdhesionModel, Body, Contact, Displacement, ForceModel, Material,
    Settings, MAX_SHEAR,
};

/// Relative tolerance (absolute below 1), declared before any comparison.
const TOL: f64 = 1e-11;

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn close(a: f64, b: f64, worst: &mut f64, what: &str) {
    let err = (a - b).abs() / b.abs().max(1.);
    assert!(err <= TOL, "{what}: {a} vs {b}");
    *worst = worst.max(err);
}

#[test]
fn replay_matches_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("multicore-smc-history.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut worst = 0f64;
    let (mut released, mut steps) = (0, 0);
    for series in 0..3 {
        let rs: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == series as f64).collect();
        let h = rs[0];
        assert_eq!((h[1], h.len()), (0., 23));
        let s = Settings {
            model: [
                ForceModel::Hooke,
                ForceModel::Hertz,
                ForceModel::PlainCoulomb,
                ForceModel::Flores,
            ][h[2] as usize],
            adhesion: AdhesionModel::Constant,
            displacement: Displacement::MultiStep,
            use_material_properties: h[3] == 1.,
            characteristic_velocity: h[4],
            min_slip_velocity: h[5],
            min_roll_velocity: h[6],
            min_spin_velocity: h[7],
            // The compiled duration growth of the replayed kernel.
            compiled_quirks: true,
            step: h[8],
        };
        let material = Material {
            friction: [h[10], h[11], h[12]],
            young: h[13],
            shear: h[14],
            adhesion: [h[15], h[16], h[17]],
            restitution: h[18],
            user: [h[19], h[20], h[21], h[22]],
        };
        let n = h[9] as usize;
        let mut history = new_history(n).unwrap();
        let mut bodies = vec![
            Body {
                mass: 1.,
                position: Vec3::default(),
                rotation: Quat::new(1., 0., 0., 0.),
                velocity: Vec3::default(),
                angular_velocity: Vec3::default(),
            };
            n
        ];
        for step in 0..12 {
            let at = |kind: f64| {
                rs.iter()
                    .filter(move |r| r[1] == kind && r[2] == step as f64)
            };
            for r in at(1.) {
                bodies[r[3] as usize] = Body {
                    mass: r[4],
                    position: v3(&r[5..]),
                    rotation: Quat::new(r[8], r[9], r[10], r[11]),
                    velocity: v3(&r[12..]),
                    angular_velocity: v3(&r[15..]),
                };
            }
            let contacts: Vec<Contact> = at(2.)
                .map(|r| Contact {
                    bodies: [r[3] as usize, r[4] as usize],
                    shapes: [r[5] as usize, r[6] as usize],
                    point_a: v3(&r[7..]),
                    point_b: v3(&r[10..]),
                    normal: v3(&r[13..]),
                    depth: r[16],
                    effective_radius: r[17],
                    material,
                })
                .collect();
            let before = history.iter().filter(|h| h.neighbor[0] >= 0).count();
            let got = body_forces(&s, &bodies, &contacts, &mut history).unwrap();
            let expect: Vec<&&Vec<f64>> = at(3.).collect();
            assert_eq!(got.body.len(), expect.len(), "series {series} step {step}");
            for (k, r) in expect.iter().enumerate() {
                assert_eq!(got.body[k], r[3] as usize);
                let (f, t) = (got.force[k], got.torque[k]);
                for (a, b) in [f.x, f.y, f.z, t.x, t.y, t.z].into_iter().zip(&r[4..10]) {
                    close(
                        a,
                        *b,
                        &mut worst,
                        &format!("series {series} step {step} body {}", r[3]),
                    );
                }
            }
            let o = at(4.).next().unwrap();
            assert_eq!(got.overflows as f64, o[3], "series {series} step {step}");
            let slots: Vec<&&Vec<f64>> = at(5.).collect();
            let used: Vec<(usize, &chrono_rs::multicore_contact::smc::Slot)> = history
                .iter()
                .enumerate()
                .filter(|(_, h)| h.neighbor[0] >= 0)
                .collect();
            assert_eq!(used.len(), slots.len(), "series {series} step {step}");
            for ((k, slot), r) in used.into_iter().zip(slots) {
                assert_eq!(
                    (k / MAX_SHEAR, k % MAX_SHEAR),
                    (r[3] as usize, r[4] as usize)
                );
                assert_eq!(slot.neighbor.map(|v| v as f64), [r[5], r[6], r[7]]);
                let d = slot.displacement;
                for (a, b) in [d.x, d.y, d.z, slot.initial_speed, slot.duration]
                    .into_iter()
                    .zip(&r[8..13])
                {
                    close(
                        a,
                        *b,
                        &mut worst,
                        &format!("series {series} step {step} slot {k}"),
                    );
                }
            }
            released +=
                before.saturating_sub(history.iter().filter(|h| h.neighbor[0] >= 0).count());
            steps += 1;
        }
    }
    assert_eq!(steps, 36);
    assert!(released > 0);
    eprintln!("multicore_smc_history: {steps} steps, largest relative difference {worst:e}");
}
