//! Replay ChShaftsTorsionSpringDamper and ChShaftsElasticGear::ComputeQ from `shafts-loads.csv`
//! (src/tests/rust/shafts-loads.sh): torque, contact force and the two generalized loads at seven shaft states,
//! for zero and nonzero rest phases, outer and inner meshes, and SetTransmissionRatioFromRadii.
use chrono_rs::shaft::{ElasticGear, Link, Shaft};

/// Closed-form loads. The gear is evaluated through the equivalent torsional coefficients `k (Ra / ratio)²`, which
/// rounds differently from the C++ product order: 1e-11 relative to the larger of 1 and the value.
const TOLERANCE: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("shafts-loads.csv")
        .lines()
        .map(|line| line.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn close(actual: f64, expected: f64) -> f64 {
    let error = (actual - expected).abs() / expected.abs().max(1.);
    assert!(error <= TOLERANCE, "{actual} vs {expected}");
    error
}

fn shafts(row: &[f64]) -> [Shaft; 2] {
    let shaft = |angle, speed| Shaft {
        angle,
        speed,
        ..Shaft::default()
    };
    [shaft(row[6], row[8]), shaft(row[7], row[9])]
}

fn gear(row: &[f64]) -> ElasticGear {
    ElasticGear {
        stiffness: row[1],
        damping: row[2],
        radius_a: row[4],
        ratio: row[5],
        rest: row[3],
        compiled_quirks: false,
    }
}

#[test]
fn replay_compute_q() {
    let rows = rows();
    assert_eq!(rows.len(), 62);
    let (mut worst, mut kinds) = (0f64, [0; 4]);
    for row in &rows {
        assert_eq!(row.len(), 15);
        kinds[row[0] as usize] += 1;
        match row[0] as i32 {
            0 => {
                let shafts = shafts(row);
                let link = Link::torsion(0, 1, row[1], row[2], row[3], &shafts).unwrap();
                let torque = link.torsion_state(&shafts).unwrap().torque;
                // GetTorque is the load on shaft 1; shaft 2 receives the opposite.
                worst = worst
                    .max(close(torque, row[10]))
                    .max(close(torque, row[11]))
                    .max(close(-torque, row[12]));
            }
            1 => {
                let shafts = shafts(row);
                let gear = gear(row);
                let state = Link::elastic_gear(0, 1, gear, &shafts)
                    .unwrap()
                    .compliant_gear_state(&shafts)
                    .unwrap();
                worst = worst
                    .max(close(gear.contact_force(state).unwrap(), row[10]))
                    .max(close(state.torques[0], row[11]))
                    .max(close(state.torques[1], row[12]))
                    .max(close(gear.radius_b(), row[14]));
                assert_eq!(gear.radius_a, row[13]);
            }
            2 => {
                let ratio = if row[2] == 0. {
                    -1.
                } else {
                    ElasticGear::ratio_from_radii(row[1], row[2], row[3] != 0.).unwrap()
                };
                worst = worst.max(close(ratio, row[4]));
                let gear = ElasticGear {
                    radius_a: row[5],
                    ratio,
                    ..gear(row)
                };
                worst = worst.max(close(gear.radius_b(), row[6]));
            }
            _ => {
                // Rejected constructors, direct edits and radius pairs, followed by a successful edit.
                assert_eq!(row[10..], [9., 9., 9., 0.25, 0.5]);
                assert_eq!(
                    ElasticGear::ratio_from_radii(row[13], row[14], true),
                    Some(-0.5)
                );
                assert!(Link::elastic_gear(0, 1, gear(row), &shafts(row)).is_none());
            }
        }
    }
    assert_eq!(kinds, [28, 28, 5, 1]);
    println!("largest relative error {worst:e}");
}

#[test]
fn rejections_keep_the_input() {
    let shafts = [Shaft::default(), Shaft::default()];
    let valid = ElasticGear {
        stiffness: 1e5,
        damping: 1.,
        radius_a: 0.1,
        ratio: -2.,
        rest: 0.,
        compiled_quirks: false,
    };
    assert!(Link::elastic_gear(0, 1, valid, &shafts).is_some());
    for bad in [
        ElasticGear { ratio: 0., ..valid },
        ElasticGear {
            radius_a: 0.,
            ..valid
        },
        ElasticGear {
            radius_a: f64::NAN,
            ..valid
        },
        ElasticGear {
            stiffness: -1.,
            ..valid
        },
        ElasticGear {
            damping: -1.,
            ..valid
        },
        ElasticGear {
            rest: f64::INFINITY,
            ..valid
        },
    ] {
        assert!(Link::elastic_gear(0, 1, bad, &shafts).is_none(), "{bad:?}");
    }
    assert!(Link::elastic_gear(0, 0, valid, &shafts).is_none());
    assert!(Link::elastic_gear(0, 2, valid, &shafts).is_none());
    for (ra, ratio) in [(1e-310, 1e-310), (1e200, 1e-200), (1e-200, 1e200)] {
        let bad = ElasticGear {
            radius_a: ra,
            ratio,
            ..valid
        };
        assert!(Link::elastic_gear(0, 1, bad, &shafts).is_none());
    }
    for (ra, rb) in [(1e-310, 1.), (1e200, 1e-200), (1e-200, 1e200)] {
        for internal in [true, false] {
            assert_eq!(ElasticGear::ratio_from_radii(ra, rb, internal), None);
        }
    }
    assert_eq!(ElasticGear::ratio_from_radii(0.1, 0., false), None);
    assert_eq!(ElasticGear::ratio_from_radii(0., 0.1, true), None);
}

/// GetShaft1, GetShaft2, GetTorsionalStiffness, GetTorsionalDamping and GetRestPhase of the spring dampers, and
/// GetTeethStiffness, GetTeethDamping, GetRestPhase, GetTransmissionRatio, GetGearRadius1 and GetGearRadius2 of the
/// elastic gears of the table. The C++ getters return the values that were set (the input columns) and the compiled
/// GetGearRadius2 (column 14). The gear getters are read back through the torsional equivalent, so they carry the same
/// 1e-11 relative tolerance; the spring damper getters are exact.
#[test]
fn settings_read_back_as_the_compiled_getters() {
    let (mut torsions, mut gears) = (0, 0);
    for row in rows().iter().filter(|r| r[0] < 2.) {
        let shafts = shafts(row);
        if row[0] == 0. {
            let link = Link::torsion(0, 1, row[1], row[2], row[3], &shafts).unwrap();
            let s = link.torsion_settings().unwrap();
            assert_eq!(
                (s.shafts, s.stiffness, s.damping, s.rest),
                ([0, 1], row[1], row[2], row[3])
            );
            if let Some(compiled) =
                Link::torsion_damper_compiled(0, 1, row[1], row[2], row[3], &shafts)
            {
                assert_eq!(compiled.torsion_settings(), Some(s));
            }
            assert!(
                link.compliant_gear_state(&shafts).is_none()
                    && ElasticGear::of_link(link, 1.).is_none()
            );
            torsions += 1;
        } else {
            let link = Link::elastic_gear(0, 1, gear(row), &shafts).unwrap();
            let g = ElasticGear::of_link(link, row[4]).unwrap();
            for (value, expected) in [
                (g.stiffness, row[1]),
                (g.damping, row[2]),
                (g.rest, row[3]),
                (g.ratio, row[5]),
                (g.radius_a, row[4]),
                (g.radius_b(), row[14]),
            ] {
                close(value, expected);
            }
            assert!(link.torsion_settings().is_none());
            for bad in [0., -row[4], f64::NAN, f64::INFINITY] {
                assert!(ElasticGear::of_link(link, bad).is_none());
            }
            // The class has no phase on shaft B, so a compliant gear with one is not an elastic gear.
            let mut phased = link;
            if let Link::CompliantGear { phase_b, .. } = &mut phased {
                *phase_b = 0.1;
            }
            assert!(ElasticGear::of_link(phased, row[4]).is_none());
            gears += 1;
        }
    }
    assert_eq!((torsions, gears), (28, 28));
    let load = Link::torsion_load(0, 1, 3., 0.5, &[Shaft::default(); 2]).unwrap();
    let s = load.torsion_settings().unwrap();
    assert_eq!((s.stiffness, s.damping, s.rest), (3., 0.5, 0.));
}
