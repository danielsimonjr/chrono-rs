//! Replays driveline-sync.csv (src/tests/rust/driveline-sync.sh): the run-time interface of the 2WD, 4WD, 6WD and 8WD shaft
//! drivelines on spinning RigidSuspension axles. Synchronize drives the shaft through three torque phases, the axle and
//! central differentials lock and release, Disconnect frees the wheels, and the rows hold GetTemplateName,
//! GetNumDrivenAxles, GetOutputDriveshaftSpeed, the axle speeds and GetSpindleTorque every 20 steps.
use chrono_rs::{
    coupled::Couplings,
    driveline::{ShaftDriveline, ShaftSpec},
    math::Vec3,
    physics::{Body, System},
    shaft::checkpoint::Train,
    wheeled::SuspensionSpec,
};

// Tolerances, declared before the comparison, relative to the largest magnitude of the row (at least 1). Both sides
// solve the same velocity problems; the locking clutches switch between stick and slip, which the two solvers resolve to
// round-off of the 400 steps.
const SPEED: f64 = 1e-8;
const TORQUE: f64 = 1e-7;
const DT: f64 = 1e-3;

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

struct Bench {
    world: System,
    train: Train,
    links: Couplings,
    line: ShaftDriveline,
    axles: Vec<usize>,
}

/// The generator's bench: left 3 + 2 i and right 5 + i rad/s on axle i, 1.2 m apart from x = 1.5, with the compiled
/// initial speeds.
fn bench(variant: usize) -> Bench {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(2000., Vec3::new(0., 0., 0.5)).unwrap();
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let spec = SuspensionSpec::from_json(&data("generic/suspension/RigidSuspension.json")).unwrap();
    let mut axles = Vec::new();
    for i in 0..=variant {
        let spin = [3. + 2. * i as f64, 5. + i as f64];
        let location = Vec3::new(1.5 - 1.2 * i as f64, 0., 0.);
        let axle = spec
            .install(
                &mut world, &mut train, &mut links, chassis, location, spin, None,
            )
            .unwrap();
        axles.extend(axle.shafts());
    }
    let line = match variant {
        0 | 1 => {
            let file = [
                "hmmwv/driveline/HMMWV_Driveline2WD.json",
                "hmmwv/driveline/HMMWV_Driveline4WD.json",
            ][variant];
            ShaftSpec::from_json(&data(file))
                .unwrap()
                .install(&world, &mut train, &mut links, chassis, &axles)
        }
        _ => ShaftDriveline::mrole(&world, &mut train, &mut links, chassis, &axles),
    }
    .unwrap();
    line.compiled_quirks(&mut train, &links).unwrap();
    Bench {
        world,
        train,
        links,
        line,
        axles,
    }
}

fn worst(actual: &[f64], expected: &[f64]) -> f64 {
    assert_eq!(actual.len(), expected.len());
    let scale = expected.iter().fold(1_f64, |m, v| m.max(v.abs()));
    actual
        .iter()
        .zip(expected)
        .map(|(a, e)| (a - e).abs() / scale)
        .fold(0., f64::max)
}

#[test]
fn the_run_time_interface_matches_chrono() {
    let text = include_str!("driveline-sync.csv");
    let mut largest = [0_f64; 2];
    for variant in 0..4 {
        let rows: Vec<Vec<&str>> = text
            .lines()
            .map(|l| l.split(',').collect())
            .filter(|r: &Vec<&str>| r[0] == variant.to_string())
            .collect();
        let mut b = bench(variant);
        let n = variant + 1;
        assert_eq!(b.line.template_name(), Some(rows[0][1]));
        let mut next = rows[1..].iter();
        // The compiled class reports the reactions of the last solve before Disconnect.
        let mut frozen = None;
        for step in 0..400 {
            let line = b.line.clone();
            if step == 100 {
                line.lock_axle_differential(&mut b.train, Some(0), true)
                    .unwrap();
                if n > 1 {
                    line.lock_central_differential(&mut b.train, Some(0), true)
                        .unwrap();
                }
            }
            if step == 200 {
                line.lock_axle_differential(&mut b.train, Some(0), false)
                    .unwrap();
                if n > 1 {
                    line.lock_central_differential(&mut b.train, Some(0), false)
                        .unwrap();
                }
                line.lock_axle_differential(&mut b.train, None, true)
                    .unwrap();
            }
            if step == 300 {
                frozen = Some(line.disconnect(&mut b.train).unwrap());
                assert!(line
                    .spindle_torques(&b.train)
                    .unwrap()
                    .iter()
                    .all(|t| *t == 0.));
            }
            let torque = if step < 100 {
                300.
            } else if step < 200 {
                -200.
            } else {
                400.
            };
            line.synchronize(&mut b.train, torque).unwrap();
            b.links.step(&mut b.world, &mut b.train, DT).unwrap();
            if (step + 1) % 20 != 0 {
                continue;
            }
            let row: Vec<f64> = next
                .next()
                .unwrap()
                .iter()
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row[1], (step + 1) as f64);
            assert_eq!(row[2], line.num_driven_axles() as f64);
            let torques = frozen
                .clone()
                .unwrap_or_else(|| line.compiled_spindle_torques(&b.train).unwrap());
            let mut speeds = vec![line.output_driveshaft_speed(&b.train).unwrap()];
            let mut forces = Vec::new();
            for i in 0..n {
                speeds.extend([
                    b.train.shafts[b.axles[2 * i]].speed,
                    b.train.shafts[b.axles[2 * i + 1]].speed,
                ]);
                forces.extend([torques[2 * i], torques[2 * i + 1]]);
            }
            let expected_speeds: Vec<f64> = std::iter::once(row[3])
                .chain((0..n).flat_map(|i| [row[4 + 4 * i], row[5 + 4 * i]]))
                .collect();
            let expected_torques: Vec<f64> = (0..n)
                .flat_map(|i| [row[6 + 4 * i], row[7 + 4 * i]])
                .collect();
            let [es, et] = [
                worst(&speeds, &expected_speeds),
                worst(&forces, &expected_torques),
            ];
            assert!(
                es <= SPEED,
                "variant {variant} step {}: speed error {es:e}\n{speeds:?}\n{expected_speeds:?}",
                step + 1
            );
            assert!(
                et <= TORQUE,
                "variant {variant} step {}: torque error {et:e}\n{forces:?}\n{expected_torques:?}",
                step + 1
            );
            largest = [largest[0].max(es), largest[1].max(et)];
        }
        assert!(next.next().is_none());
    }
    eprintln!(
        "largest relative errors: speed {:.2e}, torque {:.2e}",
        largest[0], largest[1]
    );
}

#[test]
fn refused_calls_leave_the_train_unchanged() {
    for variant in 0..4 {
        let mut b = bench(variant);
        let n = variant + 1;
        let line = b.line.clone();
        let before = format!("{:?}", b.train);
        assert!(line.synchronize(&mut b.train, f64::NAN).is_none());
        if n > 1 {
            assert!(line
                .lock_axle_differential(&mut b.train, Some(n), true)
                .is_none());
        }
        // The 4WD driveline locks its one central clutch whatever the index, as compiled.
        if n != 2 {
            assert!(line
                .lock_central_differential(&mut b.train, Some(3), true)
                .is_none());
        }
        if n == 1 {
            assert!(line
                .lock_central_differential(&mut b.train, None, true)
                .is_none());
        }
        let mut foreign = line.clone();
        foreign.locks.pop();
        assert!(foreign.disconnect(&mut b.train).is_none());
        assert!(foreign
            .lock_axle_differential(&mut b.train, None, true)
            .is_none());
        assert_eq!(format!("{:?}", b.train), before, "variant {variant}");
        assert_eq!(line.num_driven_axles(), n);
        // Before the first solve there are no reactions.
        assert!(line.compiled_spindle_torques(&b.train).is_none());
    }
}

/// ChShaftsDriveline*WD::Disconnect works before the first step, where the compiled GetSpindleTorque still reads the
/// zero reactions of the new links: the call disables the axle differentials and returns those zeros.
#[test]
fn disconnect_before_the_first_step_disables_the_axles() {
    for variant in 0..4 {
        let mut b = bench(variant);
        let n = variant + 1;
        let frozen = b.line.disconnect(&mut b.train).unwrap();
        assert_eq!(frozen, vec![0.; 2 * n], "variant {variant}");
        let first = b.line.differentials.len() - n;
        for (&planetary, &clutch) in b.line.differentials[first..]
            .iter()
            .zip(&b.line.locks[first..])
        {
            assert!(b.train.phased_planetary_state(planetary).unwrap().disabled);
            assert!(b.train.clutch_state(clutch).unwrap().disabled);
        }
        // A second call finds the disabled planetaries and changes nothing.
        let before = format!("{:?}", b.train);
        assert!(b.line.disconnect(&mut b.train).is_none());
        assert_eq!(format!("{:?}", b.train), before);
    }
}

/// A train stepped before the driveline was installed has no reactions of the driveline links yet: Disconnect still
/// works and returns zeros, as the compiled GetSpindleTorque reads the zero reactions of new links.
#[test]
fn disconnect_after_steps_without_the_driveline() {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(2000., Vec3::new(0., 0., 0.5)).unwrap();
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let spec = SuspensionSpec::from_json(&data("generic/suspension/RigidSuspension.json")).unwrap();
    let mut axles = Vec::new();
    for i in 0..2 {
        let location = Vec3::new(1.5 - 1.2 * i as f64, 0., 0.);
        let axle = spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                chassis,
                location,
                [3., 5.],
                None,
            )
            .unwrap();
        axles.extend(axle.shafts());
    }
    // A link of another part, solved before the driveline exists.
    train.add_controlled_clutch(axles[2], axles[3]).unwrap();
    links.step(&mut world, &mut train, DT).unwrap();
    assert!(!train.reactions.is_empty());
    let line = ShaftSpec::from_json(&data("hmmwv/driveline/HMMWV_Driveline4WD.json"))
        .unwrap()
        .install(&world, &mut train, &mut links, chassis, &axles)
        .unwrap();
    assert!(train.reactions.len() < train.links.len());
    assert_eq!(line.disconnect(&mut train).unwrap(), vec![0.; 4]);
    links.step(&mut world, &mut train, DT).unwrap();
    assert_eq!(line.spindle_torques(&train).unwrap(), vec![0.; 4]);
}

/// The clutches that each index of LockCentralDifferential engages, read from the links that the call changes. 6WD
/// (ChShaftsDriveline6WD.cpp): 0 the hang-on clutch, 1 the central clutch. 8WD (ChShaftsDriveline8WD.cpp): 0 and 1 the
/// front and rear group clutches, 2 the central clutch; -1 all of them.
#[test]
fn each_central_index_engages_its_own_clutch() {
    let changed = |before: &chrono_rs::shaft::checkpoint::Train,
                   after: &chrono_rs::shaft::checkpoint::Train| {
        let mut ids: Vec<usize> = (0..before.links.len())
            .filter(|&i| format!("{:?}", before.links[i]) != format!("{:?}", after.links[i]))
            .collect();
        ids.sort_unstable();
        ids
    };
    for variant in [2, 3] {
        let b = bench(variant);
        let line = b.line.clone();
        // locks: the central clutch first, then the group clutches of the 8WD line, then the axle clutches.
        let expected: Vec<(Option<usize>, Vec<usize>)> = if variant == 2 {
            let hang_on = line.hang_on.unwrap();
            vec![
                (Some(0), vec![hang_on]),
                (Some(1), vec![line.locks[0]]),
                (None, {
                    let mut all = vec![hang_on, line.locks[0]];
                    all.sort_unstable();
                    all
                }),
            ]
        } else {
            vec![
                (Some(0), vec![line.locks[1]]),
                (Some(1), vec![line.locks[2]]),
                (Some(2), vec![line.locks[0]]),
                (None, line.locks[..3].to_vec()),
            ]
        };
        for (which, mut clutches) in expected {
            clutches.sort_unstable();
            let mut train = b.train.clone();
            line.lock_central_differential(&mut train, which, true)
                .unwrap();
            assert_eq!(
                changed(&b.train, &train),
                clutches,
                "variant {variant}, index {which:?}"
            );
        }
    }
}
