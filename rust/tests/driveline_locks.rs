//! The lock and disconnect rules and the spindle torques of the 2WD, 4WD, 6WD and 8WD shaft drivelines against the
//! compiled classes (src/tests/rust/driveline-locks.sh), on the bench of driveline_initial.rs with 60 N m on the drive
//! shaft for 300 steps.
use chrono_rs::{
    coupled::Couplings,
    driveline::{ShaftDriveline, ShaftSpec},
    math::Vec3,
    physics::{Body, System},
    shaft::{checkpoint::Train, Link},
    wheeled::SuspensionSpec,
};

// Declared before the comparison. Chrono solves with 3000 Barzilai-Borwein iterations, and so does
// this replay (Solver::ChronoBb); measured 1.3e-12 rad/s and 2.2e-10 N m (variant 3), natively and
// through Wasm.
const SPEED: f64 = 1e-11;
const TORQUE: f64 = 2e-9;
const DT: f64 = 1e-3;

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn rows(variant: usize) -> Vec<Vec<f64>> {
    include_str!("driveline-locks.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == variant as f64)
        .collect()
}

struct Bench {
    world: System,
    train: Train,
    links: Couplings,
    line: ShaftDriveline,
    axles: Vec<usize>,
}

/// The generator's axles: left 3 + 2 i and right 5 + i rad/s on axle i, 1.2 m apart from x = 1.5.
fn bench(variant: usize, quirks: bool) -> Bench {
    let mut world = System::new(Vec3::ZERO);
    // The generator solves with ChSolverBB; the default of a new System is the PSOR sweep.
    world.joint_solver = chrono_rs::joints::Solver::ChronoBb;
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
    if quirks {
        line.compiled_quirks(&mut train, &links).unwrap();
    }
    Bench {
        world,
        train,
        links,
        line,
        axles,
    }
}

/// The clutch IDs in the order of the modulations of a row.
fn clutches(line: &ShaftDriveline) -> Vec<usize> {
    let mut ids = line.central_locks(None).unwrap_or_default();
    ids.extend(line.axle_locks(&[], None).unwrap());
    ids
}

fn modulation(train: &Train, id: usize) -> f64 {
    match train.links[id] {
        Link::Clutch { modulation, .. } | Link::ControlledClutch { modulation, .. } => modulation,
        _ => panic!("not a clutch"),
    }
}

/// The commands of the generator before step `k`.
fn command(b: &mut Bench, driven: &[usize], variant: usize, k: usize) {
    let (line, train) = (&b.line, &mut b.train);
    let mut lock = |ids: Option<Vec<usize>>, state: bool| {
        if let Some(ids) = ids {
            ShaftDriveline::lock(train, &ids, state).unwrap();
        }
    };
    match k {
        30 => lock(line.axle_locks(driven, Some(variant)), true),
        60 => lock(line.central_locks(Some(0)), true),
        90 => lock(line.central_locks(Some(1)), true),
        120 => lock(line.central_locks(Some(2)), true),
        150 => lock(line.axle_locks(driven, None), true),
        180 | 220 => lock(line.central_locks(None), false),
        200 => lock(line.axle_locks(driven, None), false),
        210 => lock(line.central_locks(None), true),
        230 => {
            lock(line.axle_locks(driven, Some(9)), true);
            lock(line.central_locks(Some(7)), true);
        }
        250 => line.disconnect_axles(train).unwrap(),
        _ => {}
    }
}

#[test]
fn locks_and_torques_match_cpp() {
    for variant in 0..4 {
        let mut b = bench(variant, true);
        let n = variant + 1;
        let driven: Vec<usize> = (0..n).collect();
        // GetNumDrivenAxles.
        assert_eq!(b.line.carriers.len(), n);
        let ids = clutches(&b.line);
        let rows = rows(variant);
        assert_eq!(rows.len(), 60);
        let mut worst = [0_f64; 2];
        let mut wrong = 0;
        for k in 0..300 {
            command(&mut b, &driven, variant, k);
            b.train.shafts[b.line.drive].torque = 60.;
            b.links.step(&mut b.world, &mut b.train, DT).unwrap();
            if k % 5 != 0 {
                continue;
            }
            let r = &rows[k / 5];
            assert_eq!(r[1], k as f64);
            let (locks, r) = r[2..].split_at(ids.len());
            let found: Vec<_> = ids.iter().map(|&id| modulation(&b.train, id)).collect();
            assert_eq!(found, locks, "variant {variant}, step {k}");
            let speeds = b.axles.iter().chain([&b.line.drive]);
            for (&id, want) in speeds.zip(r) {
                let error = (b.train.shafts[id].speed - want).abs();
                worst[0] = worst[0].max(error);
                assert!(
                    error <= SPEED,
                    "variant {variant}, step {k}: speed {error:e}"
                );
            }
            let (compiled, documented) = r[2 * n + 1..].split_at(2 * n);
            wrong += usize::from(compiled != documented);
            // The first step repairs the initial speeds; C++ keeps the last reaction of a disabled differential.
            if (5..250).contains(&k) {
                let torques = b.line.spindle_torques(&b.train).unwrap();
                for (a, want) in torques.iter().zip(documented) {
                    worst[1] = worst[1].max((a - want).abs());
                    assert!(
                        (a - want).abs() <= TORQUE,
                        "variant {variant}, step {k}: {a} {want}"
                    );
                }
            }
        }
        // ChShaftsDriveline8WD::GetSpindleTorque reads the wrong element.
        assert_eq!(wrong > 0, variant == 3, "variant {variant}: {wrong}");
        eprintln!(
            "variant {variant}: speed {:e}, torque {:e}",
            worst[0], worst[1]
        );
    }
}

#[test]
fn lock_selection_and_rejection() {
    let b = bench(2, false);
    let line = &b.line;
    // Vehicle axles 0, 2 and 3 are driven.
    let driven = [0, 2, 3];
    assert_eq!(line.axle_locks(&driven, Some(1)), None);
    assert_eq!(line.axle_locks(&driven, Some(3)).unwrap(), [line.locks[3]]);
    assert_eq!(line.central_locks(Some(2)), None);
    assert_eq!(bench(0, false).line.central_locks(None), None);
    let mut train = b.train.clone();
    let before = format!("{train:?}");
    assert!(ShaftDriveline::lock(&mut train, &[line.locks[0], line.drive + 1000], true).is_none());
    assert_eq!(format!("{train:?}"), before);
    line.disconnect_axles(&mut train).unwrap();
    let once = format!("{train:?}");
    assert!(line.disconnect_axles(&mut train).is_none());
    assert_eq!(format!("{train:?}"), once);
}
