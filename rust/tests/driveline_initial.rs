//! Replays driveline-initial.csv (src/tests/rust/driveline-initial.sh): the initial shaft speeds of the 2WD, 4WD, 6WD and
//! 8WD shaft drivelines on generic RigidSuspension axles that spin on a fixed chassis, and the speeds after one and 200 steps.
use chrono_rs::{
    coupled::Couplings,
    driveline::{ShaftDriveline, ShaftSpec},
    math::Vec3,
    physics::{Body, System},
    shaft::checkpoint::Train,
    wheeled::SuspensionSpec,
};

/// The compiled initial speeds come from the same arithmetic.
const INITIAL: f64 = 1e-12;
/// After one step, relative to the largest speed of the row: both sides solve the same linear velocity problem.
const STEP: f64 = 1e-9;
/// The consistent start satisfies each gear row to round-off.
const GEAR: f64 = 1e-12;
const DT: f64 = 1e-3;

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("driveline-initial.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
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

/// The values of a row after its axle count: axle shaft speeds, then the driveshaft, branches, boxes and groups.
fn speeds(b: &Bench) -> Vec<f64> {
    let l = &b.line;
    let n = l.carriers.len();
    let branches = if n > 1 { l.branches.clone() } else { vec![] };
    let ids = b
        .axles
        .iter()
        .chain([&l.drive])
        .chain(&branches)
        .chain(&l.carriers)
        .chain(&l.groups);
    ids.map(|&id| b.train.shafts[id].speed).collect()
}

fn largest(actual: &[f64], expected: &[f64], scale: f64) -> f64 {
    assert_eq!(actual.len(), expected.len());
    actual
        .iter()
        .zip(expected)
        .map(|(a, e)| (a - e).abs() / scale)
        .fold(0., f64::max)
}

#[test]
fn compiled_quirks_reproduce_the_chrono_initial_speeds_and_first_step() {
    let rows = rows();
    assert_eq!(rows.len(), 12);
    for variant in 0..4 {
        let [initial, stepped, run] = [0, 1, 2].map(|phase| &rows[3 * variant + phase]);
        assert_eq!(
            (initial[0], initial[1], initial[2]),
            (variant as f64, 0., variant as f64 + 1.)
        );
        let mut b = bench(variant, true);
        let error = largest(&speeds(&b), &initial[3..], 1.);
        assert!(
            error <= INITIAL,
            "variant {variant}: initial error {error:e}"
        );
        b.links.step(&mut b.world, &mut b.train, DT).unwrap();
        let scale = stepped[3..].iter().fold(0_f64, |m, v| m.max(v.abs()));
        let error = largest(&speeds(&b), &stepped[3..], scale);
        eprintln!("variant {variant}: step error {error:e}");
        assert!(error <= STEP, "variant {variant}: step error {error:e}");
        for _ in 1..200 {
            b.links.step(&mut b.world, &mut b.train, DT).unwrap();
        }
        let scale = run[3..].iter().fold(0_f64, |m, v| m.max(v.abs()));
        let error = largest(&speeds(&b), &run[3..], scale);
        eprintln!("variant {variant}: error after 200 steps {error:e}");
        assert!(
            error <= STEP,
            "variant {variant}: error after 200 steps {error:e}"
        );
    }
}

/// The install starts the shafts on their gear rows: the boxes and axles match Chrono, the input shafts have the opposite
/// sign of Chrono's box / R before #970, and spinning wheels keep their direction through the first step, where that start
/// reversed some.
#[test]
fn the_consistent_start_keeps_the_wheels_turning() {
    let rows = rows();
    for variant in 0..4 {
        let [initial, stepped] = [0, 1].map(|phase| &rows[3 * variant + phase]);
        let mut b = bench(variant, false);
        let n = variant + 1;
        let got = speeds(&b);
        let expected = &initial[3..];
        let boxes = 2 * n + 1 + if n > 1 { n } else { 0 };
        assert!(largest(&got[..2 * n], &expected[..2 * n], 1.) <= INITIAL);
        if n > 1 {
            assert!(largest(&got[boxes..boxes + n], &expected[boxes..boxes + n], 1.) <= INITIAL);
            let flipped: Vec<f64> = expected[2 * n + 1..boxes].iter().map(|v| -v).collect();
            assert!(
                largest(&got[2 * n + 1..boxes], &flipped, 1.) <= INITIAL,
                "variant {variant}"
            );
        }
        for (&gear, (&branch, &carrier)) in b
            .line
            .gears
            .iter()
            .zip(b.line.branches.iter().zip(&b.line.carriers))
        {
            let chrono_rs::coupled::Coupling::Gearbox { ratio, .. } = b.links.links[gear] else {
                panic!("gearbox")
            };
            let residual = ratio * b.train.shafts[branch].speed - b.train.shafts[carrier].speed;
            assert!(
                residual.abs() <= GEAR,
                "variant {variant}: gear residual {residual:e}"
            );
        }
        b.links.step(&mut b.world, &mut b.train, DT).unwrap();
        let after = speeds(&b);
        for (k, a) in after[..2 * n].iter().enumerate() {
            assert!(*a < 0., "variant {variant} axle {k}: Rust {a}");
        }
        assert!(
            stepped[3..3 + 2 * n].iter().any(|c| *c > 0.),
            "variant {variant}: Chrono keeps every wheel"
        );
    }
}

#[test]
fn compiled_quirks_reject_foreign_ids_and_leave_the_train_unchanged() {
    let b = bench(3, false);
    let mut train = b.train.clone();
    let before = format!("{:?}", train);
    let mut line = b.line.clone();
    line.groups.pop();
    assert!(line.compiled_quirks(&mut train, &b.links).is_none());
    let mut line = b.line.clone();
    line.gears[0] = line.differentials[0];
    assert!(line
        .compiled_quirks(&mut train, &Couplings::default())
        .is_none());
    let mut line = b.line.clone();
    line.carriers[1] = usize::MAX;
    assert!(line.compiled_quirks(&mut train, &b.links).is_none());
    assert_eq!(format!("{:?}", train), before);
}

/// Closed form of the default: with no load on a fixed chassis, a driveline whose shafts start on their constraints
/// keeps every shaft speed, step after step.
#[test]
fn a_free_driveline_keeps_its_consistent_speeds() {
    for variant in 0..4 {
        let mut b = bench(variant, false);
        let start = speeds(&b);
        for step in 1..=200 {
            b.links.step(&mut b.world, &mut b.train, DT).unwrap();
            let error = largest(&speeds(&b), &start, 1.);
            assert!(error <= 1e-9, "variant {variant} step {step}: {error:e}");
        }
    }
}

/// ChShaftsDriveline4WD.cpp:145 gives the front differential box the rear box inertia; `compiled_quirks` reproduces
/// it, and the default keeps the inertia of the file.
#[test]
fn compiled_quirks_give_the_front_box_the_rear_inertia() {
    let text = data("hmmwv/driveline/HMMWV_Driveline4WD.json").replace(
        "\"Front Differential Box\":   0.6",
        "\"Front Differential Box\":   0.25",
    );
    assert!(text.contains("0.25"));
    let spec = ShaftSpec::from_json(&text).unwrap();
    let build = |quirks: bool| {
        let mut world = System::new(Vec3::ZERO);
        let mut chassis = Body::new(2000., Vec3::new(0., 0., 0.5)).unwrap();
        chassis.fixed = true;
        let chassis = world.add_body(chassis);
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let mut axles = Vec::new();
        for (i, spin) in [[3., 5.], [5., 6.]].into_iter().enumerate() {
            let s = SuspensionSpec::from_json(&data("generic/suspension/RigidSuspension.json"))
                .unwrap();
            let axle = s
                .install(
                    &mut world,
                    &mut train,
                    &mut links,
                    chassis,
                    Vec3::new(1.5 - 1.2 * i as f64, 0., 0.),
                    spin,
                    None,
                )
                .unwrap();
            axles.extend(axle.shafts());
        }
        let line = spec
            .install(&world, &mut train, &mut links, chassis, &axles)
            .unwrap();
        if quirks {
            line.compiled_quirks(&mut train, &links).unwrap();
        }
        [
            train.shafts[line.carriers[0]].inertia,
            train.shafts[line.carriers[1]].inertia,
        ]
    };
    assert_eq!(build(false), [0.25, 0.6]);
    assert_eq!(build(true), [0.6, 0.6]);
}
