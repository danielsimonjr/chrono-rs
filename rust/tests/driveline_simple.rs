//! Replays driveline-simple.csv (src/tests/rust/driveline-simple.sh): ChSimpleDriveline (HMMWV and MAN 5t files) and
//! ChSimpleDrivelineXWD (MAN 5t file, one to four axles) on RigidSuspension axles. Eight probes with imposed axle speeds
//! cover the bias ramp of the differentials; 200 steps then cover Synchronize through four torques, SetZeroTorqueBand,
//! and Disconnect with the loads that the compiled classes leave on the shafts.
use chrono_rs::{
    coupled::Couplings,
    driveline::{SimpleDriveline, SimpleLine},
    math::Vec3,
    physics::{Body, System},
    shaft::checkpoint::Train,
    wheeled::SuspensionSpec,
};

// Tolerances relative to the largest magnitude of the row (at least 1). SPLIT holds for the probes, whose speeds are
// imposed. In the run the split follows the solved speeds: on the bias ramp the torque of a wheel moves by up to the axle
// torque (twice that of a wheel) per rad/s of speed difference, so with two speeds of up to 70 rad/s, each to SPEED,
// TORQUE = 2 * 2 * 70 * SPEED.
const SPEED: f64 = 1e-12;
const SPLIT: f64 = 1e-13;
const TORQUE: f64 = 2.8e-10;
const DT: f64 = 1e-3;

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

const FILES: [&str; 3] = [
    "hmmwv/driveline/HMMWV_DrivelineSimple.json",
    "MAN/driveline/MAN_5t_DrivelineSimple.json",
    "MAN/driveline/MAN_5t_DrivelineSimpleXWD.json",
];

fn bench(variant: usize) -> (System, Train, Couplings, Vec<usize>, SimpleLine) {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(2000., Vec3::new(0., 0., 0.5)).unwrap();
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let spec = SuspensionSpec::from_json(&data("generic/suspension/RigidSuspension.json")).unwrap();
    let mut axles = Vec::new();
    for i in 0..if variant < 2 { 2 } else { variant - 1 } {
        let spin = [3. + 2. * i as f64, 5. + i as f64];
        let location = Vec3::new(1.5 - 1.2 * i as f64, 0., 0.);
        let axle = spec
            .install(
                &mut world, &mut train, &mut links, chassis, location, spin, None,
            )
            .unwrap();
        axles.extend(axle.shafts());
    }
    let model = SimpleDriveline::from_json(&data(FILES[variant.min(2)])).unwrap();
    let line = SimpleLine::new(model, &train, &axles).unwrap();
    (world, train, links, axles, line)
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
fn the_simple_drivelines_match_chrono() {
    let text = include_str!("driveline-simple.csv");
    let mut largest = [0_f64; 2];
    for variant in 0..6 {
        let mut rows = text
            .lines()
            .map(|l| l.split(',').collect::<Vec<_>>())
            .filter(|r| r[0] == variant.to_string());
        let (mut world, mut train, mut links, axles, mut line) = bench(variant);
        assert_eq!(line.template_name(), rows.next().unwrap()[1]);
        let n = axles.len() / 2;
        let mut check = |step: i32, line: &SimpleLine, train: &Train| {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .iter()
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row[1], f64::from(step));
            assert_eq!(row[2], line.num_driven_axles() as f64);
            assert_eq!(row[3 + 4 * n + 1..], line.max_bias());
            let mut speeds = vec![line.output_driveshaft_speed()];
            speeds.extend(axles.iter().map(|&id| train.shafts[id].speed));
            let mut expected = [vec![row[3]], Vec::new()];
            for axle in row[4..4 + 4 * n].chunks(4) {
                expected[0].extend(&axle[..2]);
                expected[1].extend(&axle[2..]);
            }
            let errors = [
                worst(&speeds, &expected[0]),
                worst(&line.spindle_torques(train).unwrap(), &expected[1]),
            ];
            assert!(
                errors[0] <= SPEED && errors[1] <= if step < 0 { SPLIT } else { TORQUE },
                "variant {variant} step {step}: {errors:?}"
            );
            for k in 0..2 {
                largest[k] = largest[k].max(errors[k]);
            }
        };
        let start: Vec<f64> = axles.iter().map(|&id| train.shafts[id].speed).collect();
        for k in 0..8 {
            for i in 0..n {
                let sign = if k % 2 == 1 { -1. } else { 1. };
                let base = 4. + i as f64;
                train.shafts[axles[2 * i]].speed = sign * base;
                train.shafts[axles[2 * i + 1]].speed =
                    sign * (base + 0.0625 * k as f64 * (i + 1) as f64);
            }
            line.synchronize(&mut train, if k & 2 == 0 { 240. } else { -240. })
                .unwrap();
            check(-1 - k, &line, &train);
        }
        for (&id, speed) in axles.iter().zip(start) {
            train.shafts[id].speed = speed;
        }
        for step in 0..200 {
            if step == 65 {
                assert_eq!(line.set_zero_torque_band(10.).is_some(), variant < 2);
            }
            if step == 170 {
                line.disconnect(&mut train, true).unwrap();
            }
            let torque = match step {
                0..50 => 300.,
                50..80 => 15.,
                80..150 => 200.,
                _ => 400.,
            };
            line.synchronize(&mut train, torque).unwrap();
            links.step(&mut world, &mut train, DT).unwrap();
            if (step + 1) % 5 == 0 {
                check(step + 1, &line, &train);
            }
        }
        assert!(rows.next().is_none());
    }
    eprintln!(
        "largest relative errors: speed {:.2e}, torque {:.2e}",
        largest[0], largest[1]
    );
}

/// By default the wheels run free after Disconnect; the compiled classes keep the last loads.
#[test]
fn disconnect_removes_the_loads() {
    for variant in [0, 3] {
        let (_, mut train, _, axles, mut line) = bench(variant);
        line.synchronize(&mut train, 300.).unwrap();
        assert!(axles.iter().all(|&id| train.shafts[id].torque != 0.));
        line.disconnect(&mut train, false).unwrap();
        assert!(axles.iter().all(|&id| train.shafts[id].torque == 0.));
        line.synchronize(&mut train, 300.).unwrap();
        assert!(axles.iter().all(|&id| train.shafts[id].torque == 0.));
    }
}

#[test]
fn invalid_input_is_refused() {
    let (_, mut train, _, axles, mut line) = bench(0);
    let model = |k: usize| SimpleDriveline::from_json(&data(FILES[k])).unwrap();
    let repeated = [axles[0], axles[0], axles[2], axles[3]];
    for bad in [&axles[..2], &repeated, &[0, 1, 2, usize::MAX]] {
        assert!(SimpleLine::new(model(0), &train, bad).is_none());
    }
    for bad in [&axles[..0], &axles[..3], &repeated[..2]] {
        assert!(SimpleLine::new(model(2), &train, bad).is_none());
    }
    let before = format!("{line:?} {train:?}");
    assert!(line.synchronize(&mut train, f64::NAN).is_none());
    assert!(line.synchronize(&mut train, f64::INFINITY).is_none());
    for band in [-1., f64::NAN, f64::INFINITY] {
        assert!(line.set_zero_torque_band(band).is_none());
    }
    assert_eq!(format!("{line:?} {train:?}"), before);
    let mut empty = Train::default();
    assert!(line.synchronize(&mut empty, 100.).is_none());
    assert!(line.disconnect(&mut empty, false).is_none());
    assert!(line.spindle_torques(&empty).is_none());
}
