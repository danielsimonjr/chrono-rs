//! The driveline classes of the ARTcar, BMW E90, CityBus, FEDA, Gator, G500,
//! Generic, HMMWV, Jeep Cherokee and Sedan models, then of the Duro, Kraz, MTV
//! and Unimog U401 models, then of the MAN, mrole and UAZBUS
//! models, against their
//! descriptions in [chrono_rs::vehicle_models], read by the existing
//! ShaftSpec and SimpleDriveline readers. Generator:
//! src/tests/rust/models-drivelines.sh. Columns: variant, kind (0
//! ShaftsDriveline2WD, 1 ShaftsDriveline4WD, 2 SimpleDriveline, 3
//! SimpleDrivelineXWD), then 16
//! values, zero padded (see the generator).
//!
//! The shaft drivelines are installed on a fixed chassis and read back from
//! the train: shaft inertias, gear axes and signed ratios, and the capacities
//! of the locking clutches. The central differential box inertia of the 4WD
//! class is required by the reader but does not reach a shaft (Chrono attaches
//! the central differential to the driveshaft), so only the C++ round trip of
//! the generator checks it.
//!
//! Tolerance, declared before the comparison: exact. The numbers pass through
//! `%.17g` text and are copied without arithmetic, except for the sign of the
//! conical gear ratios, which is exact.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    driveline::{ShaftSpec, SimpleDriveline},
    math::Vec3,
    physics::{Body, System},
    shaft::{checkpoint::Train, Link, Shaft},
    vehicle_models,
};

const CLASSES: [&str; 29] = [
    "BMW_E90_Driveline",
    "CityBus_Driveline2WD",
    "Gator_Driveline2WD",
    "Generic_Driveline2WD",
    "HMMWV_Driveline2WD",
    "Sedan_Driveline2WD",
    "ARTcar_Driveline4WD",
    "FEDA_Driveline4WD",
    "G500_Driveline4WD",
    "Generic_Driveline4WD",
    "HMMWV_Driveline4WD",
    "Cherokee_Driveline4WD",
    "Generic_SimpleDriveline",
    "HMMWV_SimpleDriveline",
    // Duro, Kraz, MTV and Unimog U401.
    "U401_Driveline2WD",
    "Duro_Driveline4WD",
    "Kraz_tractor_Driveline",
    "FMTV_Driveline4WD",
    "U401_Driveline4WD",
    "FMTV_SimpleDriveline",
    // Block of the MAN, mrole and UAZBUS drivelines.
    "mrole_Driveline2WD",
    "UAZBUS_Driveline2WD",
    "MAN_5t_Driveline4WD",
    "mrole_Driveline4WD",
    "UAZBUS_Driveline4WD",
    "MAN_5t_SimpleDriveline",
    "mrole_SimpleDriveline",
    "MAN_5t_SimpleDrivelineXWD",
    "mrole_SimpleDrivelineXWD",
];
const KINDS: [usize; 29] = [
    0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 2, 2, 0, 1, 1, 1, 1, 2, 0, 0, 1, 1, 1, 2, 2, 3, 3,
];

fn capacity(train: &Train, id: usize) -> f64 {
    let Link::Clutch { capacity, .. } = train.links[id] else {
        panic!("link {id} is not a clutch")
    };
    capacity
}

fn gear(links: &Couplings, id: usize) -> (Vec3, Vec3, f64) {
    let Coupling::Gearbox {
        axis,
        output_axis,
        ratio,
        ..
    } = links.links[id]
    else {
        panic!("coupling {id} is not a gearbox")
    };
    (axis, output_axis.unwrap(), ratio)
}

/// The values of the generator columns, read back from the installed train.
fn shaft_values(text: &str, wheels: usize) -> Vec<f64> {
    let spec = ShaftSpec::from_json(text).unwrap();
    assert_eq!(spec.wheel_count(), wheels);
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1000., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    let mut train = Train {
        shafts: vec![
            Shaft {
                speed: 0.,
                inertia: 1.,
                angle: 0.,
                torque: 0.,
                fixed: false,
            };
            wheels
        ],
        ..Train::default()
    };
    let mut links = Couplings::default();
    let axles: Vec<usize> = (0..wheels).collect();
    let d = spec
        .install(&world, &mut train, &mut links, 0, &axles)
        .unwrap();
    assert_eq!(d.gears.len(), wheels / 2);
    let (motor, axle, _) = gear(&links, d.gears[0]);
    let mut v = vec![motor.x, motor.y, motor.z, axle.x, axle.y, axle.z];
    v.push(train.shafts[d.drive].inertia);
    let ratios: Vec<f64> = d.gears.iter().map(|&g| -gear(&links, g).2).collect();
    for &g in &d.gears {
        let (m, a, _) = gear(&links, g);
        assert_eq!((m, a), (motor, axle));
    }
    if wheels == 2 {
        v.push(train.shafts[d.carriers[0]].inertia);
        v.push(ratios[0]);
        assert_eq!(d.locks.len(), 1);
        v.push(capacity(&train, d.locks[0]));
    } else {
        v.extend(d.branches.iter().map(|&b| train.shafts[b].inertia));
        // The central box column, filled from the class value by the caller.
        v.push(f64::NAN);
        v.extend(d.carriers.iter().map(|&c| train.shafts[c].inertia));
        v.extend(&ratios);
        assert_eq!(d.locks.len(), 3);
        let axle_limit = capacity(&train, d.locks[1]);
        assert_eq!(capacity(&train, d.locks[2]), axle_limit);
        v.extend([axle_limit, capacity(&train, d.locks[0])]);
    }
    v
}

fn xwd_values(text: &str) -> Vec<f64> {
    let SimpleDriveline::Xwd { bias } = SimpleDriveline::from_json(text).unwrap() else {
        panic!("not an XWD simple driveline")
    };
    vec![bias]
}

fn simple_values(text: &str) -> Vec<f64> {
    let SimpleDriveline::Simple(model) = SimpleDriveline::from_json(text).unwrap() else {
        panic!("not a two-axle simple driveline")
    };
    let (fraction, ratios, biases) = model.parameters();
    vec![fraction, biases[0], biases[1], ratios[0], ratios[1]]
}

#[test]
fn model_drivelines_match_cpp() {
    let text = include_str!("models-drivelines.csv");
    let mut count = 0;
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 18, "row {n}");
        let (variant, kind) = (row[0] as usize, row[1] as usize);
        assert_eq!(variant, n);
        assert_eq!(kind, KINDS[n]);
        let class = CLASSES[variant];
        let json = vehicle_models::json(class).unwrap();
        let mut actual = match kind {
            0 => shaft_values(&json, 2),
            1 => shaft_values(&json, 4),
            2 => simple_values(&json),
            _ => xwd_values(&json),
        };
        if kind == 1 {
            actual[9] = row[2 + 9];
        }
        assert!(row[2 + actual.len()..].iter().all(|&x| x == 0.), "{class}");
        for (i, a) in actual.iter().enumerate() {
            assert_eq!(*a, row[2 + i], "{class} value {i}");
            count += 1;
        }
    }
    assert_eq!(text.lines().count(), CLASSES.len());
    eprintln!("{count} values, all exact");
}

#[test]
fn simple_driveline_description_splits_torque_as_the_class() {
    // HMMWV_SimpleDriveline: front fraction 0.5, conical ratios 0.25, maximum
    // biases 2. Equal wheel speeds give the open split of ChSimpleDriveline;
    // a slipping front left wheel reaches the bias limit of the front axle.
    let model = SimpleDriveline::from_json(&vehicle_models::json("HMMWV_SimpleDriveline").unwrap())
        .unwrap();
    let (speed, torques) = model.evaluate(&[4., 4., 4., 4.], 100.).unwrap();
    assert_eq!(speed, 1.);
    assert_eq!(torques.unwrap(), vec![100.; 4]);
    // The slow right wheel takes bias / (1 + bias) = 2/3 of the 200 N.m.
    let (_, torques) = model.evaluate(&[8., 4., 4., 4.], 100.).unwrap();
    let t = torques.unwrap();
    assert!(
        (t[0] - 200. / 3.).abs() < 1e-12 && (t[1] - 400. / 3.).abs() < 1e-12,
        "{t:?}"
    );
    assert_eq!(&t[2..], &[100., 100.]);
    // Below the zero-torque band of 20 N.m there is no update.
    assert_eq!(model.evaluate(&[4.; 4], 19.).unwrap().1, None);
}
