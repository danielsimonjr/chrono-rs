//! Vehicle shaft driveline JSON fixtures and mechanical equivalence.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    driveline::{ShaftDriveline, ShaftSpec},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::{checkpoint::Train, Link, Shaft},
};
use std::f64::consts::FRAC_PI_2;

macro_rules! vehicle {
    ($path:literal) => {
        include_str!(concat!("../../data/vehicle/", $path))
    };
}

const HMMWV_2: &str = vehicle!("hmmwv/driveline/HMMWV_Driveline2WD.json");
const HMMWV_4: &str = vehicle!("hmmwv/driveline/HMMWV_Driveline4WD.json");
const CUSTOM: &str = r#"{
  "Name":"Asymmetric test vehicle", "Type":"Driveline", "Template":"ShaftsDriveline4WD",
  "Shaft Direction":{"Motor Block":[0,1,0],"Axle":[0,0,-1]},
  "Shaft Inertia":{
    "Driveshaft":2, "Front Driveshaft":3, "Rear Driveshaft":4,
    "Central Differential Box":99, "Front Differential Box":5, "Rear Differential Box":6
  },
  "Gear Ratio":{"Front Conical Gear":0.25,"Rear Conical Gear":0.5},
  "Axle Differential Locking Limit":87, "Central Differential Locking Limit":123
}"#;

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1000., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    let train = Train {
        shafts: [0., 2., 4., 6.]
            .into_iter()
            .map(|speed| Shaft {
                speed,
                inertia: 1.,
                angle: 0.,
                torque: 0.,
                fixed: false,
            })
            .collect(),
        ..Train::default()
    };
    (world, train, Couplings::default())
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-8, "{a} vs {b}");
}

fn limit(train: &Train, id: usize) -> f64 {
    let Link::Clutch {
        capacity,
        modulation,
        ..
    } = train.links[id]
    else {
        panic!()
    };
    assert_eq!(modulation, 0.);
    capacity
}

#[test]
fn all_twenty_bundled_shaft_drivelines_install_with_their_own_parameters() {
    let fixtures = [
        (vehicle!("Nissan_Patrol/json/suv_Driveline2WD.json"), 2, 0.2),
        (vehicle!("Polaris/Polaris_4WD.json"), 4, 0.2),
        (vehicle!("VW_microbus/json/van_Driveline2WD.json"), 2, 0.2),
        (vehicle!("VW_microbus/json/van_Driveline4WD.json"), 4, 0.236),
        (
            vehicle!("articulated_chassis/ACV_Driveline2WD.json"),
            2,
            0.2433,
        ),
        (vehicle!("audi/json/audi_Driveline2WD.json"), 2, 0.2),
        (
            vehicle!("citybus/driveline/CityBus_Driveline2WD.json"),
            2,
            0.2,
        ),
        (vehicle!("duro/drivelines/duro_driveline_4x4.json"), 4, 0.2),
        (vehicle!("fmi/wheeled_vehicle/Driveline2WD.json"), 2, 0.2),
        (
            vehicle!("fmi/wheeled_vehicle_ptrain/Driveline2WD.json"),
            2,
            0.2,
        ),
        (vehicle!("gator/json/Gator_Driveline2WD.json"), 2, 1.),
        (
            vehicle!("gclass/driveline/G500_Driveline4WD.json"),
            4,
            0.2162,
        ),
        (vehicle!("generic/driveline/Driveline2WD.json"), 2, 0.2),
        (vehicle!("generic/driveline/Driveline4WD.json"), 4, 0.2),
        (HMMWV_2, 2, 0.2),
        (HMMWV_4, 4, 0.2),
        (vehicle!("mtv/driveline/FMTV_Driveline4WD.json"), 4, 0.128),
        (vehicle!("sedan/driveline/Sedan_Driveline2WD.json"), 2, 0.2),
        (vehicle!("uaz/driveline/UAZBUS_Driveline2WD.json"), 2, 0.2),
        (vehicle!("uaz/driveline/UAZBUS_Driveline4WD.json"), 4, 0.236),
    ];
    for (text, count, expected) in fixtures {
        let spec = ShaftSpec::from_json(text).unwrap_or_else(|| panic!("failed to parse {text}"));
        let (mut world, mut train, mut links) = setup();
        let wheel_ids = &[0, 1, 2, 3][..count];
        let ids = spec
            .install(&world, &mut train, &mut links, 0, wheel_ids)
            .unwrap();
        assert_eq!(ids.gears.len(), count / 2);
        let city_bus = text == vehicle!("citybus/driveline/CityBus_Driveline2WD.json");
        close(
            train.shafts[ids.drive].inertia,
            if city_bus { 1.5 } else { 0.5 },
        );
        for (&gear, &carrier) in ids.gears.iter().zip(&ids.carriers) {
            let Coupling::Gearbox { ratio, .. } = links.links[gear] else {
                panic!()
            };
            close(ratio, -expected);
            close(
                train.shafts[carrier].inertia,
                if city_bus { 1.6 } else { 0.6 },
            );
        }
        // Polaris omits these fields and relies on the 100 Nm defaults.
        for &lock in &ids.locks {
            close(limit(&train, lock), 100.);
        }
        links.step(&mut world, &mut train, 0.01).unwrap();
        for t in ids.spindle_torques(&train).unwrap() {
            close(t, 0.);
        }
    }
}

#[test]
fn hmmwv_files_reproduce_the_builtin_two_and_four_wheel_assemblies() {
    for (text, axles) in [(HMMWV_2, &[0, 1][..]), (HMMWV_4, &[0, 1, 2, 3][..])] {
        let (world, mut train, mut links) = setup();
        let (mut reference, mut base) = (train.clone(), links.clone());
        let spec = ShaftSpec::from_json(text).unwrap();
        let actual = spec
            .install(&world, &mut train, &mut links, 0, axles)
            .unwrap();
        let expected = ShaftDriveline::hmmwv(&world, &mut reference, &mut base, 0, axles).unwrap();
        assert_eq!(actual, expected);
        assert_eq!(
            links.checkpoint(&world, &train).unwrap(),
            base.checkpoint(&world, &reference).unwrap()
        );
    }
}

#[test]
fn asymmetric_gears_use_local_axes_and_distinct_box_inertias() {
    let (mut world, mut train, mut links) = setup();
    let body = world.body_mut(0).unwrap();
    body.fixed = false;
    body.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    body.angular_velocity = Vec3::new(-2., 1., 3.);
    let d = ShaftSpec::from_json(CUSTOM)
        .unwrap()
        .install(&world, &mut train, &mut links, 0, &[0, 1, 2, 3])
        .unwrap();
    // The central box is required in the file but has no separate shaft.
    assert_eq!(train.shafts.len(), 9);
    close(train.shafts[d.drive].inertia, 2.);
    close(limit(&train, d.locks[0]), 123.);
    // Local spin is [1,2,3]. Each ratio satisfies
    // -gear*(branch + 2) = carrier - 3 for the specified +Y and -Z axes.
    for (i, (speed, gear)) in [(6., -0.25), (-6., -0.5)].into_iter().enumerate() {
        let branch = train.shafts[d.branches[i]];
        let carrier = train.shafts[d.carriers[i]];
        close(branch.inertia, 3. + i as f64);
        close(branch.speed, speed);
        close(carrier.inertia, 5. + i as f64);
        close(carrier.speed, 1. + 4. * i as f64);
        close(limit(&train, d.locks[1 + i]), 87.);
        let Coupling::Gearbox {
            axis,
            output_axis,
            ratio,
            ..
        } = links.links[d.gears[i]]
        else {
            panic!()
        };
        assert_eq!(axis, Vec3::Y);
        assert_eq!(output_axis, Some(-Vec3::Z));
        close(ratio, gear);
    }
    close(train.shafts[d.drive].speed, 0.);
    links.step(&mut world, &mut train, 0.01).unwrap();
    for torque in links.reactions {
        close(torque, 0.);
    }
}

#[test]
fn malformed_specs_and_wrong_axle_counts_are_rejected_atomically() {
    for bad in [
        CUSTOM.replace("ShaftsDriveline4WD", "ShaftsDriveline5WD"),
        // The keys of a 4WD file do not describe the equal axles of an 8WD one.
        CUSTOM.replace("ShaftsDriveline4WD", "ShaftsDriveline8WD"),
        CUSTOM.replace("Central Differential Box", "Unknown"),
        CUSTOM.replace("Box\":99", "Box\":-1"),
        CUSTOM.replace("Driveshaft\":3", "Driveshaft\":0"),
        CUSTOM.replace("0.25", "0"),
        CUSTOM.replace("[0,1,0]", "[0,0,0]"),
        CUSTOM.replace("[0,0,-1]", "[0,-1]"),
        CUSTOM.replace("Limit\":87", "Limit\":-1"),
        format!("{CUSTOM} trailing"),
    ] {
        assert!(ShaftSpec::from_json(&bad).is_none(), "{bad}");
    }
    let (world, mut train, mut links) = setup();
    let before = links.checkpoint(&world, &train);
    let six = CUSTOM.replace("ShaftsDriveline4WD", "ShaftsDriveline6WD");
    for (text, ids) in [
        (HMMWV_2, &[0, 1, 2, 3][..]),
        (HMMWV_4, &[0, 1][..]),
        (CUSTOM, &[0, 1, 1, 2][..]),
        // The 6WD template takes the 4WD keys and six wheels.
        (&six, &[0, 1, 2, 3][..]),
    ] {
        let spec = ShaftSpec::from_json(text).unwrap();
        assert!(spec
            .install(&world, &mut train, &mut links, 0, ids)
            .is_none());
        assert_eq!(links.checkpoint(&world, &train), before);
    }
}
