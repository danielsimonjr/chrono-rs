//! The M113 TrackedVehicle files replayed from the real Chrono file constructor
//! (src/tests/rust/track-vehicle.sh): single pin, double pin, double pin with the BDS
//! driveline, band bushing and ANCF band. Each row holds the track offsets, the chassis mass, the
//! chassis reference frame after Initialize, the driveline parameters and, per side, the
//! shoe count and the world positions of the sprocket gear and the idler wheel.
//!
//! Tolerance: 1e-12 relative to max(1, |value|). The positions go through one frame
//! transform, which Chrono applies with a rotation matrix and the port with a quaternion.
use chrono_rs::driveline::track::{TrackDriveline, TrackedVehicleDescription};
use chrono_rs::math::{Frame, Quat, Vec3};

const TOLERANCE: f64 = 1e-12;
const FILES: [&str; 5] = [
    "SinglePin",
    "DoublePin",
    "DoublePin_BDS",
    "BandBushing",
    "BandANCF",
];

fn data(path: &str) -> Option<String> {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}",
        env!("CARGO_MANIFEST_DIR")
    ))
    .ok()
}

fn file(name: &str) -> String {
    data(&format!("M113/vehicle/M113_Vehicle_{name}.json")).unwrap()
}

#[test]
fn vehicles_match_the_real_file_constructor() {
    let mut worst = 0f64;
    let mut rows = 0;
    for line in include_str!("track-vehicle.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let description =
            TrackedVehicleDescription::from_json(&file(FILES[r[0] as usize])).unwrap();
        let parts = description.load(data).unwrap();
        let chassis = Frame {
            position: Vec3::new(r[4], r[5], r[6]),
            rotation: Quat::new(r[7], r[8], r[9], r[10]),
        };
        let mut got = vec![
            description.offsets[0],
            description.offsets[1],
            parts.chassis.properties.mass,
        ];
        got.extend(&r[4..11]);
        got.extend(parts.driveline.to_numbers());
        let placed = parts.placed(chassis).unwrap();
        for (side, [gear, wheel]) in placed.into_iter().enumerate() {
            got.push(parts.tracks[side].description.shoes.count as f64);
            got.extend([gear.x, gear.y, gear.z, wheel.x, wheel.y, wheel.z]);
        }
        assert_eq!(got.len(), r.len() - 1, "{line}");
        for (k, (a, b)) in got.iter().zip(&r[1..]).enumerate() {
            let error = (a - b).abs() / b.abs().max(1.);
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "file {} number {k}: {a} vs {b}", r[0]);
        }
        rows += 1;
    }
    assert_eq!(rows, FILES.len());
    println!("track vehicle: {rows} files, largest relative error {worst:e}");
}

#[test]
fn rejections() {
    let text = file("SinglePin");
    for bad in [
        text.replace("\"TrackedVehicle\"", "\"WheeledVehicle\""),
        text.replace("\"Vehicle\"", "\"Chassis\""),
        text.replace("\"Offset\":             1.0795", "\"Offset\": \"a\""),
        text.replace(
            "    {\n      \"Input File\":         \"M113/track_assembly/M113_TrackAssemblySinglePin_Right.json\",\n      \"Offset\":             -1.0795\n    }\n",
            "",
        )
        .replace("},\n\n  ]", "}\n  ]"),
        text.replace("\"M113/chassis/M113_Chassis.json\"", "\"\""),
    ] {
        assert_ne!(bad, text);
        assert!(TrackedVehicleDescription::from_json(&bad).is_none(), "{bad}");
    }
    // A missing part file fails the load.
    let description = TrackedVehicleDescription::from_json(&text).unwrap();
    assert!(description.load(|_| None).is_none());
    // The driveline reader takes both templates and nothing else.
    let simple = data("M113/driveline/M113_SimpleTrackDriveline.json").unwrap();
    assert_eq!(
        TrackDriveline::from_json(&simple),
        Some(TrackDriveline::Simple { bias: 1. })
    );
    assert!(TrackDriveline::from_json(&text).is_none());
}

#[test]
fn initialize_json_at_speed() {
    use chrono_rs::{
        coupled::Couplings, physics::System, shaft::checkpoint::Train,
        vehicle_models::tracked_sync::TrackedDrive,
    };
    let pose = Frame::new(
        Vec3::new(1.5, -0.7, 0.9),
        Quat::from_axis_angle(Vec3::Z, 0.4) * Quat::from_axis_angle(Vec3::X, 0.05),
    );
    let mut count = 0;
    for line in include_str!("track-vehicle-speed.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let json = file(FILES[count]);
        assert_eq!(r[0], count as f64);
        let mut world = System::new(Vec3::ZERO);
        let mut train = Train::default();
        let mut links = Couplings::default();
        let car = TrackedDrive::install_json(
            &json,
            data,
            pose,
            r[1],
            (&mut world, &mut train, &mut links),
        )
        .unwrap();
        let chassis = world.body(car.installed.chassis.body).unwrap();
        let (p, v) = (chassis.position, chassis.velocity);
        let mut values = vec![p.x, p.y, p.z, v.x, v.y, v.z];
        for t in &car.installed.tracks {
            let v = world.body(t.shoes[0]).unwrap().velocity;
            values.extend([t.shoes.len() as f64, v.x, v.y, v.z]);
        }
        assert_eq!(values.len(), r.len() - 2);
        for (a, b) in values.iter().zip(&r[2..]) {
            assert!((a - b).abs() <= TOLERANCE, "{}: {a} vs {b}", FILES[count]);
        }
        count += 1;
    }
    assert_eq!(count, 4);
    let mut world = System::new(Vec3::ZERO);
    let mut train = Train::default();
    let mut links = Couplings::default();
    for (name, speed) in [("SinglePin", f64::NAN), ("BandANCF", 1.)] {
        assert!(TrackedDrive::install_json(
            &file(name),
            data,
            pose,
            speed,
            (&mut world, &mut train, &mut links)
        )
        .is_err());
        assert!(world.bodies().is_empty() && train.shafts.is_empty());
    }
    assert!(world.set_smc(Some(chrono_rs::physics::Smc::default())));
    let smc = TrackedDrive::install_json(
        &file("SinglePin"),
        data,
        pose,
        0.,
        (&mut world, &mut train, &mut links),
    )
    .unwrap();
    assert_eq!(
        world.body(smc.installed.chassis.body).unwrap().velocity,
        Vec3::ZERO
    );
    assert!(world.smc().is_some());
}

#[test]
fn coarse_ancf_requires_a_chrono_contact_method_before_installation() {
    use chrono_rs::{
        coupled::Couplings, joints::Solver, physics::System, shaft::checkpoint::Train,
        vehicle_models::tracked_sync::TrackedDrive,
    };
    let read = |path: &str| {
        let text = data(path)?;
        Some(
            text.replace("Number Elements Length\": 3", "Number Elements Length\": 1")
                .replace("Number Elements Width\": 4", "Number Elements Width\": 1"),
        )
    };
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::Psor;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let mut install = |world: &mut System| {
        TrackedDrive::install_json(
            &file("BandANCF"),
            read,
            Frame::IDENTITY,
            0.,
            (world, &mut train, &mut links),
        )
    };
    assert!(world.set_nsc(None));
    assert!(install(&mut world).is_err());
    assert!(world.bodies().is_empty() && world.mesh_count() == 0);
    assert!(world.set_smc(Some(Default::default())));
    let car = install(&mut world).unwrap();
    assert!(world.smc().is_some());
    assert_eq!(car.installed.chassis.body, 0);
    assert_eq!(world.mesh_count(), 2);
}

#[test]
fn band_tracks_start_at_rest_when_only_the_chassis_has_speed() {
    use chrono_rs::{
        coupled::Couplings, joints::Solver, physics::System, shaft::checkpoint::Train,
        vehicle_models::tracked_sync::TrackedDrive,
    };
    let pose = Frame::new(
        Vec3::new(1.5, -0.7, 0.9),
        Quat::from_axis_angle(Vec3::Z, 0.4) * Quat::from_axis_angle(Vec3::X, 0.05),
    );
    let grids = [
        (1, 1),
        (2, 1),
        (1, 2),
        (2, 2),
        (3, 1),
        (4, 1),
        (1, 3),
        (1, 4),
        (3, 4),
    ];
    let mut count = 0;
    for line in include_str!("track-vehicle-band-speed.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let (length, width) = grids[count / 2];
        assert_eq!(row.len(), 19);
        assert_eq!(row[0], length as f64);
        assert_eq!(row[1], width as f64);
        assert_eq!(row[2], [3.25, -1.75][count % 2]);
        let read = |path: &str| {
            let text = data(path)?;
            Some(
                text.replace(
                    "Number Elements Length\": 3",
                    &format!("Number Elements Length\": {length}"),
                )
                .replace(
                    "Number Elements Width\": 4",
                    &format!("Number Elements Width\": {width}"),
                ),
            )
        };
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = Solver::Psor;
        if (length, width) == (3, 4) {
            assert!(world.set_smc(Some(Default::default())));
        } else {
            assert!(world.set_nsc(Some(Default::default())));
        }
        let mut train = Train::default();
        let mut links = Couplings::default();
        let car = TrackedDrive::install_json(
            &file("BandANCF"),
            read,
            pose,
            row[2],
            (&mut world, &mut train, &mut links),
        )
        .unwrap();
        let chassis = world.body(car.installed.chassis.body).unwrap();
        let (p, v) = (chassis.position, chassis.velocity);
        let mut values = vec![p.x, p.y, p.z, v.x, v.y, v.z];
        assert_eq!(world.mesh_count(), 2);
        for t in &car.installed.tracks {
            let mut tread = 0.0_f64;
            for &id in &t.shoes {
                let body = world.body(id).unwrap();
                if world.smc().is_some() {
                    assert_eq!(body.hertz_material.young, 1e7);
                    assert_eq!(body.hertz_material.poisson, f64::from(0.3_f32));
                    let m = body.smc_material;
                    assert_eq!([m.kn, m.kt, m.gn, m.gt], [2e5, 2e5, 40., 20.]);
                }
                let speed = body.velocity.norm();
                assert!(speed.is_finite());
                tread = tread.max(speed);
            }
            let mesh = world.mesh(t.ancf.as_ref().unwrap().0).unwrap();
            let rates = mesh.state().1;
            assert_eq!(rates.len(), 6 * mesh.node_count());
            assert!(rates.iter().all(|v| v.is_finite()));
            let rate = rates.into_iter().map(f64::abs).fold(0., f64::max);
            values.extend([
                t.shoes.len() as f64,
                tread,
                mesh.node_count() as f64,
                mesh.element_count() as f64,
                rate,
            ]);
        }
        assert_eq!(values.len(), row.len() - 3);
        for (i, (value, expected)) in values.iter().zip(&row[3..]).enumerate() {
            assert!(
                (value - expected).abs() <= TOLERANCE,
                "case {count} column {i}: {value} vs {expected}"
            );
        }
        count += 1;
    }
    assert_eq!(count, 2 * grids.len());
}
