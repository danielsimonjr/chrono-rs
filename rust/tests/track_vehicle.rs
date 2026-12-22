//! The M113 TrackedVehicle files replayed from the real Chrono file constructor
//! (src/tests/rust/track-vehicle.sh): single pin, double pin, double pin with the BDS
//! driveline and band bushing. Each row holds the track offsets, the chassis mass, the
//! chassis reference frame after Initialize, the driveline parameters and, per side, the
//! shoe count and the world positions of the sprocket gear and the idler wheel.
//!
//! Tolerance: 1e-12 relative to max(1, |value|). The positions go through one frame
//! transform, which Chrono applies with a rotation matrix and the port with a quaternion.
use chrono_rs::driveline::track::{TrackDriveline, TrackedVehicleDescription};
use chrono_rs::math::{Frame, Quat, Vec3};

const TOLERANCE: f64 = 1e-12;
const FILES: [&str; 4] = ["SinglePin", "DoublePin", "DoublePin_BDS", "BandBushing"];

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
    assert_eq!(rows, 4);
    println!("track vehicle: {rows} files, largest relative error {worst:e}");
}

#[test]
fn rejections() {
    let text = file("SinglePin");
    // The ANCF band assembly is not ported.
    let ancf = TrackedVehicleDescription::from_json(&file("BandANCF")).unwrap();
    assert!(ancf.load(data).is_none());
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
