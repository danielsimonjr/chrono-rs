//! Geometry and force of ChHydraulicCylinder replayed against the compiled class (src/tests/rust/hydraulic-cylinder.sh): three
//! cylinders at three strokes, the last two in the end dampers.
//!
//! Tolerance, relative: 1e-15, a few roundings (measured 0 native and Wasm).
use chrono_rs::hydraulic::{Cylinder, State};

const TOL: f64 = 1e-15;

#[test]
fn the_cylinder_follows_the_compiled_class() {
    let mut worst = 0f64;
    let text = include_str!("hydraulic-cylinder.csv");
    for line in text.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(v.len(), 15);
        let cylinder = Cylinder {
            piston_diameter: v[0],
            rod_diameter: v[1],
            lengths: [v[2], v[3]],
        };
        let (stroke, speed) = (v[4], v[5]);
        let got = [
            cylinder.areas().unwrap(),
            cylinder.chamber_lengths(stroke).unwrap(),
            cylinder.volumes(stroke).unwrap(),
        ];
        let force = cylinder.force([v[6], v[7]], stroke, speed).unwrap();
        for (g, w) in got.as_flattened().iter().chain([&force]).zip(&v[8..]) {
            let e = ((g - w) / w).abs();
            assert!(e <= TOL, "{g} against {w}");
            worst = worst.max(e);
        }
    }
    assert_eq!(text.lines().count(), 9);
    eprintln!("largest relative error {worst:.3e}");
    // A closed chamber, a rod as thick as the piston and numbers that are not finite are refused.
    let cylinder = Cylinder::default();
    for stroke in [-0.15, 0.15, 0.2, f64::NAN] {
        assert!(cylinder.chamber_lengths(stroke).is_err() && cylinder.volumes(stroke).is_err());
    }
    for rod_diameter in [-0.01, 0.08, f64::NAN] {
        let bad = Cylinder {
            rod_diameter,
            ..cylinder
        };
        assert!(bad.areas().is_err() && bad.force([0.; 2], 0., 0.).is_err());
    }
    // A new circuit starts from the pressures of the cylinder and none behind the throttle.
    let state = State::default();
    assert_eq!(state.pressure, [3.3e6, 4.4e6, 0.]);
    let default = Cylinder::default();
    assert_eq!(
        (
            default.piston_diameter,
            default.rod_diameter,
            default.lengths
        ),
        (0.08, 0.035, [0.15; 2])
    );
}
