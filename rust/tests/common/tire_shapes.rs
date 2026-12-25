//! Replay of the records of src/tests/rust/tire-visual.h: the visualization assets that a wheel and a tire put on their
//! spindle, for each wheel offset, side and visualization type.
//!
//! Tolerance, declared before the comparison: 1e-15 absolute on every number (closed-form frames: half sums, one square
//! root and one direction-axis construction per cylinder); counts, kinds and file indices exact.
use chrono_rs::{
    mbs_yaml::utils::VisualizationType,
    wheel::{Side, SpindlePart, SpindleShape, SpindleVisual, TireVisual, WheelVisual},
};

const TOLERANCE: f64 = 1e-15;

fn rows(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn close(label: &str, rust: f64, cpp: f64) -> f64 {
    let error = (rust - cpp).abs();
    assert!(error <= TOLERANCE, "{label}: {rust} against {cpp}");
    error
}

fn vis_type(code: f64) -> VisualizationType {
    match code {
        1. => VisualizationType::Primitives,
        2. => VisualizationType::Mesh,
        _ => VisualizationType::Collision,
    }
}

fn file_index(file: Option<&str>, names: &[&str]) -> f64 {
    match file {
        None => -1.,
        Some(f) => names.iter().position(|n| *n == f).map_or(2., |i| i as f64),
    }
}

/// Compare every record of `text` with the tire and the wheel that `parts` gives for its tire index. Returns the largest
/// error and the numbers of records 0 and 1.
pub fn replay(text: &str, parts: impl Fn(usize) -> (TireVisual, WheelVisual)) -> (f64, [usize; 2]) {
    let (mut largest, mut records) = (0f64, [0; 2]);
    for row in rows(text) {
        let (tire, wheel) = parts(row[1] as usize);
        if row[0] == 0. {
            records[0] += 1;
            largest = largest.max(close("GetVisualizationWidth", tire.width, row[2]));
            largest = largest.max(close("GetRadius", tire.radius, row[3]));
            continue;
        }
        records[1] += 1;
        let side = if row[3] == 0. {
            Side::Left
        } else {
            Side::Right
        };
        let vis = vis_type(row[4]);
        let mut spindle = SpindleVisual::new(side, row[2]).unwrap();
        assert_eq!(spindle.side(), side, "ChWheel::GetSide");
        spindle.add_wheel(&wheel, vis).unwrap();
        spindle.add_tire(&tire, vis).unwrap();
        let meshes = tire.meshes.clone().unwrap_or_default();
        let names = [meshes[0].as_str(), meshes[1].as_str()];
        assert_eq!(
            file_index(spindle.tire_mesh_file(), &names),
            row[5],
            "tire GetMeshFilename {row:?}"
        );
        assert_eq!(
            if wheel.mesh.is_some() { 0. } else { -1. },
            row[6],
            "wheel GetMeshFilename"
        );
        let shapes: Vec<(SpindlePart, SpindleShape)> =
            spindle.shapes().map(|(p, s)| (p, s.clone())).collect();
        assert_eq!(shapes.len() as f64, row[7], "shape count {row:?}");
        for (k, (part, shape)) in shapes.iter().enumerate() {
            assert_eq!(
                *part,
                [SpindlePart::Wheel, SpindlePart::Tire][k],
                "the wheel adds first"
            );
            let c = &row[8 + 10 * k..18 + 10 * k];
            let frame = shape.frame();
            let (kind, radius, height) = match shape {
                SpindleShape::Cylinder { radius, height, .. } => (0., *radius, *height),
                SpindleShape::Mesh { .. } => (1., 0., 0.),
            };
            assert_eq!(kind, c[0], "shape kind {row:?}");
            let p = frame.position;
            let q = frame.rotation;
            for (j, (r, e)) in [p.x, p.y, p.z, q.w, q.x, q.y, q.z, radius, height]
                .into_iter()
                .zip(&c[1..])
                .enumerate()
            {
                largest = largest.max(close(&format!("shape {k} entry {j} {row:?}"), r, *e));
            }
        }
        if let (6., 3., (_, SpindleShape::Mesh { file, .. })) = (row[1], row[4], &shapes[1]) {
            assert_eq!(Some(file), tire.contact_mesh.as_ref());
        }
        spindle.remove_tire();
        spindle.remove_wheel();
        assert_eq!(spindle.shapes().count() as f64, row[8 + 10 * shapes.len()]);
    }
    (largest, records)
}
