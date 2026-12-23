//! Replay ChWorldFrame and the base ChTerrain queries against the C++ table.
use chrono_rs::{
    math::Vec3,
    mbd_matrix::{Matrix, Matrix33},
    vehicle_core::{BaseTerrain, WorldFrame, DEFAULT_FRICTION},
};

/// Closed-form products of unit vectors with coordinates up to 2e3 m:
/// compared within 1e-15 absolute, scaled by the location magnitude (at least
/// 1). The measured error is 0: both sides do the same operations in the same
/// order; the bound leaves room for a few rounding steps.
const TOLERANCE: f64 = 1e-15;

fn rows() -> Vec<Vec<f64>> {
    include_str!("vehicle-world-frame.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn world(r: &[f64]) -> WorldFrame {
    match r[0] {
        0. => WorldFrame::iso(),
        1. => WorldFrame::y_up(),
        _ => {
            let d = &r[1..10];
            WorldFrame::from_rotation(Matrix([
                [d[0], d[1], d[2]],
                [d[3], d[4], d[5]],
                [d[6], d[7], d[8]],
            ]))
            .unwrap()
        }
    }
}

fn values(world: &WorldFrame, terrain: &BaseTerrain, loc: Vec3) -> Vec<f64> {
    let mut out = vec![f64::from(u8::from(world.is_iso()))];
    let q = world.quaternion();
    out.extend([q.w, q.x, q.y, q.z]);
    out.extend(world.rotation().0.as_flattened());
    for u in [
        world.vertical(),
        world.forward(),
        world.to_iso(loc),
        world.from_iso(loc),
    ] {
        out.extend([u.x, u.y, u.z]);
    }
    out.push(world.height(loc));
    let p = world.project(loc);
    out.extend([p.x, p.y, p.z]);
    let s = terrain.properties(loc).unwrap();
    out.extend([
        s.point.x, s.point.y, s.point.z, s.height, s.normal.x, s.normal.y, s.normal.z, s.friction,
    ]);
    out
}

#[test]
fn world_frames_and_base_terrain_match_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 7 * 5);
    let mut worst = 0f64;
    for r in &rows {
        let w = world(r);
        let loc = Vec3::new(r[10], r[11], r[12]);
        // The compiled point (x, y, 0) of ChTerrain::GetPoint.
        let terrain = BaseTerrain {
            world: w,
            compiled_quirks: true,
        };
        let actual = values(&w, &terrain, loc);
        let expected = &r[13..];
        assert_eq!(actual.len(), expected.len());
        let scale = loc.norm().max(1.);
        for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
            let err = (a - e).abs();
            assert!(
                err <= TOLERANCE * scale,
                "frame {} field {i}: {a} vs {e}",
                r[0]
            );
            worst = worst.max(err);
        }
        // IsISO only for the default frame, also after Set(identity).
        assert_eq!(w.is_iso(), r[0] == 0.);
        assert_eq!(terrain.friction(loc), DEFAULT_FRICTION);
    }
    eprintln!("largest error {worst:e}");
}

#[test]
fn documented_point_lies_below_the_location() {
    // Default (no quirk): the point is the projection onto the horizontal plane
    // of the world frame, so it differs from (x, y, 0) in a Y-up world and has
    // zero height along the vertical.
    for r in rows() {
        let w = world(&r);
        let loc = Vec3::new(r[10], r[11], r[12]);
        let p = BaseTerrain {
            world: w,
            compiled_quirks: false,
        }
        .point(loc)
        .unwrap();
        assert!(w.height(p).abs() <= 1e-12 * loc.norm().max(1.));
        assert!((w.project(loc) - p).norm() == 0.);
        if r[0] == 0. {
            assert_eq!(p, Vec3::new(loc.x, loc.y, 0.));
        }
    }
    let y_up = BaseTerrain {
        world: WorldFrame::y_up(),
        compiled_quirks: false,
    };
    assert_eq!(
        y_up.point(Vec3::new(1., 2., 3.)),
        Some(Vec3::new(1., 0., 3.))
    );
}

#[test]
fn rejects_improper_rotations_and_nonfinite_locations() {
    for m in [
        Matrix33::scale(2.),
        Matrix33::diagonal(Vec3::new(1., -1., 1.)),
        Matrix33::scale(f64::NAN),
        Matrix([[1., 0.1, 0.], [0., 1., 0.], [0., 0., 1.]]),
    ] {
        assert!(WorldFrame::from_rotation(m).is_none());
    }
    let t = BaseTerrain::default();
    assert!(t.properties(Vec3::new(0., f64::INFINITY, 0.)).is_none());
    assert!(t.point(Vec3::new(f64::NAN, 0., 0.)).is_none());
}
