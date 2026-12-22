//! Replay ChNarrowphase::MPRCollision on every ordered pair of the eleven
//! convex shape types with support functions.
use chrono_rs::{
    collision::{mpr::mpr_collision, ConvexBody, ConvexShape},
    math::{Quat, Vec3},
};

// The iteration is replayed operation by operation; only the last bits of
// libm square roots could differ.
const TOL: f64 = 1e-12;

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

// Reads one shape record (21 values, a point count and the points).
pub fn shape(r: &[f64], at: &mut usize) -> ConvexBody {
    let s = &r[*at..];
    let count = s[21] as usize;
    let extra: Vec<Vec3> = (0..count).map(|k| v(&s[22 + 3 * k..])).collect();
    *at += 22 + 3 * count;
    let d = v(&s[8..11]);
    let shape = match s[0] as i32 {
        0 => ConvexShape::Sphere { radius: d.x },
        1 => ConvexShape::Ellipsoid { semi_axes: d },
        2 => ConvexShape::Box { half: d },
        3 => ConvexShape::RoundedBox {
            half: d,
            sweep: s[11],
        },
        4 => ConvexShape::Cylinder {
            radius: d.x,
            half_length: d.z,
        },
        5 => ConvexShape::RoundedCylinder {
            radius: d.x,
            half_length: d.z,
            sweep: s[11],
        },
        6 => ConvexShape::Capsule {
            radius: d.x,
            half_length: d.y,
        },
        7 => ConvexShape::ConvexHull(extra),
        12 => ConvexShape::Triangle([v(&s[12..]), v(&s[15..]), v(&s[18..])]),
        14 => ConvexShape::Cone {
            radius: d.x,
            half_height: d.z,
        },
        15 => ConvexShape::Tetrahedron([extra[0], extra[1], extra[2], extra[3]]),
        _ => ConvexShape::Other,
    };
    ConvexBody {
        shape,
        position: v(&s[1..4]),
        rotation: Quat::new(s[4], s[5], s[6], s[7]),
    }
}

#[test]
fn every_pair_matches_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("collision-mpr.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 850);
    let (mut hits, mut worst) = (0, 0f64);
    for r in &rows {
        let mut at = 2;
        let a = shape(r, &mut at);
        let b = shape(r, &mut at);
        let got =
            mpr_collision(&a, &b, r[1], true).unwrap_or_else(|| panic!("case {} rejected", r[0]));
        assert_eq!(got.is_some(), r[at] == 1., "case {}", r[0]);
        let Some(c) = got else { continue };
        hits += 1;
        let points = [c.normal, c.point_a, c.point_b];
        let values = points.iter().flat_map(|p| [p.x, p.y, p.z]).chain([c.depth]);
        for (j, (g, w)) in values.zip(&r[at + 1..]).enumerate() {
            assert!((g - w).abs() <= TOL, "case {} field {j}: {g} vs {w}", r[0]);
            worst = worst.max((g - w).abs());
        }
    }
    eprintln!("largest difference {worst:e}");
    assert_eq!(hits, 553);
}

#[test]
fn rejections() {
    let ball = ConvexBody {
        shape: ConvexShape::Sphere { radius: 0.5 },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    let near = ConvexBody {
        position: Vec3::X * 0.9,
        ..ball.clone()
    };
    let hit = mpr_collision(&ball, &near, 0., false).unwrap().unwrap();
    assert!((hit.depth + 0.1).abs() < 1e-12 && (hit.normal - Vec3::X).norm() < 1e-12);
    assert_eq!(
        mpr_collision(
            &ball,
            &ConvexBody {
                position: Vec3::X * 1.1,
                ..ball.clone()
            },
            0.,
            false
        ),
        Some(None)
    );
    for env in [-1e-3, f64::NAN] {
        assert!(mpr_collision(&ball, &near, env, false).is_none());
    }
    let other = ConvexBody {
        shape: ConvexShape::Other,
        ..ball.clone()
    };
    assert!(mpr_collision(&ball, &other, 0., false).is_none());
    for bad in [
        ConvexShape::ConvexHull(vec![]),
        ConvexShape::ConvexHull(vec![Vec3::ZERO; 4097]),
        ConvexShape::Cone {
            radius: 0.,
            half_height: 1.,
        },
    ] {
        assert!(mpr_collision(
            &ConvexBody {
                shape: bad,
                ..ball.clone()
            },
            &near,
            0.,
            false
        )
        .is_none());
    }
}
