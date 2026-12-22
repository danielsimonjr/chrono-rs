//! Replay ChNarrowphase::PRIMSCollision on every pair of primitive shapes.
use chrono_rs::{
    collision::prims::{prims_collision, ConvexBody, ConvexShape, PrimsOptions},
    math::{Quat, Vec3},
};

// Closed-form code compiled operation by operation: only the last bits may
// differ (libm square roots and trigonometry are not involved).
const TOL: f64 = 1e-12;

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

// Type, position, rotation, dimensions, sweep radius and triangle vertices,
// in the layout of ConvexShapeCustom.
fn body(r: &[f64]) -> ConvexBody {
    let d = v(&r[8..11]);
    let shape = match r[0] as i32 {
        0 => ConvexShape::Sphere { radius: d.x },
        6 => ConvexShape::Capsule {
            radius: d.x,
            half_length: d.y,
        },
        4 => ConvexShape::Cylinder {
            radius: d.x,
            half_length: d.z,
        },
        5 => ConvexShape::RoundedCylinder {
            radius: d.x,
            half_length: d.z,
            sweep: r[11],
        },
        2 => ConvexShape::Box { half: d },
        3 => ConvexShape::RoundedBox {
            half: d,
            sweep: r[11],
        },
        12 => ConvexShape::Triangle([v(&r[12..15]), v(&r[15..18]), v(&r[18..21])]),
        _ => ConvexShape::Other,
    };
    ConvexBody {
        shape,
        position: v(&r[1..4]),
        rotation: Quat::new(r[4], r[5], r[6], r[7]),
    }
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("collision-prims.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn replay(row: &[f64], quirks: bool) -> Result<f64, String> {
    let a = body(&row[3..24]);
    let b = body(&row[24..45]);
    let options = PrimsOptions {
        separation: row[2],
        edge_radius: row[1],
        compiled_quirks: quirks,
    };
    let out = prims_collision(&a, &b, &options).ok_or("rejected")?;
    if out.handled != (row[45] == 1.) || out.contacts.len() != row[46] as usize {
        return Err(format!(
            "flag {} count {} vs {} {}",
            out.handled,
            out.contacts.len(),
            row[45],
            row[46]
        ));
    }
    let mut worst = 0f64;
    for (k, c) in out.contacts.iter().enumerate() {
        let e = &row[47 + 11 * k..58 + 11 * k];
        let points = [c.normal, c.point_a, c.point_b];
        let got = points
            .iter()
            .flat_map(|p| [p.x, p.y, p.z])
            .chain([c.depth, c.effective_radius]);
        for (j, (g, w)) in got.zip(e).enumerate() {
            // A NaN on either side fails.
            if (g - w).abs().is_nan() || (g - w).abs() > TOL {
                return Err(format!("contact {k} field {j}: {g} vs {w}"));
            }
            worst = worst.max((g - w).abs());
        }
    }
    Ok(worst)
}

#[test]
fn every_pair_matches_cpp_as_compiled() {
    let rows = rows();
    assert_eq!(rows.len(), 1089);
    let mut contacts = 0;
    let mut worst = 0f64;
    for row in &rows {
        worst = worst.max(replay(row, true).unwrap_or_else(|e| panic!("case {}: {e}", row[0])));
        contacts += row[46] as usize;
    }
    eprintln!("largest difference {worst:e}");
    assert_eq!(contacts, 970);
}

#[test]
fn documented_mode_differs_only_on_two_defects() {
    // Parallel disjoint capsules: Chrono picks the cap of the second capsule
    // by pos.y. Box pairs whose witness points coincide: Chrono normalizes
    // roundoff. Everything else is identical.
    let rows = rows();
    let (mut caps, mut tangent) = (0, 0);
    for r in rows.iter().filter(|r| replay(r, false).is_err()) {
        match (r[3], r[24]) {
            (6., 6.) => caps += 1,
            (2., 2.) => {
                let witness =
                    |k: usize| v(&r[50 + 11 * k..53 + 11 * k]) - v(&r[53 + 11 * k..56 + 11 * k]);
                assert!(
                    (0..r[46] as usize).any(|k| witness(k).norm() < 1e-15),
                    "case {}",
                    r[0]
                );
                tangent += 1;
            }
            _ => panic!("case {}", r[0]),
        }
    }
    assert!(caps > 0 && tangent > 0);
}

#[test]
fn rejections() {
    let sphere = |radius| ConvexBody {
        shape: ConvexShape::Sphere { radius },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    let ok = PrimsOptions::default();
    assert!(prims_collision(&sphere(1.), &sphere(1.), &ok).is_some());
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(prims_collision(&sphere(bad), &sphere(1.), &ok).is_none());
    }
    for options in [
        PrimsOptions {
            separation: -1e-9,
            ..ok
        },
        PrimsOptions {
            separation: f64::NAN,
            ..ok
        },
        PrimsOptions {
            edge_radius: 0.,
            ..ok
        },
    ] {
        assert!(prims_collision(&sphere(1.), &sphere(1.), &options).is_none());
    }
    let tilted = ConvexBody {
        rotation: Quat::new(1., 0.1, 0., 0.),
        ..sphere(1.)
    };
    assert!(prims_collision(&tilted, &sphere(1.), &ok).is_none());
    let flat = ConvexBody {
        shape: ConvexShape::Triangle([Vec3::ZERO, Vec3::X, Vec3::X * 2.]),
        ..sphere(1.)
    };
    assert!(prims_collision(&flat, &sphere(1.), &ok).is_none());
    let thick = ConvexBody {
        shape: ConvexShape::RoundedBox {
            half: Vec3::new(0.1, 0.5, 0.5),
            sweep: 0.2,
        },
        ..sphere(1.)
    };
    assert!(prims_collision(&thick, &sphere(1.), &ok).is_none());
    // A box with a zero half-dimension has edges of zero length: Chrono's
    // segment_vs_edge divides zero by zero and box_box reports NaN contacts.
    let cube = ConvexBody {
        shape: ConvexShape::Box {
            half: Vec3::new(0.5, 0.5, 0.5),
        },
        ..sphere(1.)
    };
    let plate = ConvexBody {
        shape: ConvexShape::Box {
            half: Vec3::new(0.3, 0., 0.),
        },
        position: Vec3::new(0.1, 0., 0.45),
        ..sphere(1.)
    };
    assert!(prims_collision(&cube, &plate, &ok).is_none());
    assert!(prims_collision(&plate, &sphere(1.), &ok).is_none());
    let rim = ConvexBody {
        shape: ConvexShape::RoundedCylinder {
            radius: 0.5,
            half_length: 0.1,
            sweep: 0.2,
        },
        ..sphere(1.)
    };
    assert!(prims_collision(&rim, &sphere(1.), &ok).is_none());
}
