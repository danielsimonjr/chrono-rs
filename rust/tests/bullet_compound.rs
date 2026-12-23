//! A cylinder carried with a shape frame (a Bullet compound of one child) against the same cylinder added
//! centered, over a fixed box, from the compiled ChCollisionSystemBullet. Generator:
//! src/tests/rust/bullet-compound.sh, which describes the rows.
//!
//! cbtCompoundCollisionAlgorithm.cpp:128-140 runs the child pair only while the world box of the child touches the
//! world box of the other shape, without the contact breaking threshold of the broad phase. The world boxes are
//! those of [System::model_bounds]; [Aabb::overlaps_inclusive] is the test of the compiled class.
//!
//! No tolerance: the checks compare contact counts and the Boolean of the box test.
use chrono_rs::{
    geometry::Aabb,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
};
use std::f64::consts::FRAC_PI_2;

const ROWS: &str = include_str!("bullet-compound.csv");
// The literal of the generator, 15 digits of pi/4.
#[allow(clippy::approx_constant)]
const TILTS: [f64; 4] = [0., 0.1, 0.3, 0.785398163397448];

struct Row {
    part: usize,
    mode: usize,
    tilt: usize,
    lift: f64,
    count: usize,
}

fn rows() -> Vec<Row> {
    ROWS.lines()
        .map(|line| {
            let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            assert_eq!(v.len(), 9);
            Row {
                part: v[0] as usize,
                mode: v[1] as usize,
                tilt: v[2] as usize,
                lift: v[4],
                count: v[5] as usize,
            }
        })
        .collect()
}

/// World boxes of the cylinder (the compound child) and of the fixed box, as `Place` of the generator puts them.
fn boxes(tilt: f64, lift: f64) -> (Aabb, Aabb) {
    let rotation = Quat::from_axis_angle(Vec3::Y, tilt) * Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
    let center = Quat::from_axis_angle(Vec3::Y, tilt).rotate(Vec3::new(0., 0.1, 0.));
    let az = rotation.rotate(Vec3::Z).z.abs();
    let support = 0.125 * az + 0.25 * (1. - az * az).max(0.).sqrt();
    let mut world = System::new(Vec3::ZERO);
    // ChSystemNSC: the envelope 0.03 m enters the boxes.
    assert!(world.set_nsc(Some(Nsc::default())));
    let mut floor = Body::cuboid(1., Vec3::ZERO, Vec3::new(2., 2., 0.5)).unwrap();
    floor.fixed = true;
    let floor = world.add_body(floor);
    let position = center + Vec3::Z * (0.25 + lift + support);
    let mut cylinder = Body::cylinder(10., position, 0.25, 0.25).unwrap();
    cylinder.orientation = rotation;
    let cylinder = world.add_body(cylinder);
    let bounds = |id| world.model_bounds(id, false).unwrap().unwrap();
    (bounds(cylinder), bounds(floor))
}

#[test]
fn compound_child_runs_only_while_the_world_boxes_touch() {
    let rows = rows();
    assert_eq!(rows.len(), 2 * 4 * (41 + 29));
    let (mut culled, mut band) = (0, 0);
    for row in &rows {
        let (child, floor) = boxes(TILTS[row.tilt], row.lift);
        let touch = child.overlaps_inclusive(floor);
        if row.mode == 0 {
            // The framed cylinder has no contact while the boxes are apart.
            if !touch {
                assert_eq!(
                    row.count, 0,
                    "part {} tilt {} lift {}",
                    row.part, row.tilt, row.lift
                );
                culled += 1;
            }
        } else if !touch && row.count > 0 {
            // The centered cylinder reports a contact there: the broad phase adds the breaking threshold.
            band += 1;
        }
    }
    // 24 framed rows lie apart and have no contact; at 3 lifts the centered cylinder has one.
    assert_eq!((culled, band), (24, 3));
}

/// The compiled compound refreshes its shared manifold with the transform of the object, not that of the child
/// (cbtCompoundCollisionAlgorithm.cpp:257-270), so the point of the last step drifts and leaves: the framed cylinder
/// keeps one contact, where the centered one gathers two.
#[test]
fn framed_cylinder_keeps_one_contact_per_step() {
    let rows = rows();
    let most = |mode| {
        rows.iter()
            .filter(|r| r.part == 1 && r.mode == mode)
            .map(|r| r.count)
            .max()
            .unwrap()
    };
    assert_eq!((most(0), most(1)), (1, 2));
}

/// TestAabbAgainstAabb2 counts touching boxes as overlapping; an inverted box takes the same six comparisons.
#[test]
fn touching_boxes_overlap_inclusively() {
    let unit = Aabb {
        min: Vec3::ZERO,
        max: Vec3::new(1., 1., 1.),
    };
    let shifted = |d: Vec3| Aabb {
        min: unit.min + d,
        max: unit.max + d,
    };
    assert!(unit.overlaps_inclusive(shifted(Vec3::X)));
    assert!(shifted(-Vec3::Z).overlaps_inclusive(unit));
    assert!(!unit.overlaps_inclusive(shifted(Vec3::Y * (1. + 1e-12))));
    assert!(!unit.overlaps(shifted(Vec3::X)));
}
