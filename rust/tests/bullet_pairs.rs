//! Replay of the C++ Bullet contacts of every pair of the primitive shapes sphere, box, capsule and cylinder
//! (ChSystemNSC with ChCollisionSystemBullet and its default envelope 0.03 m and safe margin 0.01 m).
//! Generator: src/tests/rust/bullet-pairs.sh, which describes the rows: 1,280 static poses (resting, edge, corner and
//! side poses, over the middle and over the edge of the fixed body, penetrating, inside the margin, inside the
//! envelope and separated), a trajectory of 20 steps per pair and insertion order, during which the persistent
//! manifold keeps its points, and 28 poses of a tilted thin cylinder near the reporting distance.
//!
//! The Rust bodies keep the defaults of [Body::new], [Body::cuboid], [Body::capsule] and [Body::cylinder], which are
//! the C++ defaults, in the scalar contact mode with the Chrono PSOR solver: the Bullet path of `physics::System`.
//! Each row carries the pose of the moving body, and the replay sets that pose exactly.
//!
//! Tolerance, declared before the comparison: 2.2e-15 on every coordinate, normal component and distance, with the
//! same contact count in every pose and step. The scalar path repeats the single-precision steps of Bullet, so the
//! points are the same floats widened to double.
use chrono_rs::{
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
};
use std::f64::consts::FRAC_1_SQRT_2;

const ROWS: &str = include_str!("bullet-pairs.csv");
const TOLERANCE: f64 = 2.2e-15;
const COLUMNS: usize = 23;
// pi/2 about Y, as the glibc cosine and sine of the C++ generator give it: the sine of the rounded pi/4 is
// one unit in the last place below the cosine.
const FIXED_CAPSULE: Quat = Quat::new(
    FRAC_1_SQRT_2,
    0.,
    f64::from_bits(FRAC_1_SQRT_2.to_bits() - 1),
    0.,
);

fn shape(kind: usize, moving: bool) -> Body {
    let mut body = match (kind, moving) {
        (0, _) => {
            let mut b = Body::new(10., Vec3::ZERO).unwrap();
            b.radius = if moving { 0.25 } else { 0.5 };
            b
        }
        (1, true) => Body::cuboid(10., Vec3::ZERO, Vec3::new(0.5, 0.375, 0.25)).unwrap(),
        (1, false) => Body::cuboid(10., Vec3::ZERO, Vec3::new(2., 2., 0.5)).unwrap(),
        (2, true) => Body::capsule(10., Vec3::ZERO, 0.125, 0.375).unwrap(),
        (2, false) => Body::capsule(10., Vec3::ZERO, 0.25, 1.).unwrap(),
        (_, true) => Body::cylinder(10., Vec3::ZERO, 0.25, 0.25).unwrap(),
        (_, false) => Body::cylinder(10., Vec3::ZERO, 0.5, 0.5).unwrap(),
    };
    body.inertia = Vec3::new(1., 1., 1.);
    if !moving {
        body.fixed = true;
        if kind == 2 {
            body.orientation = FIXED_CAPSULE;
        }
    }
    body
}

/// The scene of one pair and insertion order, and the ID of the moving body.
fn scene(pair: usize, order: usize) -> (System, usize) {
    place(shape(pair / 4, true), shape(pair % 4, false), order)
}

/// A tilted thin cylinder over a thin plate (pair 0) or the box of part 0 (pair 1), as part 2.
fn thin_scene(pair: usize, order: usize) -> (System, usize) {
    let mut plate = Body::cuboid(10., Vec3::ZERO, Vec3::new(2., 2., [0.05, 0.5][pair])).unwrap();
    plate.fixed = true;
    let cylinder = Body::cylinder(10., Vec3::ZERO, 0.2, 0.05).unwrap();
    place(cylinder, plate, order)
}

fn place(mut moving: Body, mut still: Body, order: usize) -> (System, usize) {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_nsc(Some(Nsc::default())));
    moving.inertia = Vec3::new(1., 1., 1.);
    still.inertia = Vec3::new(1., 1., 1.);
    let id = if order == 0 {
        world.add_body(still);
        world.add_body(moving)
    } else {
        let id = world.add_body(moving);
        world.add_body(still);
        id
    };
    (world, id)
}

// A contact as (moving point, fixed point, fixed-to-moving normal, distance).
type Point = [f64; 10];

struct Group {
    key: [usize; 4],
    position: Vec3,
    rotation: Quat,
    points: Vec<Point>,
}

fn groups() -> Vec<Group> {
    let mut out: Vec<Group> = Vec::new();
    for line in ROWS.lines() {
        let f: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(f.len(), COLUMNS);
        let key = [f[0], f[1], f[2], f[3]].map(|x| x as usize);
        if out.last().is_none_or(|g| g.key != key) {
            out.push(Group {
                key,
                position: Vec3::new(f[4], f[5], f[6]),
                rotation: Quat::new(f[7], f[8], f[9], f[10]),
                points: Vec::new(),
            });
        }
        if f[11] > 0. {
            out.last_mut()
                .unwrap()
                .points
                .push(f[13..23].try_into().unwrap());
        }
    }
    out
}

// Contacts at the pose, followed by one step that keeps the manifold for the next pose.
fn contacts(world: &mut System, id: usize, group: &Group) -> Vec<Point> {
    let body = world.body_mut(id).unwrap();
    body.orientation = group.rotation;
    body.position = group.position;
    body.velocity = Vec3::ZERO;
    body.angular_velocity = Vec3::ZERO;
    let found = world
        .contacts()
        .unwrap()
        .iter()
        .map(|hit| {
            let c = hit.contact;
            let (moving, fixed, normal) = if hit.a == id {
                (c.point_a, c.point_b, -c.normal)
            } else {
                (c.point_b, c.point_a, c.normal)
            };
            [
                moving.x, moving.y, moving.z, fixed.x, fixed.y, fixed.z, normal.x, normal.y,
                normal.z, c.depth,
            ]
        })
        .collect();
    world.step(1e-6).unwrap();
    found
}

// Each C++ point against the nearest unused Rust point.
fn largest_difference(rust: &[Point], cpp: &[Point]) -> f64 {
    assert_eq!(rust.len(), cpp.len());
    let mut unused: Vec<&Point> = rust.iter().collect();
    let mut worst = 0f64;
    for b in cpp {
        let distance = |a: &Point| {
            a.iter()
                .zip(b)
                .map(|(x, y)| (x - y).abs())
                .fold(0., f64::max)
        };
        let best = (0..unused.len())
            .min_by(|&i, &j| distance(unused[i]).total_cmp(&distance(unused[j])))
            .unwrap();
        worst = worst.max(distance(unused.swap_remove(best)));
    }
    worst
}

#[test]
fn static_poses_of_every_pair_give_the_bullet_points() {
    let all = groups();
    let poses: Vec<_> = all.iter().filter(|g| g.key[0] == 0).collect();
    assert_eq!(poses.len(), 16 * 2 * 40);
    let mut worst = 0f64;
    let mut touching = 0;
    for g in poses {
        let [_, pair, order, case] = g.key;
        let (mut world, id) = scene(pair, order);
        let rust = contacts(&mut world, id, g);
        assert_eq!(
            rust.len(),
            g.points.len(),
            "pair {pair} order {order} case {case}"
        );
        let diff = largest_difference(&rust, &g.points);
        assert!(
            diff < TOLERANCE,
            "pair {pair} order {order} case {case}: {diff}"
        );
        worst = worst.max(diff);
        touching += usize::from(!rust.is_empty());
    }
    assert!(touching > 800, "{touching}");
    eprintln!("static poses: {touching} with contacts, largest difference {worst:e}");
}

#[test]
fn trajectories_keep_the_bullet_manifold_of_every_pair() {
    let all = groups();
    let mut worst = 0f64;
    let mut steps = 0;
    for pair in 0..16 {
        for order in 0..2 {
            let (mut world, id) = scene(pair, order);
            let path: Vec<_> = all
                .iter()
                .filter(|g| g.key[..3] == [1, pair, order])
                .collect();
            assert_eq!(path.len(), 20);
            for g in path {
                let rust = contacts(&mut world, id, g);
                let step = g.key[3];
                assert_eq!(
                    rust.len(),
                    g.points.len(),
                    "pair {pair} order {order} step {step}"
                );
                let diff = largest_difference(&rust, &g.points);
                assert!(
                    diff < TOLERANCE,
                    "pair {pair} order {order} step {step}: {diff}"
                );
                worst = worst.max(diff);
                steps += 1;
            }
        }
    }
    eprintln!("trajectories: {steps} steps, largest difference {worst:e}");
}

/// Bullet rounds the thin cylinder and plate by the whole margin of 0.01 m but reports only
/// distances below the sum of their clamped margins, 0.005 m each: the third lift (0.0117 m
/// beyond the envelopes) is retained in the manifold and not reported over the plate, and is
/// reported over the thick box, whose margin is not clamped.
#[test]
fn thin_shapes_report_within_their_clamped_margins() {
    let all = groups();
    let poses: Vec<_> = all.iter().filter(|g| g.key[0] == 2).collect();
    assert_eq!(poses.len(), 2 * 2 * 7);
    let mut worst = 0f64;
    for g in poses {
        let [_, pair, order, case] = g.key;
        let (mut world, id) = thin_scene(pair, order);
        let rust = contacts(&mut world, id, g);
        assert_eq!(
            rust.len(),
            g.points.len(),
            "pair {pair} order {order} case {case}"
        );
        assert_eq!(
            rust.len(),
            usize::from(case < [2, 3][pair]),
            "pair {pair} case {case}"
        );
        let diff = largest_difference(&rust, &g.points);
        assert!(
            diff < TOLERANCE,
            "pair {pair} order {order} case {case}: {diff}"
        );
        worst = worst.max(diff);
    }
    eprintln!("thin shapes: largest difference {worst:e}");
}

/// The moving sphere rolls without slip over the fixed sphere in steps of growing angle. Bullet
/// clears the sphere-sphere manifold in every pass (CLEAR_MANIFOLD of
/// cbtSphereSphereCollisionAlgorithm.cpp), so a pose reports one point, where a kept manifold would
/// also keep the old point of the rolling sphere, which stays near its contact.
#[test]
fn rolling_spheres_report_one_point_per_pass() {
    let all = groups();
    let mut worst = 0f64;
    for order in 0..2 {
        let (mut world, id) = scene(0, order);
        let path: Vec<_> = all.iter().filter(|g| g.key[..3] == [3, 0, order]).collect();
        assert_eq!(path.len(), 8);
        for g in path {
            let rust = contacts(&mut world, id, g);
            let step = g.key[3];
            assert_eq!(g.points.len(), 1, "order {order} step {step}");
            assert_eq!(rust.len(), 1, "order {order} step {step}");
            let diff = largest_difference(&rust, &g.points);
            assert!(diff < TOLERANCE, "order {order} step {step}: {diff}");
            worst = worst.max(diff);
        }
    }
    eprintln!("rolling spheres: largest difference {worst:e}");
}

/// A plate 0.01 m thick, under twice the safe margin: ChCollisionModelBullet gives its cbtBoxShape a
/// negative core half-height (0.005 - 0.01, ChCollisionModelBullet.cpp:136-139), against the
/// header, which says that a margin too high for a thin shape "may be clamped". The signed core
/// plus the whole margin still puts the support point of the face at half the side plus the
/// envelope, so Bullet reports the distances of a plate with its top at 0.005 m. [Body::cuboid]
/// clamps the rounding instead (a tenth of the side), the documented behaviour: the count equals the
/// compiled rows and the distance and the face height are exact in both, while the normal tilts by
/// up to 2.9e-7 against the compiled one and the point of a flat face lies elsewhere on that face
/// (up to 6.3e-4 m along X and Y for the cylinder). The negative core of the compiled class is not
/// ported.
#[test]
fn plates_thinner_than_twice_the_margin_keep_their_faces() {
    let all = groups();
    let poses: Vec<_> = all.iter().filter(|g| g.key[0] == 4).collect();
    assert_eq!(poses.len(), 4 * 2 * 6);
    let lifts = [-0.002, 0.002, 0.01, 0.02, 0.035, 0.05];
    const FACE: f64 = 1e-7;
    let mut worst = 0f64;
    for g in poses {
        let [_, moving, order, case] = g.key;
        let mut plate = Body::cuboid(10., Vec3::ZERO, Vec3::new(2., 2., 0.01)).unwrap();
        plate.fixed = true;
        assert_eq!(plate.mesh_box_margin, 0.001);
        let (mut world, id) = place(shape(moving, true), plate, order);
        let rust = contacts(&mut world, id, g);
        let what = format!("shape {moving} order {order} case {case}");
        assert_eq!(rust.len(), g.points.len(), "{what}");
        assert_eq!(rust.len(), [1, 4, 1, 1][moving], "{what}");
        for (r, c) in rust.iter().zip(&g.points) {
            // The plate face is at 0.005 m: the distance is the lift, and the fixed point lies on the face, to
            // FACE, three units of the last place of a single-precision coordinate near 0.3 m.
            for (value, exact) in [
                (r[9], lifts[case]),
                (r[5], 0.005),
                (c[9], lifts[case]),
                (c[5], 0.005),
            ] {
                assert!((value - exact).abs() < FACE, "{what}: {value}");
            }
            worst = worst.max((r[9] - c[9]).abs());
        }
    }
    eprintln!("thin plate: largest distance difference {worst:e}");
}
