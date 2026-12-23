//! Replay of the rigid HMMWV tire that falls 0.01 m onto a box patch in a ChSystemNSC with its default collision
//! system, ChCollisionSystemBullet. Generator: src/tests/rust/wheel-patch.sh, which describes the rows: 4 cases of
//! 100 steps of 1 ms, every contact of every step with its reaction.
//!
//! The Rust bodies use the scalar contact mode (Bullet's convex-convex GJK with its persistent manifold), the Chrono
//! PSOR solver, the envelope 0.03 m and the margin 0.01 m. The material is the default ChContactMaterialNSC as
//! compiled: friction 0.6f and restitution 0.4f (ChContactMaterial.cpp:32; ChContactMaterialNSC keeps them), full
//! recovery, and a rebound threshold of zero. ChSystemNSC.h:51 documents 0.15 m/s, but no constructor of
//! ChContactContainerNSC sets min_bounce_speed (ChContactContainerNSC.h:149): the generator reads zero in each case,
//! and the compiled build bounces the second landing of the tilted drop at a rebound speed of 0.065 m/s. The replay sets the rotation of step 0 as the table
//! gives it: it is not exactly a unit quaternion, and the collision uses it as set, as ChCollisionModelBullet does.
//!
//! Each coupled step forms the rotation increment with sqrt, sin and cos (ChQuaternion::SetFromRotVec). sqrt is exact
//! on every machine; sin and cos come from the host libm natively (glibc on Linux, as for the C++ table) and from the
//! libm compiled into the module in Wasm, which gives the same bits on every machine and gave the glibc bits for every
//! input of this table. A libm whose cos(theta / 2) is one unit in the last place off parts the flat drop by 9e-3 m
//! and the rolling drop by 0.16 m, so no tolerance can cover it: the bounds below hold for glibc and for Wasm.
//!
//! Tolerances, declared before the comparison (ten times the measured largest differences):
//! - contact count: equal on all 400 steps, one contact in each step of the rolling and of the tilted drop;
//! - tilted drop (case 2), all 100 steps, through the bounce at step 45 and the second landing at step 83: state
//!   4.5e-15, contact points and normals 2.2e-15, distance 2.2e-15, force 3e-14 relative to the C++ force (or 1 N);
//! - spinning drop (case 3, the tilted drop with 50 rad/s about Z), all 100 steps: state 4.3e-12, points, normals
//!   and distance 2.2e-15, force 5.7e-12. The rim corner moves by 6 mm in each step, so this case fails when the
//!   collision uses the quaternion of another instant than the start of the step;
//! - flat drop (case 0), steps 0 to 45, the bounce on three witnesses included: state, points, normals and distance
//!   2.2e-15, force 1.8e-14; all 100 steps: state 1.2e-14, points, normals and distance 2.2e-15, force 1e-12. The three witnesses lie on the flat side of the cylinder, where the last bits of
//!   the quaternion move a witness along the contact line: the collision must use the product q_old * rel_q of the
//!   step as ChBody::IntStateIncrement stores it, without a normalization;
//! - rolling drop (case 1), steps 0 to 44 (its first loaded step): state 1.6e-14, points, normals and distance
//!   2.2e-15, force 1.9e-14; steps 0 to 89: state 4.5e-14, points, normals and distance 2.2e-15, force 7.3e-13. At
//!   step 90 the single witness on the flat side moves 1.3e-5 m from the C++ witness along the contact line. The C++
//!   moves it by 2e-5 m itself when the spin of step 46 changes by one unit in the last place.
use chrono_rs::{
    geometry::Cylinder,
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
};

const RADIUS: f64 = 0.467;
const HEIGHT: f64 = 0.254;
const MASS: f64 = 66.4;
const ROWS: &str = include_str!("wheel-patch.csv");
const STEPS: usize = 100;
const FIRST_LOAD: usize = 45;
const EXACT: f64 = 2.2e-15;

fn rows(part: f64, case: usize) -> Vec<Vec<f64>> {
    ROWS.lines()
        .map(|line| {
            line.split(',')
                .map(|s| s.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|row| row[0] == part && row[1] as usize == case)
        .collect()
}

fn scene(first: &[f64]) -> System {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_nsc(Some(Nsc {
        friction: f64::from(0.6f32),
        restitution: f64::from(0.4f32),
        bounce_threshold: 0.,
        recovery: 1.,
        ..Nsc::default()
    })));
    let mut patch = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(4., 4., 1.)).unwrap();
    patch.fixed = true;
    patch.collision_envelope = 0.03;
    patch.mesh_box_margin = 0.01;
    world.add_body(patch);
    let transverse = MASS * (3. * RADIUS * RADIUS + HEIGHT * HEIGHT) / 12.;
    let mut wheel = Body::new(MASS, Vec3::new(first[3], first[4], first[5])).unwrap();
    wheel.inertia = Vec3::new(transverse, MASS * RADIUS * RADIUS / 2., transverse);
    wheel.orientation = Quat::new(first[6], first[7], first[8], first[9]);
    wheel.velocity = Vec3::new(first[10], first[11], first[12]);
    wheel.angular_velocity = Vec3::new(first[13], first[14], first[15]);
    wheel.cylinder = Some(Cylinder::new(RADIUS, HEIGHT).unwrap());
    wheel.collision_envelope = 0.03;
    wheel.mesh_cylinder_margin = 0.01;
    world.add_body(wheel);
    world
}

fn largest(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).abs())
        .fold(0., f64::max)
}

// Per case: the largest state difference, point or normal difference and distance difference until the first
// loaded step, and the contact counts of Rust and C++ for each step.
struct Replay {
    state: f64,
    geometry: f64,
    distance: f64,
    force: f64,
    counts: Vec<(usize, usize)>,
}

fn replay(case: usize, last: usize) -> Replay {
    let states = rows(0., case);
    let contacts = rows(1., case);
    assert_eq!(states.len(), STEPS);
    let mut world = scene(&states[0]);
    let mut out = Replay {
        state: 0.,
        geometry: 0.,
        distance: 0.,
        force: 0.,
        counts: Vec::new(),
    };
    for (step, s) in states.iter().enumerate() {
        assert_eq!(s[2] as usize, step);
        let b = world.body(1).unwrap();
        let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
        let state = [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ];
        world.step(1e-3).unwrap();
        let reports = world.contact_reports();
        let cpp: Vec<_> = contacts.iter().filter(|c| c[2] as usize == step).collect();
        assert_eq!(s[16] as usize, cpp.len());
        out.counts.push((reports.len(), cpp.len()));
        if step > last {
            continue;
        }
        out.state = out.state.max(largest(&state, &s[3..16]));
        if reports.len() != cpp.len() {
            continue;
        }
        for (r, c) in reports.iter().zip(&cpp) {
            let h = r.hit.contact;
            let (point, normal) = if r.hit.a == 1 {
                (h.point_a, -h.normal)
            } else {
                (h.point_b, h.normal)
            };
            let rust = [point.x, point.y, point.z, normal.x, normal.y, normal.z];
            out.geometry = out
                .geometry
                .max(largest(&rust, &c[4..7]).max(largest(&rust[3..], &c[10..13])));
            out.distance = out.distance.max((h.depth - c[13]).abs());
            let force = if r.hit.a == 1 { -r.force } else { r.force };
            let scale = Vec3::new(c[14], c[15], c[16]).norm().max(1.);
            out.force = out
                .force
                .max(largest(&[force.x, force.y, force.z], &c[14..17]) / scale);
        }
    }
    out
}

// The largest differences of one case up to a step against the given limits:
// state, points and normals, distance and relative force.
fn check(case: usize, last: usize, limits: [f64; 4]) {
    let r = replay(case, last);
    let found = [r.state, r.geometry, r.distance, r.force];
    println!("case {case} to step {last}: {found:?}");
    for (name, (x, limit)) in ["state", "geometry", "distance", "force"]
        .into_iter()
        .zip(found.into_iter().zip(limits))
    {
        assert!(x < limit, "case {case} to step {last}: {name} {x:e}");
    }
}

#[test]
fn the_tilted_drop_matches_every_step_and_force() {
    check(2, STEPS - 1, [4.5e-15, EXACT, EXACT, 3e-14]);
}

#[test]
fn the_spinning_drop_collides_at_the_quaternion_of_the_start_of_each_step() {
    check(3, STEPS - 1, [4.3e-12, EXACT, EXACT, 5.7e-12]);
}

#[test]
fn the_flat_drop_matches_every_step_through_the_bounce_on_three_witnesses() {
    check(0, FIRST_LOAD, [EXACT, EXACT, EXACT, 1.8e-14]);
    check(0, STEPS - 1, [1.2e-14, EXACT, EXACT, 1e-12]);
}

#[test]
fn the_rolling_drop_matches_until_its_witness_moves_along_the_contact_line() {
    check(1, FIRST_LOAD - 1, [1.6e-14, EXACT, EXACT, 1.9e-14]);
    check(1, 89, [4.5e-14, EXACT, EXACT, 7.3e-13]);
}

#[test]
fn every_step_has_the_bullet_contact_count() {
    for case in 0..4 {
        let r = replay(case, FIRST_LOAD);
        for (step, &(rust, cpp)) in r.counts.iter().enumerate() {
            assert_eq!(rust, cpp, "case {case} step {step}");
            if case == 1 || case == 2 {
                assert_eq!(rust, 1, "case {case} step {step}");
            }
        }
        // The flat drop grows the persistent manifold to three witnesses before the first load.
        if case == 0 {
            assert_eq!(r.counts[FIRST_LOAD], (3, 3));
        }
    }
}
