//! Replay of the rigid HMMWV tire that falls 0.01 m onto a box patch in a ChSystemNSC with its default collision
//! system, ChCollisionSystemBullet. Generator: src/tests/rust/wheel-patch.sh, which describes the rows: 3 cases of
//! 100 steps of 1 ms, every contact of every step.
//!
//! The Rust bodies use the scalar contact mode (Bullet's convex-convex GJK with its persistent manifold), the Chrono
//! PSOR solver, the envelope 0.03 m, the margin 0.01 m and the Chrono material (friction 0.6, full recovery). The
//! replay sets the rotation of step 0 as the table gives it: it is not exactly a unit quaternion, and the collision
//! uses it as set, as ChCollisionModelBullet does.
//!
//! Tolerances, declared before the comparison:
//! - contact count: equal on all 300 steps, one contact in each step of the tilted drop and of the rolling drop;
//! - drop and tilted drop (cases 0 and 2), steps 0 to 45 (the free fall and the first loaded step): body state
//!   2e-15 and every contact point, normal component and distance 2e-15. The measured largest differences are
//!   1.7e-16 and 2.2e-16;
//! - rolling drop (case 1), steps 0 to 44 (its first loaded step): state 1.5e-14 (measured 1.6e-15) and distance 3e-4 m (measured 2.9e-5 m).
//!   The cylinder side lies flat on the patch: the integrated quaternion differs from C++ in its last bits, and that
//!   moves the single witness along the contact line by up to 3.6e-3 m.
//!
//! The force of the first loaded step differs (open, solver): in the tilted drop the C++ impulse of its single
//! contact is 2.05 times the Rust impulse, with friction and without, so the states part after step 45. See the README section on the Bullet collision path.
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
const EXACT: f64 = 2e-15;
const ROLLING_STATE: f64 = 1.5e-14;
const ROLLING_DISTANCE: f64 = 3e-4;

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
        friction: 0.6,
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
        }
    }
    out
}

#[test]
fn the_drops_match_the_bullet_contacts_until_the_first_load() {
    for case in [0, 2] {
        let r = replay(case, FIRST_LOAD);
        println!(
            "case {case}: state {:e}, points and normals {:e}, distance {:e}",
            r.state, r.geometry, r.distance
        );
        assert!(r.state < EXACT, "case {case}: state {:e}", r.state);
        assert!(r.geometry < EXACT, "case {case}: {:e}", r.geometry);
        assert!(r.distance < EXACT, "case {case}: {:e}", r.distance);
    }
}

#[test]
fn the_rolling_drop_keeps_one_witness_at_the_bullet_distance() {
    let r = replay(1, FIRST_LOAD - 1);
    println!(
        "case 1: state {:e}, distance {:e}, points {:e}",
        r.state, r.distance, r.geometry
    );
    assert!(r.state < ROLLING_STATE, "state {:e}", r.state);
    assert!(r.distance < ROLLING_DISTANCE, "distance {:e}", r.distance);
}

#[test]
fn every_step_has_the_bullet_contact_count() {
    for case in 0..3 {
        let r = replay(case, FIRST_LOAD);
        for (step, &(rust, cpp)) in r.counts.iter().enumerate() {
            assert_eq!(rust, cpp, "case {case} step {step}");
            if case != 0 {
                assert_eq!(rust, 1, "case {case} step {step}");
            }
        }
        // The flat drop grows the persistent manifold to three witnesses before the first load.
        if case == 0 {
            assert_eq!(r.counts[FIRST_LOAD], (3, 3));
        }
    }
}
