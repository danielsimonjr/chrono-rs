//! Replay of the C++ drop of a cylinder tire onto a box floor (ChSystemNSC with Bullet, default envelope, margin,
//! solver and material). Generator: src/tests/rust/cylinder-drop.sh, which describes the rows. The cylinder lies on its
//! side with its axis tilted about X by 0.02, 0.1 and 0.3 rad. In C++ the first two stay upright and roll slowly, and the
//! third topples onto an end face and tumbles.
//!
//! The Rust bodies use the scalar contact mode, the Chrono PSOR solver, the envelope 0.03 m and the margin 0.01 m.
//!
//! Tolerances, declared before the comparison:
//! - position and rotation until step 1000: 1e-2 (m and quaternion component). The measured largest differences of
//!   the three cases are 5.6e-3, 2.4e-3 and 5.1e-3. The motion is chaotic after the topple of case 2, so no later
//!   step is compared in value;
//! - outcome at step 1500: the axis of the cylinder is vertical (|z| > 0.99) in case 2 and horizontal (|z| < 0.1) in
//!   cases 0 and 1, for C++ and Rust alike.
use chrono_rs::{
    geometry::Cylinder,
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
};

const RADIUS: f64 = 0.467;
const HEIGHT: f64 = 0.254;
const MASS: f64 = 66.4;
const TILTS: [f64; 3] = [0.02, 0.1, 0.3];
const ROWS: &str = include_str!("cylinder-drop.csv");

fn scene(case: usize, mode: MeshContactMode, solver: Solver, envelope: f64, margin: f64) -> System {
    let tilt = TILTS[case];
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.mesh_contact_mode = mode;
    world.joint_solver = solver;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.6,
        restitution: 0.,
        bounce_threshold: 0.15,
        ..Nsc::default()
    })));
    let mut floor = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(20., 20., 1.)).unwrap();
    floor.fixed = true;
    floor.collision_envelope = envelope;
    floor.mesh_box_margin = margin;
    world.add_body(floor);
    let transverse = MASS * (3. * RADIUS * RADIUS + HEIGHT * HEIGHT) / 12.;
    let height = RADIUS + 0.5 * HEIGHT * tilt.sin() + 0.01;
    let mut wheel = Body::new(MASS, Vec3::new(0., 0., height)).unwrap();
    wheel.inertia = Vec3::new(transverse, MASS * RADIUS * RADIUS / 2., transverse);
    wheel.orientation = Quat::from_axis_angle(Vec3::X, tilt)
        * Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
    wheel.cylinder = Some(Cylinder::new(RADIUS, HEIGHT).unwrap());
    wheel.collision_envelope = envelope;
    wheel.mesh_cylinder_margin = margin;
    world.add_body(wheel);
    world
}

fn rows(case: usize) -> Vec<Vec<f64>> {
    ROWS.lines()
        .map(|line| {
            line.split(',')
                .map(|s| s.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|row| row.len() == 12 && row[0] as usize == case)
        .collect()
}

// z component of the cylinder axis for the quaternion (w, x, y, z)
fn axis_z(q: [f64; 4]) -> f64 {
    2. * (q[0] * q[0] + q[3] * q[3]) - 1.
}

// Advance to each recorded step and call `check` with the Rust body and the C++ row.
fn follow(
    case: usize,
    mut world: System,
    until: usize,
    mut check: impl FnMut(usize, &Body, &[f64]),
) {
    for row in rows(case) {
        let step = row[1] as usize;
        if step > until {
            break;
        }
        while (world.time() * 1000.).round() as usize != step {
            world.step(1e-3).unwrap();
        }
        check(step, world.body(1).unwrap(), &row);
    }
}

fn scalar(case: usize) -> System {
    scene(
        case,
        MeshContactMode::Scalar,
        Solver::ChronoPsor,
        0.03,
        0.01,
    )
}

#[test]
fn scalar_mode_follows_the_cpp_drop_until_step_1000() {
    for case in 0..3 {
        let mut worst = 0f64;
        follow(case, scalar(case), 1000, |step, body, row| {
            let q = body.orientation;
            let dp = (body.position - Vec3::new(row[2], row[3], row[4])).norm();
            let dq = [q.w - row[5], q.x - row[6], q.y - row[7], q.z - row[8]]
                .iter()
                .fold(0f64, |m, x| m.max(x.abs()));
            assert!(
                dp < 1e-2 && dq < 1e-2,
                "case {case} step {step}: {dp:e} {dq:e}"
            );
            worst = worst.max(dp).max(dq);
        });
        println!("case {case}: largest difference until step 1000 {worst:e}");
    }
}

fn outcome(case: usize, world: System) -> [f64; 2] {
    let mut found = [0.; 2];
    follow(case, world, 1500, |step, body, row| {
        if step == 1500 {
            let q = body.orientation;
            found = [
                axis_z([q.w, q.x, q.y, q.z]).abs(),
                axis_z([row[5], row[6], row[7], row[8]]).abs(),
            ];
        }
    });
    found
}

#[test]
fn scalar_mode_topples_the_tilted_cylinder_like_cpp() {
    for (case, vertical) in [(0, false), (1, false), (2, true)] {
        let [rust, cpp] = outcome(case, scalar(case));
        for (name, z) in [("Rust", rust), ("C++", cpp)] {
            assert_eq!(z > 0.99, vertical, "case {case} {name}: |axis z| = {z}");
            assert!(vertical || z < 0.1, "case {case} {name}: |axis z| = {z}");
        }
    }
}

// Open: with the default contact mode, an envelope and the Chrono PSOR solver the 0.3 rad cylinder does not topple.
// The analytic manifold widens the cylinder by the envelope: the rim witnesses lie at y = +-0.157 m, 0.03 m beyond the
// end faces, where Bullet reports +-0.117 m. At step 1000 the Rust body is 0.61 m from the C++ body.
#[test]
#[ignore = "the analytic contact mode with an envelope does not topple the 0.3 rad cylinder"]
fn analytic_mode_with_envelope_topples_the_tilted_cylinder_like_cpp() {
    let world = scene(2, MeshContactMode::Auto, Solver::ChronoPsor, 0.03, 0.);
    let [rust, cpp] = outcome(2, world);
    assert!(
        rust > 0.99 && cpp > 0.99,
        "|axis z| = {rust} (Rust) and {cpp} (C++)"
    );
}
