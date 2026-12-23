//! Replay of the C++ drop of a cylinder tire onto a box floor (ChSystemNSC with Bullet, default envelope, margin,
//! solver and material). Generator: src/tests/rust/cylinder-drop.sh, which describes the rows. The cylinder lies on its
//! side with its axis tilted about X by 0.02, 0.1 and 0.3 rad. In C++ the first two stay upright and roll slowly, and the
//! third topples onto an end face and tumbles.
//!
//! The Rust bodies use the scalar contact mode, the Chrono PSOR solver, the envelope 0.03 m, the margin 0.01 m and the
//! default ChContactMaterialNSC as compiled: friction 0.6f, restitution 0.4f, full recovery and no rebound threshold
//! (wheel_patch.rs gives the reasons), with the rotation of step 0 as the table gives it. The default contact mode, with
//! friction 0.6, no restitution and the rotation built in Rust, has
//! one analytic contact at the lowest point of the rim. It replays the same drops with the envelope 0.03 m and with no
//! envelope.
//!
//! The scalar steps form the rotation increment with sqrt, sin and cos: the bound of the scalar mode holds for the glibc
//! libm of the C++ table and for the libm of the Wasm module (wheel_patch.rs gives the measurements).
//!
//! Tolerances, declared before the comparison:
//! - position and rotation until step 1000 in the scalar mode: 3.7e-14 (m and quaternion component), ten times the
//!   measured 3.7e-15, through the topple of case 2;
//! - position in the default contact mode until step 500: 2.5e-2 m. The measured largest differences are 4.2e-3, 5.2e-3
//!   and 1.8e-2;
//! - position in that mode with the envelope against no envelope until step 1000: 3e-3 m. The measured largest differences
//!   are 1.5e-3, 1.7e-4 and 1.1e-4;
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
const SCALAR: f64 = 3.7e-14;

fn scene(case: usize, mode: MeshContactMode, solver: Solver, envelope: f64, margin: f64) -> System {
    let tilt = TILTS[case];
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.mesh_contact_mode = mode;
    world.joint_solver = solver;
    // The scalar (Bullet) scenes take the compiled material; the analytic scenes keep their earlier one.
    let bullet = mode == MeshContactMode::Scalar;
    assert!(world.set_nsc(Some(if bullet {
        Nsc {
            friction: f64::from(0.6f32),
            restitution: f64::from(0.4f32),
            bounce_threshold: 0.,
            recovery: 1.,
            ..Nsc::default()
        }
    } else {
        Nsc {
            friction: 0.6,
            restitution: 0.,
            bounce_threshold: 0.15,
            ..Nsc::default()
        }
    })));
    let mut floor = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(20., 20., 1.)).unwrap();
    floor.fixed = true;
    floor.collision_envelope = envelope;
    floor.mesh_box_margin = margin;
    world.add_body(floor);
    let transverse = MASS * (3. * RADIUS * RADIUS + HEIGHT * HEIGHT) / 12.;
    // The scalar scenes take the position of step 0 from the table, which spares a call of the host sin.
    let first = &rows(case)[0];
    let height = if bullet {
        first[4]
    } else {
        RADIUS + 0.5 * HEIGHT * tilt.sin() + 0.01
    };
    let mut wheel = Body::new(MASS, Vec3::new(0., 0., height)).unwrap();
    wheel.inertia = Vec3::new(transverse, MASS * RADIUS * RADIUS / 2., transverse);
    // The rotation of step 0 as the table gives it: the collision uses it as set.
    wheel.orientation = if bullet {
        Quat::new(first[5], first[6], first[7], first[8])
    } else {
        Quat::from_axis_angle(Vec3::X, tilt)
            * Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2)
    };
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
                dp < SCALAR && dq < SCALAR,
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

fn analytic(case: usize, envelope: f64) -> System {
    scene(
        case,
        MeshContactMode::Auto,
        Solver::ChronoPsor,
        envelope,
        0.,
    )
}

// The contact points lie on the cylinder, not on a cylinder that the envelope makes 0.06 m longer. The longer lever arm
// of such points kept the cylinder of 0.3 rad on its side.
#[test]
fn analytic_mode_with_envelope_topples_the_tilted_cylinder_like_cpp() {
    for (case, vertical) in [(0, false), (1, false), (2, true)] {
        let [rust, cpp] = outcome(case, analytic(case, 0.03));
        for (name, z) in [("Rust", rust), ("C++", cpp)] {
            assert_eq!(z > 0.99, vertical, "case {case} {name}: |axis z| = {z}");
            assert!(vertical || z < 0.1, "case {case} {name}: |axis z| = {z}");
        }
    }
}

#[test]
fn the_envelope_does_not_change_the_analytic_motion() {
    for case in 0..3 {
        let mut free = Vec::new();
        follow(case, analytic(case, 0.), 1000, |_, body, _| {
            free.push(body.position);
        });
        let (mut to_cpp, mut to_free) = (0f64, 0f64);
        let mut positions = free.iter();
        follow(case, analytic(case, 0.03), 1000, |step, body, row| {
            let cpp = Vec3::new(row[2], row[3], row[4]);
            if step <= 500 {
                to_cpp = to_cpp.max((body.position - cpp).norm());
            }
            to_free = to_free.max((body.position - *positions.next().unwrap()).norm());
        });
        println!("case {case}: {to_cpp:e} from C++, {to_free:e} from no envelope");
        assert!(
            to_cpp < 2.5e-2 && to_free < 3e-3,
            "case {case}: {to_cpp:e} {to_free:e}"
        );
    }
}
