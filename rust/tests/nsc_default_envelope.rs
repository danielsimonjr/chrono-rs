//! ChSystemNSC with default contact materials and the suggested envelope (0.03 m) and margin
//! (0.01 m) of ChSystemNSC.cpp:41-42, over 100 steps of each scene.
//! Reference: src/tests/rust/nsc-default-envelope.sh, which writes rust/tests/nsc-default-envelope.csv.
//! Columns: mode, scene, step, body, contacts, position, rotation (w, x, y, z), velocity and
//! angular velocity in world axes. Mode 0 uses the compiled ChSolverPSOR defaults (50 sweeps,
//! tolerance 0), mode 1 runs PSOR to convergence (20,000 sweeps, tolerance 1e-14).
use chrono_rs::{
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const STEPS: usize = 100;
const TABLE: &str = include_str!("nsc-default-envelope.csv");

/// A sphere with every collision setting left at its default.
fn sphere(mass: f64, inertia: f64, position: Vec3, velocity: Vec3) -> Body {
    let mut body = Body::new(mass, position).unwrap();
    body.radius = 0.5;
    body.inertia = Vec3::new(inertia, inertia, inertia);
    body.velocity = velocity;
    body
}

/// The scene of one table block: default contact mode, material, envelope and margin.
fn scene(scene: usize, psor: ChronoPsor, edit: fn(&mut Body)) -> System {
    let gravity = if scene == 2 {
        Vec3::new(2., 0., -8.)
    } else {
        Vec3::new(0., 0., -9.81)
    };
    // The default contact mode is the Bullet path.
    let mut world = System::new(gravity);
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(psor));
    assert!(world.set_nsc(Some(Nsc::default())));
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(8., 8., 1.)).unwrap();
    floor.fixed = true;
    edit(&mut floor);
    world.add_body(floor);
    match scene {
        0 => {
            let z = [
                0.5 - 1. / 64.,
                1.5 - 1. / 64. - 1. / 512.,
                2.5 - 1. / 64. - 1. / 512. - 1. / 2048.,
            ];
            for zi in z {
                let mut body = sphere(1., 0.1, Vec3::new(0., 0., zi), Vec3::ZERO);
                edit(&mut body);
                world.add_body(body);
            }
        }
        1 => {
            let mut body = sphere(
                2.,
                0.2,
                Vec3::new(0., 0., 0.5 - 1. / 1024.),
                Vec3::new(2., 0., 0.),
            );
            edit(&mut body);
            world.add_body(body);
        }
        _ => {
            let mut body = sphere(
                1.,
                0.1,
                Vec3::new(0., 0., 0.5 + 1. / 256.),
                Vec3::new(0.5, 0., -2.),
            );
            edit(&mut body);
            world.add_body(body);
        }
    }
    world
}

fn rows(mode: usize, scene: usize) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|line| {
            line.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == mode as f64 && r[1] == scene as f64)
        .collect()
}

fn converged() -> ChronoPsor {
    ChronoPsor {
        max_iterations: 20_000,
        tolerance: 1e-14,
        ..ChronoPsor::default()
    }
}

/// Largest deviation of position, rotation and velocities per step over all bodies.
fn replay(mode: usize, scene_id: usize, edit: fn(&mut Body)) -> Vec<f64> {
    let psor = if mode == 0 {
        ChronoPsor::default()
    } else {
        converged()
    };
    let mut world = scene(scene_id, psor, edit);
    let table = rows(mode, scene_id);
    let bodies = if scene_id == 0 { 3 } else { 1 };
    assert_eq!(table.len(), STEPS * bodies);
    let mut errors = Vec::with_capacity(STEPS);
    for step in 0..STEPS {
        world.step(DT).unwrap();
        let mut worst = 0f64;
        for i in 0..bodies {
            let row = &table[step * bodies + i];
            assert_eq!((row[2], row[3]), (step as f64, i as f64));
            let b = world.body(i + 1).unwrap();
            // q and -q are one rotation: compare with the sign of the reference.
            let mut q: Quat = b.orientation;
            if q.w * row[8] + q.x * row[9] + q.y * row[10] + q.z * row[11] < 0. {
                q = Quat::new(-q.w, -q.x, -q.y, -q.z);
            }
            let actual = [
                b.position.x,
                b.position.y,
                b.position.z,
                q.w,
                q.x,
                q.y,
                q.z,
                b.velocity.x,
                b.velocity.y,
                b.velocity.z,
                b.angular_velocity.x,
                b.angular_velocity.y,
                b.angular_velocity.z,
            ];
            for (a, e) in actual.iter().zip(&row[5..]) {
                worst = worst.max((a - e).abs());
            }
        }
        errors.push(worst);
    }
    errors
}

fn keep(_: &mut Body) {}

fn largest(errors: &[f64]) -> f64 {
    errors.iter().copied().fold(0., f64::max)
}

/// Every block of the table over its 100 steps, at ten times the 1.33e-14 measured (tilt scene,
/// compiled ChSolverPSOR defaults): the envelope and the margin rounding of the floor box match
/// the C++ through impacts, rolling and the resting stack. The analytic mode
/// (`MeshContactMode::Auto`, the default before the Bullet path) parts from the stack by 3.4e-4.
#[test]
fn default_envelope_and_margin_replay_100_steps() {
    const TOLERANCE: f64 = 1.4e-13;
    for mode in 0..2 {
        for scene_id in 0..3 {
            let error = largest(&replay(mode, scene_id, keep));
            assert!(
                error < TOLERANCE,
                "mode {mode}, scene {scene_id}: {error:e}"
            );
        }
    }
}

/// The set-up is what the replay checks: without the envelope every block parts from the
/// table by 6.1e-7 or more in its first step and by 0.25 or more within 100 steps, and a
/// floor box without its 0.01 m rounding parts by 3.6e-5 or more.
#[test]
fn replay_departs_without_the_envelope_or_the_box_rounding() {
    for mode in 0..2 {
        for scene_id in 0..3 {
            let sharp = replay(mode, scene_id, |b| b.collision_envelope = 0.);
            assert!(
                sharp[0] > 5e-7 && largest(&sharp) > 0.25,
                "mode {mode}, scene {scene_id}"
            );
            let square = replay(mode, scene_id, |b| b.mesh_box_margin = 0.);
            assert!(largest(&square) > 3e-5, "mode {mode}, scene {scene_id}");
        }
    }
}
