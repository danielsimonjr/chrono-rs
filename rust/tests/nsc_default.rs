//! ChSystemNSC with default contact materials and the default recovery rule.
//! Reference: src/tests/rust/nsc-default.sh, which writes rust/tests/nsc-default.csv.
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
const TABLE: &str = include_str!("nsc-default.csv");

fn sphere(mass: f64, inertia: f64, position: Vec3, velocity: Vec3) -> Body {
    let mut body = Body::new(mass, position).unwrap();
    body.radius = 0.5;
    // nsc-default.sh sets the suggested envelope and margin to zero.
    body.collision_envelope = 0.;
    body.inertia = Vec3::new(inertia, inertia, inertia);
    body.velocity = velocity;
    body
}

/// The scene of one table block, with every contact setting left at its default.
fn scene(scene: usize, solver: Solver, psor: ChronoPsor) -> (System, usize) {
    let gravity = if scene == 2 {
        Vec3::new(2., 0., -8.)
    } else {
        Vec3::new(0., 0., -9.81)
    };
    let mut world = System::new(gravity);
    // This test checks the analytic contact path, not the Bullet default.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.joint_solver = solver;
    assert!(world.set_chrono_psor_settings(psor));
    assert!(world.set_nsc(Some(Nsc::default())));
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(8., 8., 1.)).unwrap();
    floor.fixed = true;
    (floor.collision_envelope, floor.mesh_box_margin) = (0., 0.);
    world.add_body(floor);
    let mut steps = 48;
    match scene {
        0 => {
            let z = [
                0.5 - 1. / 64.,
                1.5 - 1. / 64. - 1. / 512.,
                2.5 - 1. / 64. - 1. / 512. - 1. / 2048.,
            ];
            for zi in z {
                world.add_body(sphere(1., 0.1, Vec3::new(0., 0., zi), Vec3::ZERO));
            }
        }
        1 => {
            world.add_body(sphere(
                2.,
                0.2,
                Vec3::new(0., 0., 0.5 - 1. / 1024.),
                Vec3::new(2., 0., 0.),
            ));
            steps = 64;
        }
        _ => {
            world.add_body(sphere(
                1.,
                0.1,
                Vec3::new(0., 0., 0.5 + 1. / 256.),
                Vec3::new(0.5, 0., -2.),
            ));
            steps = 32;
        }
    }
    (world, steps)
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

/// Largest deviation of position, rotation and velocities over the first `steps` steps.
/// Contact counts are not compared: Bullet keeps persistent manifold points, so ChSystemNSC
/// reports up to six contacts for the three pairs of the stack.
fn replay(mode: usize, scene_id: usize, solver: Solver, psor: ChronoPsor, steps: usize) -> f64 {
    let (mut world, total) = scene(scene_id, solver, psor);
    let table = rows(mode, scene_id);
    let bodies = if scene_id == 0 { 3 } else { 1 };
    assert_eq!(table.len(), total * bodies);
    let mut worst = 0f64;
    for step in 0..steps {
        world.step(DT).unwrap();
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
    }
    worst
}

fn converged() -> ChronoPsor {
    ChronoPsor {
        max_iterations: 20_000,
        tolerance: 1e-14,
        ..ChronoPsor::default()
    }
}

// Steps compared at 1e-11 in each scene. The C++ table is unchanged when an initial position
// changes by one unit in the last place, so the windows do not end at a sensitivity of the C++.
// At stack step 19 the single-precision Bullet depth is 9.6e-9 m from the exact depth (1.2e-6 m/s).
// At slide steps 13 (converged) and 15 (50 sweeps), and at tilt step 27, Bullet with zero margin
// and zero envelope reports no contact for a sphere that overlaps the floor by 1.1 to 3.3 mm.
// The impact of the tilt scene (step 1) differs by 3.65e-7.
const STACK: usize = 19;
const SLIDE: [usize; 2] = [15, 13];
const TILT: usize = 1;

#[test]
fn default_material_matches_the_composite_of_two_default_chrono_surfaces() {
    let nsc = Nsc::default();
    assert_eq!(
        (nsc.friction, nsc.restitution),
        (f64::from(0.6f32), f64::from(0.4f32))
    );
    assert_eq!(
        (nsc.bounce_threshold, nsc.recovery, nsc.max_recovery_speed),
        (0.15, 1., 0.6)
    );
}

/// The compiled ChSystemNSC: ChSolverPSOR with its defaults, here ChronoPsor with its defaults.
/// Both run the same 50 sweeps in the same order, so only rounding separates them.
#[test]
fn compiled_psor_defaults_replay() {
    const TOLERANCE: f64 = 1e-11;
    for (scene_id, steps) in [(0, STACK), (1, SLIDE[0]), (2, TILT)] {
        let error = replay(
            0,
            scene_id,
            Solver::ChronoPsor,
            ChronoPsor::default(),
            steps,
        );
        assert!(error < TOLERANCE, "scene {scene_id}: {error:e}");
    }
}

/// PSOR run to convergence in both programs.
#[test]
fn converged_psor_replay() {
    const TOLERANCE: f64 = 1e-11;
    for (scene_id, steps) in [(0, STACK), (1, SLIDE[1]), (2, TILT)] {
        let error = replay(1, scene_id, Solver::ChronoPsor, converged(), steps);
        assert!(error < TOLERANCE, "scene {scene_id}: {error:e}");
    }
}

/// The default solver of this crate projects friction on a disk at a fixed normal impulse,
/// where ChSolverPSOR projects on the cone. The stack has no tangential motion, so both
/// reach the same solution. The disk solver stops after its 50 sweeps where the reference runs
/// PSOR to convergence, and the top sphere rests on three contacts in series: 1.3e-9 measured.
#[test]
fn default_solver_replays_the_converged_stack() {
    const TOLERANCE: f64 = 1e-8;
    let error = replay(1, 0, Solver::Psor, ChronoPsor::default(), STACK);
    assert!(error < TOLERANCE, "{error:e}");
}

/// The tilt scene through step 26, before its second landing (step 27, where the C++ misses the
/// contact and the trajectories part by 1.09). From the impact at step 1 on, both ChSolverPSOR
/// modes differ from ChronoPsor by 3.65e-7 rad/s in the spin, 2.8e-7 m/s along x and 7.0e-8 m/s
/// along z. The cause is the single-precision Bullet of the C++ build: its contact normal is
/// (-1.2028e-7, 0, 1), so the normal impulse of 2.95 N s has a sideways part and the sticking
/// condition holds in a tilted frame. The tolerance states that measured deviation.
#[test]
fn tilt_replay_within_the_measured_impact_deviation() {
    const TOLERANCE: f64 = 3.7e-7;
    for (mode, psor) in [(0, ChronoPsor::default()), (1, converged())] {
        let error = replay(mode, 2, Solver::ChronoPsor, psor, 27);
        assert!(error < TOLERANCE, "mode {mode}: {error:e}");
    }
}

/// The impact of the tilt scene bounces with the default restitution: the normal speed after
/// the step is 0.4f times the approach speed of the start of the step (ChContactNSC.cpp:131-137),
/// above the 0.15 m/s threshold. ChSolverPSOR returns 0.82500008269090996 m/s here, 7e-8 above
/// that rebound, because its single-precision contact normal is tilted by 1.2e-7 rad.
#[test]
fn tilt_impact_rebounds_with_the_default_restitution() {
    let (mut world, _) = scene(2, Solver::ChronoPsor, converged());
    world.step(DT).unwrap();
    let approach = world.body(1).unwrap().velocity.z;
    world.step(DT).unwrap();
    let b = world.body(1).unwrap();
    assert!((b.velocity.z + f64::from(0.4f32) * approach).abs() < 1e-12);
    assert!((b.velocity.x - 0.5 * b.angular_velocity.y).abs() < 1e-9);
}

/// Each field rejects NaN, infinite and negative values, and recovery and restitution reject
/// values above one, with the previous setting unchanged.
#[test]
fn invalid_defaults_are_rejected_without_changing_the_setting() {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    let kept = Nsc {
        friction: 0.25,
        ..Nsc::default()
    };
    assert!(world.set_nsc(Some(kept)));
    let base = Nsc::default();
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1e-300] {
        for nsc in [
            Nsc {
                friction: bad,
                ..base
            },
            Nsc {
                restitution: bad,
                ..base
            },
            Nsc {
                bounce_threshold: bad,
                ..base
            },
            Nsc {
                recovery: bad,
                ..base
            },
            Nsc {
                max_recovery_speed: bad,
                ..base
            },
        ] {
            assert!(!world.set_nsc(Some(nsc)), "{nsc:?}");
            assert_eq!(world.nsc(), Some(kept));
        }
    }
    for nsc in [
        Nsc {
            recovery: 1. + f64::EPSILON,
            ..base
        },
        Nsc {
            restitution: 1. + f64::EPSILON,
            ..base
        },
    ] {
        assert!(!world.set_nsc(Some(nsc)), "{nsc:?}");
        assert_eq!(world.nsc(), Some(kept));
    }
}

/// The default minimum bounce speed of 0.15 m/s: an approach of 0.3 m/s rebounds at 0.4f times
/// 0.3 m/s, below it, so the sphere leaves at the recovery speed of its 1/1024 m overlap,
/// 0.125 m/s (ChContactNSC.cpp:131-137, 166-174). PSOR runs to convergence: 50 sweeps stop
/// 2.6e-11 short of that speed.
#[test]
fn slow_impact_settles_below_the_default_bounce_speed() {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(converged()));
    assert!(world.set_nsc(Some(Nsc::default())));
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(8., 8., 1.)).unwrap();
    floor.fixed = true;
    (floor.collision_envelope, floor.mesh_box_margin) = (0., 0.);
    world.add_body(floor);
    world.add_body(sphere(
        1.,
        0.1,
        Vec3::new(0., 0., 0.5 - 1. / 1024.),
        Vec3::new(0., 0., -0.3),
    ));
    world.step(DT).unwrap();
    let vz = world.body(1).unwrap().velocity.z;
    assert!((vz - 0.125).abs() < 1e-12, "{vz}");
}
