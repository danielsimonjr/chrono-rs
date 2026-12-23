//! Adhesive impulses at detected contacts, including Chrono's cone reset.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    physics::{Body, Nsc, System},
};

fn fixture(solver: Solver, friction: f64, speed: f64) -> System {
    let mut world = System::new(Vec3::ZERO);
    // This test checks the analytic contact path, not the Bullet default.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.joint_solver = solver;
    assert!(world.set_nsc(Some(Nsc {
        friction,
        recovery: 0.,
        ..Nsc::default()
    })));
    let mut floor = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(4., 4., 1.)).unwrap();
    // This scene uses no envelope unless a case sets one.
    floor.collision_envelope = 0.;
    floor.fixed = true;
    floor.cohesion_impulse = 0.5;
    world.add_body(floor);
    let mut ball = Body::new(2., 0.499 * Vec3::Z).unwrap();
    // This scene uses no envelope unless a case sets one.
    ball.collision_envelope = 0.;
    ball.inertia = Vec3::new(0.2, 0.2, 0.2);
    ball.velocity = speed * Vec3::Z;
    ball.radius = 0.5;
    ball.cohesion_impulse = 0.25;
    world.add_body(ball);
    world
}

fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-8, "{a} vs {b}");
}

#[test]
fn tensile_impulse_is_per_contact_and_independent_of_step_size() {
    for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
        for friction in [0., 0.5] {
            for dt in [0.001, 0.005, 0.01, 0.02] {
                let mut world = fixture(solver, friction, 0.0625);
                world.step(dt).unwrap();
                near(world.contact_load(1).unwrap().force.z * dt, -0.125);
                near(world.contact_load(0).unwrap().force.z * dt, 0.125);
                near(world.body(1).unwrap().velocity.z, 0.);
            }
        }
        for gap in [false, true] {
            let mut world = fixture(solver, 0., 0.0625);
            if gap {
                world.body_mut(1).unwrap().position.z = 0.501;
            } else {
                world.body_mut(0).unwrap().cohesion_impulse = 0.;
            }
            world.step(0.01).unwrap();
            near(world.contact_load(1).unwrap().force.z, 0.);
            near(world.body(1).unwrap().velocity.z, 0.0625);
        }
    }
}

#[test]
fn sliding_cone_shifts_by_smaller_surface_impulse() {
    for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
        let mut world = fixture(solver, 0.5, 0.0625);
        world.body_mut(1).unwrap().velocity.x = 0.25;
        world.step(0.01).unwrap();
        let j = world.contact_load(1).unwrap().force * 0.01;
        // Coupled projection changes the normal as well as the tangent.
        near(
            j.z,
            if solver == Solver::Psor {
                -0.125
            } else {
                -0.05
            },
        );
        near(j.x, -0.5 * (j.z + 0.25));
    }
}

#[test]
fn excessive_tension_clamps_in_fixed_normal_mode() {
    let mut world = fixture(Solver::Psor, 0.5, 0.25);
    world.step(0.01).unwrap();
    near(world.contact_load(1).unwrap().force.z, -25.);
    near(world.body(1).unwrap().velocity.z, 0.125);
}

#[test]
fn departing_slip_at_the_cohesive_cone_tip() {
    let mut world = fixture(Solver::BarzilaiBorweinContact, 0.5, 0.25);
    world.body_mut(1).unwrap().velocity.x = 0.25;
    world.step(0.01).unwrap();
    let impulse = world.contact_load(1).unwrap().force * 0.01;
    // Direct matrix multiplication in the spectral update stalled
    // here. Chrono differences successive gradients and converges.
    assert!(world.contact_solve_stats().unwrap().converged);
    near(impulse.z, -0.25);
    near(impulse.x, 0.);
}
