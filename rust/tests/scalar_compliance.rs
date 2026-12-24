//! Replay the Bullet rows of src/tests/rust/nsc-compliance.sh.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    physics::{Body, ContactCompliance, ContactResistance, MeshContactMode, Nsc, System},
};

const DT: f64 = 1. / 512.;

fn scene(case: &str) -> (System, usize) {
    let mut a = ContactCompliance {
        normal: 1. / 65536.,
        tangential: 0.000022,
        rolling: 0.000040,
        spinning: 0.000036,
        damping: 0.03125,
    };
    let mut b = ContactCompliance {
        normal: 3. / 65536.,
        tangential: 0.000051,
        rolling: 0.0000215,
        spinning: 0.0000177,
        damping: 0.015625,
    };
    match case {
        "equilibrium" | "sliding" | "stress" => std::mem::swap(&mut a, &mut b),
        "single" => b = ContactCompliance::default(),
        "hard-normal" | "angular-only" => {
            a.normal = 0.;
            b.normal = 0.;
        }
        _ => {}
    }
    let zero = Vec3::ZERO;
    let u = Vec3::new(0.015625, -0.0078125, 0.);
    let w = Vec3::new(0.015625, -0.0078125, 0.015625);
    // Static compression under the sphere's 20 N weight.
    let d = 20. / 16384.;
    let (depth, v, spin, friction, resistance, restitution) = match case {
        "settle" => (d / 2., zero, zero, 0., 0., 0.),
        "equilibrium" => (d, zero, zero, 0., 0., 0.),
        "single" => (d / 4., zero, zero, 0., 0., 0.),
        "clamp" => (0.015625, zero, zero, 0., 0., 0.),
        "tangential" | "hard-normal" => (d, u, zero, 0.5, 0., 0.),
        "sliding" => (d, Vec3::new(0.5, -0.25, 0.), zero, 0.5, 0., 0.),
        "stress" => (d, Vec3::new(0.5, -0.375, 0.), zero, 0.5, 0., 0.),
        "angular" | "angular-only" => (d, zero, w, 0., 0.125, 0.),
        "low-speed" => (d, -0.125 * Vec3::Z, zero, 0., 0., 0.5),
        "bounce" => (d, Vec3::new(0.01, 0., -2.), w, 0.5, 0.125, 0.5),
        _ => panic!("unknown case {case}"),
    };
    let mut world = System::new(-10. * Vec3::Z);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction,
        restitution,
        recovery: 1.,
        ..Nsc::default()
    })));
    let mut floor = Body::cuboid(1., -0.125 * Vec3::Z, Vec3::new(4., 4., 0.25)).unwrap();
    // nsc-compliance.sh uses no envelope.
    floor.collision_envelope = 0.;
    floor.fixed = true;
    floor.mesh_box_margin = f64::from(0.01_f32);
    floor.compliance = a;
    floor.resistance = ContactResistance {
        rolling: resistance,
        spinning: resistance,
    };
    let mut ball = Body::new(2., (0.5 - depth) * Vec3::Z).unwrap();
    // nsc-compliance.sh uses no envelope.
    ball.collision_envelope = 0.;
    ball.inertia = Vec3::new(0.2, 0.2, 0.2);
    ball.radius = 0.5;
    ball.velocity = v;
    ball.angular_velocity = spin;
    ball.resistance = floor.resistance;
    ball.compliance = b;
    world.add_body(floor);
    let id = world.add_body(ball);
    (world, id)
}

#[test]
fn compliant_sphere_against_box() {
    let mut rows = include_str!("scalar-compliance.csv").lines().skip(1);
    for case in [
        "settle",
        "equilibrium",
        "single",
        "clamp",
        "tangential",
        "sliding",
        "angular",
        "hard-normal",
        "angular-only",
        "low-speed",
        "bounce",
        "stress",
    ] {
        let (mut world, id) = scene(case);
        let mut replay = world.clone();
        let steps = if case == "settle" { 200 } else { 1 };
        for step in 1..=steps {
            let (name, data) = rows.next().unwrap().split_once(',').unwrap();
            assert_eq!(case, name);
            let values: Vec<f64> = data.split(',').map(|v| v.parse().unwrap()).collect();
            assert_eq!(values.len(), 29);
            assert_eq!(values[0], step as f64);
            if step == 1 || step == 101 {
                let bytes = world.checkpoint().unwrap();
                replay = System::from_checkpoint(&bytes).unwrap();
                assert!(bytes == replay.checkpoint().unwrap());
            }
            let center = world.body(id).unwrap().position;
            let hits = world.contacts().unwrap();
            assert_eq!(hits.len(), 1);
            assert_eq!(hits[0].b, id);
            assert_eq!(hits[0].contact.depth, values[1], "{case} step {step}");
            let arm = hits[0].contact.point_b - center;
            world.step(DT).unwrap();
            replay.step(DT).unwrap();
            assert!(
                world.checkpoint().unwrap() == replay.checkpoint().unwrap(),
                "{case} step {step}"
            );
            let body = world.body(id).unwrap();
            let load = world.contact_load(id).unwrap();
            let expected = |i: usize| Vec3::new(values[i], values[i + 1], values[i + 2]);
            for (label, got, i) in [
                ("position", body.position, 11),
                ("velocity", body.velocity, 14),
                ("spin", body.angular_velocity, 17),
                ("force", load.force, 20),
                ("torque", load.torque, 23),
            ] {
                assert_eq!(got, expected(i), "{case} step {step} {label}");
            }
            let couple = load.torque - arm.cross(load.force);
            assert!(
                (couple - expected(26)).norm() < 1e-12,
                "{case} step {step} couple"
            );
            let stats = world.contact_solve_stats().unwrap();
            assert_eq!(stats.iterations as f64, values[2], "{case} step {step}");
            assert_eq!(stats.converged, values[3] <= 1e-11);
            if case == "stress" {
                assert!(!stats.converged);
                assert_eq!(stats.iterations, 300);
            } else {
                assert!(stats.converged);
            }
            assert!(
                (stats.relative_residual - values[3]).abs() < 1e-14,
                "{case} step {step} residual"
            );
        }
    }
    assert!(rows.next().is_none());
}
