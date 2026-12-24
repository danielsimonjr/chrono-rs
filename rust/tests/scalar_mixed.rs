//! Regenerate with src/tests/rust/nsc-mixed.sh, then filter contacts.csv
//! using `awk -F, 'NR==1 || $2=="bullet"'` to exclude the analytic callback.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    physics::{Body, ContactResistance, MeshContactMode, Nsc, System},
};

fn run(case: &str) {
    let stick = case == "stick";
    let mut world = System::new(if stick {
        Vec3::new(0.05, -0.025, -10.)
    } else {
        -10. * Vec3::Z
    });
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.5,
        restitution: 0.,
        recovery: 0.,
        max_recovery_speed: 0.,
        ..Nsc::default()
    })));
    let mut floor = Body::cuboid(1., -0.125 * Vec3::Z, Vec3::new(4., 4., 0.25)).unwrap();
    // nsc-mixed.sh uses no envelope.
    floor.collision_envelope = 0.;
    floor.fixed = true;
    floor.mesh_box_margin = f64::from(0.01_f32);
    let mut ball = Body::new(2., 0.499 * Vec3::Z).unwrap();
    // nsc-mixed.sh uses no envelope.
    ball.collision_envelope = 0.;
    ball.radius = 0.5;
    ball.inertia = Vec3::new(0.2, 0.2, 0.2);
    (ball.velocity, ball.angular_velocity) = if stick {
        (
            Vec3::new(-0.002, 0.001, 0.),
            Vec3::new(0.005, 0.01, 0.00001),
        )
    } else {
        (Vec3::X, Vec3::new(0., 2., 0.5))
    };
    floor.resistance = ContactResistance {
        rolling: 1. / 64.,
        spinning: 1. / 128.,
    };
    ball.resistance = floor.resistance;
    world.add_body(floor);
    let id = world.add_body(ball);
    let mut replay = world.clone();
    let mut rows = include_str!("scalar-mixed.csv")
        .lines()
        .filter(|row| row.starts_with(case));
    for step in 1..=100 {
        let mut fields = rows.next().unwrap().split(',');
        assert_eq!(fields.next(), Some(case));
        assert_eq!(fields.next(), Some("bullet"));
        let values: Vec<f64> = fields.map(|s| s.parse().unwrap()).collect();
        assert_eq!(values.len(), 23);
        assert_eq!(values[0], step as f64);
        let start = world.body(id).unwrap().position;
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), 1);
        assert_eq!(values[1], 1.);
        assert_eq!(hits[0].b, id);
        let arm = hits[0].contact.point_b - start;
        let gap = hits[0].contact.depth;
        for simulation in [&mut world, &mut replay] {
            if stick {
                simulation
                    .body_mut(id)
                    .unwrap()
                    .apply_torque(0.05 * Vec3::Z);
            }
            simulation.step(0.001).unwrap();
        }
        let saved = world.checkpoint().unwrap();
        assert!(
            saved == replay.checkpoint().unwrap(),
            "{case} step {step} replay"
        );
        if matches!(step, 1 | 50) {
            replay = System::from_checkpoint(&saved).unwrap();
            assert!(saved == replay.checkpoint().unwrap());
        }
        let body = world.body(id).unwrap();
        let load = world.contact_load(id).unwrap();
        let stats = world.contact_solve_stats().unwrap();
        // The C++ callback reports the contact couple separately from the
        // moment of tangential force about the sphere's pre-step center.
        let couple = load.torque - arm.cross(load.force);
        let expected = |i: usize| Vec3::new(values[i], values[i + 1], values[i + 2]);
        for (label, got, i) in [
            ("position", body.position, 5),
            ("velocity", body.velocity, 8),
            ("angular velocity", body.angular_velocity, 11),
            ("force", load.force, 14),
            ("torque", load.torque, 17),
        ] {
            assert_eq!(got, expected(i), "{case} step {step} {label}");
        }
        assert!(
            (couple - expected(20)).norm() <= 1e-12,
            "{case} step {step} couple"
        );
        assert_eq!(gap, values[2], "{case} step {step} gap");
        assert_eq!(stats.iterations as f64, values[3], "{case} step {step}");
        assert!(
            (stats.relative_residual - values[4]).abs() <= 1e-14,
            "{case} step {step} residual {} vs {}",
            stats.relative_residual,
            values[4]
        );
        assert_eq!(stats.converged, values[4] <= 1e-11);
    }
    assert!(rows.next().is_none());
}

#[test]
fn sticking_contact() {
    run("stick");
}

#[test]
fn rolling_and_sliding_contact() {
    run("stress");
}
