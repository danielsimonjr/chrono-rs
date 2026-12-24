//! Rigid-body non-smooth contact under impact, static friction and joint loads.
//! Start with a small overlap to activate strict contact detection. Disable
//! penetration recovery so its velocity bias cannot mask the impulse response.

use chrono_rs::{
    joints::Joint,
    math::{Quat, Vec3},
    physics::{Body, ContactResistance, Nsc, System},
};

fn sphere(mass: f64, center: Vec3) -> Body {
    let mut body = Body::new(mass, center).unwrap();
    body.radius = 0.5;
    body
}

fn system(gravity: Vec3, friction: f64, restitution: f64) -> System {
    let mut world = System::new(gravity);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    // This test checks the analytic contact path, not the Bullet default.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    assert!(world.set_nsc(Some(Nsc {
        friction,
        restitution,
        recovery: 0.,
        ..Nsc::default()
    })));
    world
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-7, "{a:?} vs {b:?}");
}

#[test]
fn unequal_oblique_impact_preserves_momentum_and_tangential_motion() {
    let mut world = system(Vec3::ZERO, 0., 0.6);
    let mut a = sphere(2., Vec3::ZERO);
    let mut b = sphere(3., 0.999 * Vec3::X);
    a.velocity = 3. * Vec3::X + Vec3::Y;
    b.velocity = -Vec3::X - Vec3::Z;
    a.angular_velocity = 5. * Vec3::Z;
    let before = a.linear_momentum() + b.linear_momentum();
    let kinetic = a.kinetic_energy() + b.kinetic_energy();
    let left = world.add_body(a);
    let right = world.add_body(b);
    world.step(0.001).unwrap();
    let a = world.body(left).unwrap();
    let b = world.body(right).unwrap();
    // The impact impulse is (1+e) times the reduced mass times closing speed.
    let impulse = 1.6 * (2. * 3. / 5.) * 4.;
    near(a.velocity, (3. - impulse / 2.) * Vec3::X + Vec3::Y);
    near(b.velocity, (-1. + impulse / 3.) * Vec3::X - Vec3::Z);
    near(a.angular_velocity, 5. * Vec3::Z);
    near(b.angular_velocity, Vec3::ZERO);
    near(a.linear_momentum() + b.linear_momentum(), before);
    let lost = kinetic - a.kinetic_energy() - b.kinetic_energy();
    assert!((lost - 0.5 * 1.2 * (1. - 0.6_f64.powi(2)) * 4_f64.powi(2)).abs() < 1e-7);
}

#[test]
fn sliding_impact_saturates_friction_without_creating_angular_momentum() {
    let mut world = system(Vec3::ZERO, 0.2, 0.);
    let mut a = sphere(2., Vec3::ZERO);
    let b = sphere(3., 0.999 * Vec3::X);
    // The oblique slip excites both tangent rows of the Coulomb disk.
    let tangent = Vec3::new(0., 0.6, 0.8);
    a.velocity = 4. * Vec3::X + 10. * tangent;
    let before = a.linear_momentum();
    let left = world.add_body(a);
    let right = world.add_body(b);
    world.step(0.001).unwrap();
    let a = world.body(left).unwrap();
    let b = world.body(right).unwrap();
    let normal_impulse = 4. * (2. * 3. / 5.);
    near(
        b.linear_momentum(),
        normal_impulse * (Vec3::X + 0.2 * tangent),
    );
    near(a.linear_momentum() + b.linear_momentum(), before);
    near(
        a.angular_momentum_about(Vec3::ZERO) + b.angular_momentum_about(Vec3::ZERO),
        Vec3::ZERO,
    );
}

#[test]
fn slow_impact_stops_without_rebounding_below_threshold() {
    let mut world = system(Vec3::ZERO, 0., 1.);
    let mut a = sphere(2., Vec3::ZERO);
    let mut b = sphere(3., 0.999 * Vec3::X);
    a.velocity = 0.03 * Vec3::X;
    b.velocity = -0.02 * Vec3::X;
    world.add_body(a);
    world.add_body(b);
    world.step(0.01).unwrap();
    for body in world.bodies() {
        near(body.velocity, Vec3::ZERO);
    }
}

fn incline(world: &mut System, tilt: f64) -> Quat {
    let rotation = Quat::from_axis_angle(Vec3::Y, tilt);
    let mut ramp =
        Body::cuboid(1., rotation.rotate(-0.5 * Vec3::Z), Vec3::new(8., 4., 1.)).unwrap();
    ramp.orientation = rotation;
    ramp.fixed = true;
    world.add_body(ramp);
    rotation
}

#[test]
fn box_sticks_on_incline_but_slides_without_friction() {
    let gravity = -9.81 * Vec3::Z;
    let tilt = 0.25_f64;
    // The static coefficient 0.5 exceeds tan(tilt). For zero friction the
    // exact downhill acceleration is the gravity component along the ramp.
    for friction in [0.5, 0.] {
        let mut world = system(gravity, friction, 0.);
        let rotation = incline(&mut world, tilt);
        let start = rotation.rotate(0.249 * Vec3::Z);
        let mut block = Body::cuboid(2., start, Vec3::new(1., 1., 0.5)).unwrap();
        block.orientation = rotation;
        let id = world.add_body(block);
        let downhill = rotation.rotate(Vec3::X);
        let acceleration = if friction == 0. {
            gravity.dot(downhill) * downhill
        } else {
            Vec3::ZERO
        };
        let dt = 0.002;
        for n in 1..=200 {
            world.step(dt).unwrap();
            let t = n as f64 * dt;
            let body = world.body(id).unwrap();
            near(body.velocity, acceleration * t);
            // Semi-implicit Euler uses the new velocity for displacement.
            near(body.position, start + acceleration * (0.5 * t * (t + dt)));
            near(body.angular_velocity, Vec3::ZERO);
        }
    }
}

#[test]
fn guided_plunger_balances_oblique_contact_then_detaches() {
    let mut world = system(-10. * Vec3::Z, 0., 0.);
    let rotation = incline(&mut world, 0.6);
    let start = rotation.rotate(0.499 * Vec3::Z);
    let plunger = world.add_body(sphere(2., start));
    world.joints.push(Joint::Guide {
        body: plunger,
        origin: start,
        axis: Vec3::Z,
    });
    // The normal impulse has a horizontal component. Only a coupled joint
    // and contact solve can cancel it while keeping the plunger supported.
    let dt = 0.01;
    for _ in 0..40 {
        world.body_mut(plunger).unwrap().apply_force(-8. * Vec3::Z);
        world.step(dt).unwrap();
        let body = world.body(plunger).unwrap();
        near(body.position, start);
        near(body.velocity, Vec3::ZERO);
    }
    // Upward acceleration is 60/2 - 10 = 20 m/s². No tensile contact is allowed.
    world.body_mut(plunger).unwrap().apply_force(60. * Vec3::Z);
    world.step(dt).unwrap();
    let body = world.body(plunger).unwrap();
    near(body.velocity, 0.2 * Vec3::Z);
    near(body.position, start + 0.002 * Vec3::Z);
    assert!(body.position.dot(rotation.rotate(Vec3::Z)) > body.radius);
}

#[test]
fn stack_settles_from_exact_tangency() {
    // The default envelope of 0.03 m keeps the four corners of each resting face in the contact
    // set; ChContactNSC corrects the whole overlap, with no resting allowance.
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    assert!(world.set_nsc(Some(Nsc::default())));
    let mut floor = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(12., 12., 1.)).unwrap();
    floor.fixed = true;
    world.add_body(floor);
    for i in 0..3 {
        world
            .add_body(Body::cuboid(1., Vec3::Z * (i as f64 + 0.5), Vec3::new(1., 1., 1.)).unwrap());
    }
    for i in 0..180 {
        world
            .step(0.002)
            .unwrap_or_else(|error| panic!("step {i}: {error}"));
    }
    for (i, body) in world.bodies().iter().enumerate().skip(1) {
        assert!(
            (body.position - Vec3::Z * (i as f64 - 0.5)).norm() < 1e-5,
            "{:?}",
            body.position
        );
        assert!(body.velocity.norm() < 1e-6);
    }
}

#[test]
fn angular_resistance_limits_each_couple_and_stops_without_reversal() {
    for tilt in [0., 0.7] {
        for scale in [1., 6.] {
            let mut world = system(Vec3::ZERO, 0., 0.);
            let q = incline(&mut world, tilt);
            world.body_mut(0).unwrap().resistance = ContactResistance {
                rolling: 0.125,
                spinning: 0.25,
            };
            let mut ball = sphere(2., q.rotate(0.499 * Vec3::Z));
            ball.resistance = ContactResistance {
                rolling: 0.25,
                spinning: 0.125,
            };
            ball.inertia = Vec3::new(0.2, 0.2, 0.2);
            ball.velocity = q.rotate(-Vec3::Z);
            let axis = q.rotate(Vec3::new(0.6, 0.8, 1.));
            ball.angular_velocity = axis * (0.5 * scale);
            let id = world.add_body(ball);
            let dt = 0.01;
            world.step(dt).unwrap();
            // Normal impulse 2 N s. Both angular limits are 0.25 N m s.
            let impulse = (0.1_f64 * scale).min(0.25);
            let body = world.body(id).unwrap();
            near(body.velocity, Vec3::ZERO);
            near(body.angular_velocity, axis * (0.5 * scale - impulse / 0.2));
            let load = world.contact_load(id).unwrap();
            near(load.force, q.rotate(200. * Vec3::Z));
            near(load.torque * dt, -axis * impulse);
            near(world.contact_load(0).unwrap().torque, -load.torque);
        }
    }
}

#[test]
fn rolling_ball_slows_without_slip() {
    let mut world = system(-10. * Vec3::Z, 0.5, 0.);
    incline(&mut world, 0.);
    let resistance = ContactResistance {
        rolling: 0.014,
        spinning: 0.,
    };
    world.body_mut(0).unwrap().resistance = resistance;
    let mut ball = sphere(2., 0.499 * Vec3::Z);
    ball.inertia = Vec3::new(0.2, 0.2, 0.2);
    ball.resistance = resistance;
    // The common impulse point is halfway between the surface witnesses.
    let arm = 0.4995;
    ball.angular_velocity = 2. * Vec3::Y;
    ball.velocity = 2. * arm * Vec3::X;
    let id = world.add_body(ball);
    let dt = 0.001;
    for _ in 0..100 {
        world.step(dt).unwrap();
    }
    let body = world.body(id).unwrap();
    let alpha = 0.014 * 20. / (0.2 + 2. * arm * arm);
    let speed = 2. - alpha * 100. * dt;
    near(body.angular_velocity, speed * Vec3::Y);
    near(body.velocity, arm * speed * Vec3::X);
}

#[test]
fn coupled_solver_matches_chrono_angular_projection() {
    // The last row records Chrono's zero-spin behavior when rolling rows
    // are active. The default solver instead leaves that spin unchanged.
    let j = (1. + 0.125 * 3.) / (0.5 + 0.125 * 0.125 / 0.2);
    for (omega, spinning, impulse, final_speed) in [
        (3., 0.125, j, 3. - j * 0.125 / 0.2),
        (0.5, 0.125, 2., 0.),
        (0.5, 0., 2., 0.),
    ] {
        let mut world = system(Vec3::ZERO, 0., 0.);
        world.joint_solver = chrono_rs::joints::Solver::BarzilaiBorweinContact;
        let q = incline(&mut world, 0.43);
        let n = q.rotate(Vec3::Z);
        let resistance = ContactResistance {
            rolling: 0.125,
            spinning,
        };
        world.body_mut(0).unwrap().resistance = resistance;
        let mut ball = sphere(2., n * 0.499);
        ball.inertia = Vec3::new(0.2, 0.2, 0.2);
        ball.velocity = -n;
        ball.angular_velocity = n * omega;
        ball.resistance = resistance;
        let id = world.add_body(ball);
        world.step(0.01).unwrap();
        let body = world.body(id).unwrap();
        near(body.velocity, n * (impulse / 2. - 1.));
        near(body.angular_velocity, n * final_speed);
        let load = world.contact_load(id).unwrap();
        near(load.force * 0.01, n * impulse);
        near(load.torque * 0.01, n * (0.2 * (final_speed - omega)));
    }
}

#[test]
fn coupled_mixed_contact_reports_best_iterate_and_resets_on_separation() {
    let mut world = system(-10. * Vec3::Z, 0.5, 0.);
    world.joint_solver = chrono_rs::joints::Solver::BarzilaiBorweinContact;
    incline(&mut world, 0.);
    let resistance = ContactResistance {
        rolling: 1. / 64.,
        spinning: 1. / 128.,
    };
    world.body_mut(0).unwrap().resistance = resistance;
    let mut ball = sphere(2., 0.499 * Vec3::Z);
    ball.resistance = resistance;
    ball.inertia = Vec3::new(0.2, 0.2, 0.2);
    ball.velocity = Vec3::X;
    ball.angular_velocity = Vec3::new(0., 2., 0.5);
    let id = world.add_body(ball);
    assert_eq!(world.contact_solve_stats(), None);
    world.step(0.001).unwrap();
    let stats = world.contact_solve_stats().unwrap();
    assert!(!stats.converged);
    assert_eq!(stats.iterations, 300);
    assert!(stats.relative_residual.is_finite() && stats.relative_residual > 1e-11);
    assert!(world.step(-1.).is_err());
    assert_eq!(world.contact_solve_stats(), Some(stats));
    world.body_mut(id).unwrap().position = 2. * Vec3::Z;
    world.step(0.001).unwrap();
    let flight = world.contact_solve_stats().unwrap();
    assert_eq!(flight.iterations, 1);
    assert_eq!(flight.relative_residual, 0.);
    assert!(flight.converged);
}

#[test]
fn coupled_contact_holds_oblique_gravity_and_external_spin_torque() {
    let mut world = system(Vec3::new(0.05, -0.025, -10.), 0.5, 0.);
    world.joint_solver = chrono_rs::joints::Solver::BarzilaiBorweinContact;
    incline(&mut world, 0.);
    let resistance = ContactResistance {
        rolling: 1. / 64.,
        spinning: 1. / 128.,
    };
    world.body_mut(0).unwrap().resistance = resistance;
    let start = 0.499 * Vec3::Z;
    let mut ball = sphere(2., start);
    ball.resistance = resistance;
    ball.inertia = Vec3::new(0.2, 0.2, 0.2);
    ball.velocity = Vec3::new(-0.002, 0.001, 0.);
    ball.angular_velocity = Vec3::new(0.005, 0.01, 0.00001);
    let id = world.add_body(ball);
    for step in 0..100 {
        world.body_mut(id).unwrap().apply_torque(0.05 * Vec3::Z);
        world.step(0.001).unwrap();
        let stats = world.contact_solve_stats().unwrap();
        assert!(
            stats.converged && stats.relative_residual <= 1e-11,
            "{stats:?}"
        );
        let body = world.body(id).unwrap();
        near(body.position, start);
        near(body.velocity, Vec3::ZERO);
        near(body.angular_velocity, Vec3::ZERO);
        let load = world.contact_load(id).unwrap();
        // The first step also cancels the initial linear and angular momenta.
        let (force, torque) = if step == 0 {
            (Vec3::new(3.9, -1.95, 20.), Vec3::new(-1., -2., -0.052))
        } else {
            (Vec3::new(-0.1, 0.05, 20.), -0.05 * Vec3::Z)
        };
        near(load.force, force);
        near(load.torque, torque);
    }
}

#[test]
fn coupled_rebound_threshold_and_recovery_are_mutually_exclusive() {
    for (speed, overlap, target) in [
        (0.5, 0.01, 0.6),         // post-impact speed exactly at threshold
        (0.75, 0.01, 0.375),      // bounce takes priority over faster recovery
        (0.4, 0.001, 0.1),        // below threshold even though approach is faster
        (0., 0.0000005, 0.00005), // no resting allowance in Chrono mode
    ] {
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        world.joint_solver = chrono_rs::joints::Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(Some(Nsc {
            friction: 0.,
            restitution: 0.5,
            bounce_threshold: 0.25,
            recovery: 1.,
            max_recovery_speed: 0.6,
        })));
        incline(&mut world, 0.);
        let mut ball = sphere(2., (0.5 - overlap) * Vec3::Z);
        ball.velocity = -speed * Vec3::Z;
        let id = world.add_body(ball);
        world.step(0.01).unwrap();
        near(world.body(id).unwrap().velocity, target * Vec3::Z);
    }
}

#[test]
fn projected_jacobi_applies_exactly_fifty_joint_sweeps_and_reports_empty_nsc_sweeps() {
    let mut world = system(Vec3::ZERO, 0., 0.);
    world.joint_solver = chrono_rs::joints::Solver::PJacobi;
    let mut body = sphere(1., Vec3::ZERO);
    body.velocity = Vec3::Y + Vec3::X;
    let id = world.add_body(body);
    world.joints.push(Joint::Guide {
        body: id,
        origin: Vec3::ZERO,
        axis: Vec3::X,
    });
    world.step(0.001).unwrap();
    let stats = world.jacobi_solve_stats().unwrap();
    assert_eq!(stats.iterations, 50);
    let incoming = 0.8_f64.powi(49);
    assert!((stats.max_violation - incoming).abs() < 1e-14);
    assert!((stats.max_delta - 0.2 * incoming).abs() < 1e-14);
    let velocity = world.body(id).unwrap().velocity;
    assert_eq!(velocity.x, 1.);
    assert!((velocity.y - 0.8 * incoming).abs() < 1e-14);
    world.joints.clear();
    let mut settings = world.jacobi_settings();
    for (limit, tolerance, expected) in [(50, 0., 50), (7, 1e-12, 1), (7, 0., 7)] {
        settings.max_iterations = limit;
        settings.tolerance = tolerance;
        assert!(world.set_jacobi_settings(settings));
        world.step(0.001).unwrap();
        let stats = world.jacobi_solve_stats().unwrap();
        assert_eq!(stats.iterations, expected);
        assert_eq!((stats.max_violation, stats.max_delta), (0., 0.));
        assert!(world.contact_solve_stats().is_none());
    }
}

#[test]
fn projected_jacobi_transfers_rolling_and_spinning_couples_to_the_support() {
    for (rolling, spinning) in [(0.01, 0.), (0., 0.01)] {
        let mut world = system(Vec3::ZERO, 0.5, 0.);
        world.joint_solver = chrono_rs::joints::Solver::PJacobi;
        incline(&mut world, 0.);
        let resistance = ContactResistance { rolling, spinning };
        world.body_mut(0).unwrap().resistance = resistance;
        let mut ball = sphere(2., 0.499 * Vec3::Z);
        ball.resistance = resistance;
        ball.velocity = -Vec3::Z;
        ball.inertia = Vec3::new(0.2, 0.2, 0.2);
        let initial = if rolling > 0. { Vec3::Y } else { Vec3::Z };
        ball.angular_velocity = initial;
        let id = world.add_body(ball);
        let dt = 0.001;
        let center = world.body(id).unwrap().position;
        let floor = world.body(0).unwrap().position;
        world.step(dt).unwrap();
        let load = world.contact_load(id).unwrap();
        let support = world.contact_load(0).unwrap();
        let ball = world.body(id).unwrap();
        assert!(ball.angular_velocity.dot(initial) < 1.);
        assert!(load.torque.dot(initial) < 0.);
        near(load.force, -support.force);
        near((ball.angular_velocity - initial) * 0.2, load.torque * dt);
        // Sliding forces act at separate witnesses. Compare the direct
        // couples after removing the arm of the force on each body.
        let couple = load.torque - (-0.5 * Vec3::Z).cross(load.force);
        let other =
            support.torque - (Vec3::new(center.x, center.y, 0.) - floor).cross(support.force);
        near(couple, -other);
        assert!(couple.dot(initial) < 0.);
        assert_eq!(world.jacobi_solve_stats().unwrap().iterations, 50);
    }
}

#[test]
fn jacobi_joint_stopping_uses_the_incoming_residual_and_strict_tolerance() {
    use chrono_rs::{joints::Solver, solver::PJacobi};
    let mut world = system(Vec3::ZERO, 0., 0.);
    let settings = PJacobi {
        max_iterations: 12,
        omega: 1.,
        sharpness: 0.5,
        tolerance: 0.25,
        warm_start: false,
    };
    assert!(world.set_jacobi_settings(settings));
    assert_eq!(world.joint_solver, Solver::Psor);
    for invalid in [
        PJacobi {
            warm_start: true,
            ..settings
        },
        PJacobi {
            max_iterations: 0,
            ..settings
        },
        PJacobi {
            max_iterations: 100_001,
            ..settings
        },
        PJacobi {
            omega: 2.,
            ..settings
        },
        PJacobi {
            sharpness: f64::NAN,
            ..settings
        },
        PJacobi {
            tolerance: -1.,
            ..settings
        },
    ] {
        assert!(!world.set_jacobi_settings(invalid));
        assert_eq!(world.jacobi_settings(), settings);
    }
    world.joint_solver = Solver::PJacobi;
    let mut body = sphere(1., Vec3::ZERO);
    body.velocity = Vec3::Y;
    let id = world.add_body(body);
    world.joints.push(Joint::Guide {
        body: id,
        origin: Vec3::ZERO,
        axis: Vec3::X,
    });
    world.step(1. / 1024.).unwrap();
    // Residuals entering the sweeps are 1, 1/2, 1/4 and 1/8.
    let stats = world.jacobi_solve_stats().unwrap();
    assert_eq!(stats.iterations, 4);
    assert_eq!(stats.max_violation, 0.125);
    assert_eq!(stats.max_delta, 0.0625);
    assert_eq!(world.body(id).unwrap().velocity, Vec3::Y * 0.0625);
}

#[test]
fn apgd_projects_joint_rows_then_reports_empty_nsc_flight() {
    let mut world = system(Vec3::ZERO, 0., 0.);
    world.joint_solver = chrono_rs::joints::Solver::Apgd;
    let mut ball = sphere(1., Vec3::ZERO);
    ball.velocity = Vec3::X + Vec3::Y;
    let id = world.add_body(ball);
    world.joints.push(Joint::Guide {
        body: id,
        origin: Vec3::ZERO,
        axis: Vec3::X,
    });
    world.step(0.001).unwrap();
    let stats = world.apgd_solve_stats().unwrap();
    assert_eq!(stats.iterations, 50);
    assert_eq!(stats.residual, 0.);
    assert!(!stats.converged);
    assert_eq!(world.body(id).unwrap().velocity, Vec3::X);
    world.joints.clear();
    world.step(0.001).unwrap();
    let empty = world.apgd_solve_stats().unwrap();
    assert_eq!((empty.iterations, empty.residual), (0, 0.));
    assert!(empty.converged);
    assert_eq!(world.body(id).unwrap().velocity, Vec3::X);
    assert!(world.contact_solve_stats().is_none());
    assert!(world.jacobi_solve_stats().is_none());
}

#[test]
fn chrono_psor_propagates_a_rod_impulse_through_two_joints_in_one_sweep() {
    use chrono_rs::{
        joints::{Mode, Solver},
        solver::ChronoPsor,
    };
    let mut world = system(Vec3::ZERO, 0., 0.);
    let settings = ChronoPsor {
        max_iterations: 1,
        ..ChronoPsor::default()
    };
    assert!(world.set_chrono_psor_settings(settings));
    assert_eq!(world.joint_solver, Solver::Psor);
    assert!(!world.set_chrono_psor_settings(ChronoPsor {
        warm_start: true,
        ..settings
    }));
    assert_eq!(world.chrono_psor_settings(), settings);
    world.joint_solver = Solver::ChronoPsor;
    for i in 0..3 {
        let mut body = sphere(1., Vec3::X * (2. * i as f64));
        if i == 0 {
            body.velocity = 2. * Vec3::X;
        }
        world.add_body(body);
    }
    for a in 0..2 {
        world.joints.push(Joint::Distance {
            a,
            b: a + 1,
            length: 2.,
            mode: Mode::Rod,
        });
    }
    world.step(1. / 256.).unwrap();
    for (i, speed) in [1., 0.5, 0.5].into_iter().enumerate() {
        assert_eq!(world.body(i).unwrap().velocity, speed * Vec3::X);
    }
    let stats = world.chrono_psor_solve_stats().unwrap();
    assert_eq!(
        (stats.iterations, stats.max_violation, stats.max_delta),
        (1, 2., 1.)
    );
    assert!(world.jacobi_solve_stats().is_none());
    assert!(world.step(0.).is_err());
    assert_eq!(world.chrono_psor_solve_stats(), Some(stats));
    world.joint_solver = Solver::Psor;
    world.step(1. / 256.).unwrap();
    assert!(world.chrono_psor_solve_stats().is_none());
}
