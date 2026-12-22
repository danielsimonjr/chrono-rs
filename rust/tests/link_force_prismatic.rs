//! ChLinkLockPrismatic ForceZ and LimitZ cushions on fixed and moving guides.
//! Positions, velocities and travel match C++ within 1e-13, reactions within 1e-10
//! (the same PSOR settings as the prismatic limit fixture).
use chrono_rs::{
    joints::{Joint, Solver},
    links::{LinkForce, LinkLimit},
    loads::Modulation,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};
const DT: f64 = 1. / 128.;

fn ramp(intercept: f64, slope: f64) -> Modulation {
    Modulation::Ramp { intercept, slope }
}

fn force_term(scene: usize) -> LinkForce {
    let mut f = LinkForce::new();
    match scene {
        0 => {
            f.set_active(true);
            assert!(f.set_actuator_force_torque(5.));
            assert!(f.set_actuator_modulation(ramp(1., -0.4)));
            assert!(f.set_spring_coefficient(40.));
            assert!(f.set_spring_modulation(ramp(1., 0.5)));
            assert!(f.set_damping_coefficient(3.));
        }
        2 => {
            f.set_active(true);
            assert!(f.set_spring_coefficient(40.));
            assert!(f.set_damping_coefficient(3.));
        }
        3 => {
            f.set_active(true);
            assert!(f.set_actuator_force_torque(4.));
            assert!(f.set_actuator_modulation(Modulation::Sine {
                amplitude: 1.5,
                frequency_hz: 3.,
                phase: 0.2,
                shift: 0.5,
            }));
            assert!(f.set_spring_coefficient(25.));
            assert!(f.set_damping_coefficient(2.));
        }
        _ => {}
    }
    f
}

fn limit_term(scene: usize) -> LinkLimit {
    let mut l = LinkLimit::new();
    if scene == 1 || scene == 2 {
        let (cushion, k, r) = if scene == 1 {
            (0.02, 20000., 20.)
        } else {
            (0.01, 2000., 20.)
        };
        assert!(l.set_max(0.03));
        assert!(l.set_min(-0.04));
        assert!(l.set_max_cushion(cushion));
        assert!(l.set_min_cushion(cushion));
        assert!(l.set_spring_coefficient_max(k));
        assert!(l.set_spring_coefficient_min(k));
        assert!(l.set_damping_coefficient_max(r));
        assert!(l.set_damping_coefficient_min(r));
        l.set_active(true);
        // Scene 1 is a pure penalty stop: the joint owns the hard rows.
        l.set_lower_constraint_active(scene == 2);
        l.set_upper_constraint_active(scene == 2);
    }
    l
}

fn setup(scene: usize) -> (System, Vec3) {
    let mut w = System::new(-10. * Vec3::Y);
    assert!(w.set_nsc(Some(Nsc::default())));
    w.joint_solver = Solver::ChronoPsor;
    assert!(w.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 100,
        ..Default::default()
    }));
    assert!(w.set_max_penetration_recovery_speed(Some(0.5)));
    let (q, anchor) = if scene == 3 {
        (Quat::new(0.5, 0.5, 0.5, 0.5), 0.125 * Vec3::Y)
    } else {
        (Quat::IDENTITY, Vec3::ZERO)
    };
    let axis = q.rotate(Vec3::Z);
    let mut guide = Body::new(6., Vec3::ZERO).unwrap();
    guide.inertia = Vec3::new(2., 3., 4.);
    guide.fixed = scene != 3;
    guide.orientation = q;
    let mut slider = Body::new(2., Vec3::ZERO).unwrap();
    slider.velocity = axis * 1.25;
    slider.orientation = q;
    slider.inertia = Vec3::new(0.25, 0.5, 1.);
    assert_eq!(slider.add_accumulator(), Some(0));
    w.add_body(guide);
    w.add_body(slider);
    w.joints
        .push(Joint::prismatic(0, 1, anchor, axis, w.bodies()).unwrap());
    if scene == 2 {
        assert!(w.set_prismatic_limits(0, Some(-0.04), Some(0.03)));
    }
    assert_eq!(
        w.add_slide_load(0, force_term(scene), limit_term(scene)),
        Some(0)
    );
    (w, axis)
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn force_z_and_cushions_match_chrono() {
    let mut rows = include_str!("link-force-prismatic.csv").lines();
    let mut worst = 0f64;
    for scene in 0..4 {
        let (mut w, axis) = setup(scene);
        for step in 1..=24 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 31);
            let load = if (8..=16).contains(&step) { -6. } else { 6. };
            assert_eq!(
                &row[..5],
                &[
                    scene as f64,
                    f64::from(step),
                    f64::from(step) * DT,
                    0.,
                    load
                ]
            );
            let slider = w.body_mut(1).unwrap();
            assert!(slider.empty_accumulator(0));
            assert!(slider.accumulate_force(0, load * axis, slider.position, false));
            let momentum = |w: &System| {
                w.bodies()
                    .iter()
                    .filter(|b| !b.fixed)
                    .fold(Vec3::ZERO, |sum, b| sum + b.velocity * b.mass())
            };
            let before = momentum(&w);
            if step == 2 || step == 6 {
                let saved = w.checkpoint().unwrap();
                w = System::from_checkpoint(&saved).unwrap();
                assert_eq!(w.link_loads().len(), 1);
            }
            w.step(DT).unwrap();
            if scene == 3 {
                // Link forces are internal: only the load and gravity change the momentum.
                let expected = DT * (load * axis - 80. * Vec3::Y);
                assert!((momentum(&w) - before - expected).norm() < 1e-10);
            }
            let guide = w.prismatic_reaction(0).unwrap();
            let travel = w.prismatic_travel(0).unwrap();
            let violation = match w.link_loads()[0] {
                chrono_rs::loads::LinkLoad::Slide { limit, .. } => limit.violation(travel).unwrap(),
                _ => unreachable!(),
            };
            let mut values = Vec::new();
            for body in w.bodies() {
                for v in [body.position, body.velocity, body.angular_velocity] {
                    values.extend(xyz(v));
                }
            }
            values.extend(xyz(guide.force));
            values.extend(xyz(guide.torque));
            values.push(travel);
            values.push(violation);
            assert_eq!(values.len(), row.len() - 5);
            for (i, value) in (5..).zip(values) {
                worst = worst.max((value - row[i]).abs());
                let tol = if (23..29).contains(&i) { 1e-10 } else { 1e-13 };
                assert!(
                    (value - row[i]).abs() <= tol,
                    "scene {scene}, step {step}, column {i}: {value} vs {}",
                    row[i]
                );
            }
        }
    }
    assert!(rows.next().is_none());
    if std::env::var_os("REPORT_ERRORS").is_some() {
        eprintln!("link_force_prismatic native worst error {worst:e}");
    }
}

#[test]
fn constant_actuator_accelerates_the_slider_by_force_over_mass() {
    let mut w = System::new(Vec3::ZERO);
    let mut guide = Body::new(1., Vec3::ZERO).unwrap();
    guide.fixed = true;
    w.add_body(guide);
    w.add_body(Body::new(2., Vec3::ZERO).unwrap());
    w.joints
        .push(Joint::prismatic(0, 1, Vec3::ZERO, Vec3::Z, w.bodies()).unwrap());
    let mut f = LinkForce::new();
    f.set_active(true);
    assert!(f.set_actuator_force_torque(5.));
    assert!(w.add_slide_load(0, f, LinkLimit::new()).is_some());
    w.step(DT).unwrap();
    assert!((w.body(1).unwrap().velocity.z - DT * 2.5).abs() < 1e-12);
}

#[test]
fn invalid_loads_are_rejected_and_do_not_serialize() {
    let (mut w, _) = setup(0);
    let saved = w.checkpoint().unwrap();
    // A joint that is not a prismatic guide, a missing joint and bad bodies.
    w.joints
        .push(Joint::spherical(0, 1, Vec3::ZERO, w.bodies()).unwrap());
    assert!(w
        .add_slide_load(1, LinkForce::new(), LinkLimit::new())
        .is_none());
    assert!(w
        .add_slide_load(7, LinkForce::new(), LinkLimit::new())
        .is_none());
    assert!(w
        .add_linear_motor_force(0, 0, Vec3::ZERO, Vec3::Z, Modulation::Constant(1.))
        .is_none());
    assert!(w
        .add_linear_motor_force(0, 9, Vec3::ZERO, Vec3::Z, Modulation::Constant(1.))
        .is_none());
    assert!(w
        .add_linear_motor_force(0, 1, Vec3::ZERO, Vec3::ZERO, Modulation::Constant(1.))
        .is_none());
    assert!(w
        .add_linear_motor_force(0, 1, Vec3::ZERO, Vec3::Z, Modulation::Constant(f64::NAN))
        .is_none());
    assert_eq!(w.link_loads().len(), 1);
    assert!(!w.set_slide_load(5, LinkForce::new(), LinkLimit::new()));
    assert!(!w.set_linear_motor_force(0, Modulation::Constant(1.)));
    w.joints.pop();
    assert_eq!(w.checkpoint().unwrap(), saved);
    // A truncated trailer must not restore.
    assert!(System::from_checkpoint(&saved[..saved.len() - 3]).is_none());
}
