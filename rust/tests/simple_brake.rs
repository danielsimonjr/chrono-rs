//! Simple wheel and track brakes attached to rigid revolute hubs.
use chrono_rs::{
    brake::{brake_state, set_braking, BrakeState, SimpleBrakeSpec},
    joints::{Joint, Solver},
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::f64::consts::FRAC_PI_2;

const SOLVERS: [Solver; 2] = [Solver::Psor, Solver::BarzilaiBorwein];
const DT: f64 = 0.125;
const WHEEL: SimpleBrakeSpec = SimpleBrakeSpec {
    max_torque: 16.,
    tracked: false,
};
const TRACK: SimpleBrakeSpec = SimpleBrakeSpec {
    tracked: true,
    ..WHEEL
};

fn command(modulation: f64, locked: bool) -> Option<BrakeState> {
    Some(BrakeState {
        modulation,
        capacity: 16. * modulation,
        locked,
    })
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}

fn hub(solver: Solver, mount: Option<f64>, spin: f64) -> System {
    let mut s = System::new(Vec3::ZERO);
    s.joint_solver = solver;
    // Hub axis +Y in world coordinates maps to local +X of the mount
    // and local +Z of the rotor. Axial inertias are 4 and 2 respectively.
    let mut a = Body::new(5., Vec3::ZERO).unwrap();
    a.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    a.inertia = Vec3::new(4., 3., 3.);
    a.fixed = mount.is_none();
    a.angular_velocity = mount.unwrap_or_default() * Vec3::Y;
    let mut b = Body::new(3., Vec3::ZERO).unwrap();
    b.orientation = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
    b.inertia = Vec3::new(3., 3., 2.);
    b.angular_velocity = spin * Vec3::Y;
    s.add_body(a);
    s.add_body(b);
    let joint = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Y, s.bodies()).unwrap();
    s.joints.push(joint);
    s
}

#[test]
fn torque_opposes_initial_spin_even_if_the_step_carries_it_through_zero() {
    for solver in SOLVERS {
        for spec in [WHEEL, TRACK] {
            for speed in [2., -3., 0., 0.1] {
                let mut s = hub(solver, None, speed);
                let id = spec.install(&mut s, 0, false).unwrap();
                assert_eq!(brake_state(&s, id), command(0., false));
                assert!(set_braking(&mut s, id, 1.));
                assert_eq!(brake_state(&s, id), command(1., false));
                let torque = if speed > 0. { -16. } else { 16. };
                s.step(DT).unwrap();
                close(s.drive_reaction(id).unwrap(), torque);
                close(
                    s.body(1).unwrap().angular_velocity.y,
                    speed + DT * torque / 2.,
                );
            }
        }
    }
}

#[test]
fn lock_is_strictly_above_99_percent_and_release_restores_mobility() {
    for solver in SOLVERS {
        let mut s = hub(solver, None, 5.);
        let id = WHEEL.install(&mut s, 0, true).unwrap();
        assert!(set_braking(&mut s, id, 0.99));
        assert_eq!(brake_state(&s, id), command(0.99, false));
        s.step(DT).unwrap();
        let spin = 5. - DT * 0.99 * 16. / 2.;
        close(s.body(1).unwrap().angular_velocity.y, spin);
        assert!(set_braking(&mut s, id, 0.991));
        assert_eq!(brake_state(&s, id), command(0.991, true));
        s.step(DT).unwrap();
        close(s.body(1).unwrap().angular_velocity.y, 0.);
        close(s.drive_reaction(id).unwrap(), -2. * spin / DT);

        // A locked hub resists an external torque above its sliding rating.
        let bytes = s.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&bytes).unwrap();
        for world in [&mut s, &mut replay] {
            assert_eq!(brake_state(world, id), command(0.991, true));
            world.body_mut(1).unwrap().apply_torque(40. * Vec3::Y);
            world.step(DT).unwrap();
            close(world.body(1).unwrap().angular_velocity.y, 0.);
            close(world.drive_reaction(id).unwrap(), -40.);
            assert!(set_braking(world, id, 0.));
            world.body_mut(1).unwrap().apply_torque(40. * Vec3::Y);
            world.step(DT).unwrap();
            close(world.body(1).unwrap().angular_velocity.y, 2.5);
            close(world.drive_reaction(id).unwrap(), 0.);
        }
        assert_eq!(s.checkpoint().unwrap(), replay.checkpoint().unwrap());
    }
}

#[test]
fn parallel_brakes_use_relative_speed_and_transfer_angular_momentum_to_the_mount() {
    for solver in SOLVERS {
        let mut s = hub(solver, Some(5.), 1.);
        let service = WHEEL.install(&mut s, 0, false).unwrap();
        let parking = WHEEL.install(&mut s, 0, true).unwrap();
        assert!(set_braking(&mut s, service, 0.5));
        assert!(set_braking(&mut s, parking, 0.25));
        s.step(DT).unwrap();
        close(s.drive_reaction(service).unwrap(), 8.);
        close(s.drive_reaction(parking).unwrap(), 4.);
        close(s.body(0).unwrap().angular_velocity.y, 5. - DT * 12. / 4.);
        close(s.body(1).unwrap().angular_velocity.y, 1. + DT * 12. / 2.);
        assert!(set_braking(&mut s, service, 0.));
        assert!(set_braking(&mut s, parking, 1.));
        s.step(DT).unwrap();
        for body in s.bodies() {
            close(body.angular_velocity.y, (5. * 4. + 1. * 2.) / 6.);
        }
    }
}

#[test]
fn rejected_installations_and_commands_preserve_state() {
    let mut s = hub(Solver::Psor, None, -5.);
    let other = Joint::spherical(0, 1, Vec3::ZERO, s.bodies()).unwrap();
    s.joints.push(other);
    let before = s.checkpoint().unwrap();
    for max_torque in [0., -1., f64::NAN, f64::INFINITY] {
        let spec = SimpleBrakeSpec {
            max_torque,
            ..WHEEL
        };
        assert!(!spec.valid());
        assert!(spec.install(&mut s, 0, false).is_none());
    }
    assert!(TRACK.install(&mut s, 0, true).is_none());
    assert!(WHEEL.install(&mut s, 1, false).is_none());
    assert!(WHEEL.install(&mut s, usize::MAX, false).is_none());
    assert_eq!(s.checkpoint().unwrap(), before);
    let id = WHEEL.install(&mut s, 0, true).unwrap();
    assert!(set_braking(&mut s, id, 0.4));
    let saved = s.checkpoint().unwrap();
    for value in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
        assert!(!set_braking(&mut s, id, value));
    }
    for invalid in [0, 1, usize::MAX] {
        assert!(brake_state(&s, invalid).is_none());
        assert!(!set_braking(&mut s, invalid, 0.3));
    }
    assert_eq!(s.checkpoint().unwrap(), saved);
}
