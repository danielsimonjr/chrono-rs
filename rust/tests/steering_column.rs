//! Pitman arm with a steering column of shafts: closed forms, checkpoints and refused inputs. The replay against
//! HMMWV_PitmanArmShafts is in steering_replay.rs.
use chrono_rs::{
    coupled::Couplings,
    hmmwv::pitman_arm_shafts,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::{checkpoint::Train, MotorFunction, MotorMode, SetpointState, Shaft},
    steering::{ColumnSpec, PitmanColumn, PitmanSpec},
};

const DT: f64 = 1e-3;

/// A chassis with its axis of the arm 30 degrees from the vertical, without gravity.
fn chassis() -> (System, usize) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut body = Body::new(2000., Vec3::new(1., -2., 3.)).unwrap();
    body.orientation = Quat::from_axis_angle(Vec3::X, 30_f64.to_radians());
    body.fixed = true;
    let id = world.add_body(body);
    (world, id)
}

struct Stand {
    world: System,
    train: Train,
    links: Couplings,
    column: PitmanColumn,
}

fn install(spec: (PitmanSpec, ColumnSpec)) -> Stand {
    let (mut world, id) = chassis();
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let systems = (&mut world, &mut train, &mut links);
    let column = spec.1.install(&spec.0, systems, id, Frame::IDENTITY);
    Stand {
        world,
        train,
        links,
        column: column.unwrap(),
    }
}

impl Stand {
    fn step(&mut self, input: f64) {
        assert!(self.column.set_steering(&mut self.train, input));
        self.links
            .step(&mut self.world, &mut self.train, DT)
            .unwrap();
    }

    /// Angle of the arm about the hinge axis of the chassis.
    fn arm(&self, start: Quat) -> f64 {
        let turn = self.world.bodies()[self.column.arm].orientation * start.conjugate();
        let axis = self.world.bodies()[0].orientation.rotate(Vec3::Z);
        2. * turn.vector().dot(axis).atan2(turn.w)
    }
}

#[test]
fn the_arm_turns_with_its_shaft_on_a_tilted_chassis() {
    // The motor adds the rate of the setpoint to a correction of at most 0.6 rad/s. A rigid column turns the arm by the
    // angle of the motor over the ratio.
    let mut s = install(pitman_arm_shafts(true).unwrap());
    let start = s.world.bodies()[s.column.arm].orientation;
    let (mut angle, mut last) = (0., None);
    for k in 1..=60 {
        let input = f64::from(k.min(40)) / 80.;
        s.step(input);
        let target = -s.column.full_lock * input;
        let rate = last.map_or(0., |t| (target - t) / DT);
        angle += rate * DT - ((angle - target) / DT).clamp(-0.6, 0.6) * DT;
        last = Some(target);
        let [_, c1, a1, a] = s.column.shafts.map(|id| s.train.shafts[id].angle);
        assert!((c1 - angle).abs() < 1e-9 && (a1 - angle).abs() < 1e-9);
        assert!((a - angle / 26.).abs() < 1e-10);
        assert!((s.arm(start) - angle / 26.).abs() < 1e-10, "step {k}");
    }
    assert!((angle.to_degrees() + 390.).abs() < 10.);
}

#[test]
fn a_compliant_column_twists_by_the_torque_over_its_stiffness() {
    // A constant torque T about the hinge gives the arm the static angle T / (k ratio^2), after the damping of implicit Euler.
    let (arm, mut column) = pitman_arm_shafts(false).unwrap();
    assert!((column.stiffness.unwrap() - 114.591_559_026_164_65).abs() < 1e-12);
    column.inertia = 1e-4;
    let mut s = install((arm, column));
    let start = s.world.bodies()[s.column.arm].orientation;
    let axis = s.world.bodies()[0].orientation.rotate(Vec3::Z);
    let torque = 500.;
    let (mut sum, mut n) = (0., 0.);
    for k in 0..4000 {
        s.world
            .body_mut(s.column.arm)
            .unwrap()
            .apply_torque(torque * axis);
        s.step(0.);
        if k >= 2000 {
            sum += s.arm(start);
            n += 1.;
        }
    }
    let expected = torque / (column.stiffness.unwrap() * 26. * 26.);
    assert!((sum / n / expected - 1.).abs() < 0.02, "{}", sum / n);
}

#[test]
fn a_checkpoint_continues_the_setpoint_history() {
    let mut a = install(pitman_arm_shafts(false).unwrap());
    for k in 1..=10 {
        a.step(0.01 * f64::from(k));
    }
    let bytes = a.links.checkpoint(&a.world, &a.train).unwrap();
    let (links, world, train) = Couplings::restore(&bytes).unwrap();
    let mut b = Stand {
        world,
        train,
        links,
        column: a.column,
    };
    let motor = a.train.driven_motor_state(a.column.motor).unwrap();
    // The rate of the last command, over the difference of the summed times since the one before it, as
    // ChFunctionSetpoint::SetSetpoint takes it.
    let MotorFunction::Setpoint(state) = motor.function else {
        unreachable!()
    };
    let held = a.column.full_lock * (0.01 * 10.);
    assert!((state.since() - DT).abs() <= 1e-15);
    let rate = (held - a.column.full_lock * (0.01 * 9.)) / state.since();
    let law = MotorFunction::Setpoint(SetpointState {
        value: held,
        rate,
        updated: Some(held),
        ..state
    });
    assert_eq!(motor.function, law);
    assert_eq!(motor.command, [held, rate]);
    for k in 11..=20 {
        a.step(0.01 * f64::from(k));
        b.step(0.01 * f64::from(k));
        assert_eq!(
            a.links.checkpoint(&a.world, &a.train).unwrap(),
            b.links.checkpoint(&b.world, &b.train).unwrap()
        );
    }
}

#[test]
fn bad_columns_and_commands_change_nothing() {
    let (arm, column) = pitman_arm_shafts(false).unwrap();
    let (mut world, id) = chassis();
    let (mut train, mut links) = (Train::default(), Couplings::default());
    for bad in [
        ColumnSpec {
            ratio: 0.,
            ..column
        },
        ColumnSpec {
            ratio: f64::NAN,
            ..column
        },
        ColumnSpec {
            inertia: 0.,
            ..column
        },
        ColumnSpec {
            inertia: f64::INFINITY,
            ..column
        },
        ColumnSpec {
            stiffness: Some(-1.),
            ..column
        },
        ColumnSpec {
            stiffness: Some(f64::NAN),
            ..column
        },
    ] {
        let systems = (&mut world, &mut train, &mut links);
        assert!(bad.install(&arm, systems, id, Frame::IDENTITY).is_none());
    }
    let systems = (&mut world, &mut train, &mut links);
    assert!(column.install(&arm, systems, 7, Frame::IDENTITY).is_none());
    assert_eq!(
        (world.bodies().len(), world.joints.len(), train.links.len()),
        (1, 0, 0)
    );

    let mut s = install((arm, column));
    for input in [1.0000001, -1.1, f64::NAN] {
        assert!(!s.column.set_steering(&mut s.train, input));
    }
    assert!(!s.train.set_motor_setpoint(s.column.motor, f64::INFINITY));
    // Only a motor with a setpoint takes one.
    assert!(!s.train.set_motor_setpoint(s.column.gear, 1.));
    assert!(!s.train.set_motor_setpoint(99, 1.));
    let shaft = Shaft {
        inertia: 1.,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    };
    let mut other = Train::default();
    other.shafts.extend([shaft; 2]);
    let law = MotorFunction::Constant(0.);
    let motor = other.add_driven_motor(0, 1, MotorMode::Position, law);
    assert!(!other.set_motor_setpoint(motor.unwrap(), 1.));
    for (rate, clock, updated) in [
        (f64::NAN, 0., None),
        (0., -1., None),
        (0., f64::NAN, None),
        (0., 0., Some(f64::INFINITY)),
    ] {
        let law = MotorFunction::Setpoint(SetpointState {
            value: 0.,
            rate,
            clock,
            last_x: 0.,
            updated,
        });
        assert!(other
            .add_driven_motor(0, 1, MotorMode::Position, law)
            .is_none());
    }
}
