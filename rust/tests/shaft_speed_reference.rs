//! ChShaftsMotorSpeed auxiliary state on a rotating gearbox housing.
//! Regenerate with src/tests/rust/shaft-speed-reference.sh.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::{
        checkpoint::{load, save_train, Train},
        MotorFunction, MotorMode, Shaft, SpeedReference,
    },
    solver::ChronoPsor,
};

fn train() -> Train {
    let mut t = Train {
        shafts: vec![
            Shaft {
                inertia: 2.,
                angle: 0.25,
                ..Shaft::default()
            },
            Shaft {
                inertia: 0.5,
                angle: -0.125,
                ..Shaft::default()
            },
        ],
        ..Train::default()
    };
    assert_eq!(
        t.add_driven_motor(
            0,
            1,
            MotorMode::Speed,
            MotorFunction::Ramp {
                intercept: 2.,
                slope: -16.
            }
        ),
        Some(0)
    );
    t
}

#[test]
fn commanded_phase_is_independent_of_gearbox_and_measured_motion() {
    let mut t = train();
    let mut w = System::new(Vec3::ZERO);
    w.joint_solver = Solver::ChronoPsor;
    assert!(w.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 6,
        omega: 0.75,
        ..Default::default()
    }));
    let mut housing = Body::new(3., Vec3::ZERO).unwrap();
    housing.inertia = Vec3::new(2., 3., 4.);
    housing.orientation = Quat::new(0.8, 0., 0.6, 0.);
    w.add_body(housing);
    let mut c = Couplings::default();
    let gear = c
        .add(
            Coupling::Gearbox {
                a: 0,
                b: 1,
                body: 0,
                ratio: -0.75,
                axis: Vec3::Z,
                output_axis: Some(Vec3::X),
            },
            &w,
            &t,
        )
        .unwrap();
    let mut rows = include_str!("shaft-speed-reference.csv").lines();
    for n in 1..=48 {
        let row = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse::<f64>().unwrap())
            .collect::<Vec<_>>();
        assert_eq!(row.len(), 37);
        assert_eq!(row[0], n as f64);
        let dt = row[1];
        t.shafts[0].torque = row[4];
        t.shafts[1].torque = row[5];
        assert!(t.set_motor_avoid_drift(0, row[2] != 0.));
        assert!(t.set_motor_offset(0, row[3]));
        if n == 33 {
            assert!(t.set_motor_function(0, MotorFunction::Constant(1.25)));
        }
        if n == 9 {
            assert!(t.set_motor_reference(0, 0.0625, -3.));
        }
        if n == 36 {
            assert!(t.set_motor_reference(0, -0.125, 1.5));
        }
        let before = c.checkpoint(&w, &t).unwrap();
        let r = t.motor_reference(0, dt).unwrap();
        assert_eq!(before, c.checkpoint(&w, &t).unwrap());
        (c, w, t) = Couplings::restore(&before).unwrap();
        assert_eq!(t.motor_reference(0, dt), Some(r));
        let old = t.shafts.clone();
        c.step_warm(&mut w, &mut t, dt).unwrap();
        let m = t.driven_motor_state(0).unwrap();
        let next = t.motor_reference(0, dt).unwrap();
        let b = w.body(0).unwrap();
        let q = b.orientation;
        let v = b.angular_velocity;
        let (input, output, truss) = c.gearbox_reactions(gear).unwrap();
        let got = [
            r.phase,
            r.rate,
            r.command,
            SpeedReference::MASS,
            r.increment,
            r.next_phase,
            r.correction,
            -r.command,
            m.time,
            next.phase,
            next.rate,
            m.integrated.unwrap(),
            m.angle,
            m.speed,
            m.load,
            t.shafts[0].angle,
            t.shafts[0].speed,
            t.shafts[1].angle,
            t.shafts[1].speed,
            q.w,
            q.x,
            q.y,
            q.z,
            v.x,
            v.y,
            v.z,
            input,
            output,
            truss.x,
            truss.y,
            truss.z,
        ];
        for (i, (x, y)) in got.iter().zip(&row[6..]).enumerate() {
            assert!((x - y).abs() < 1e-10, "step {n} col {}: {x} vs {y}", i + 6);
        }
        assert_eq!(next.phase, r.next_phase);
        assert_eq!(next.rate, r.next_rate);
        assert!((r.target + row[12] + row[13]).abs() < 1e-10);
        for (i, reaction) in [input + m.load, output - m.load].into_iter().enumerate() {
            let impulse = dt * (old[i].torque + reaction);
            assert!((old[i].inertia * (t.shafts[i].speed - old[i].speed) - impulse).abs() < 1e-10);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn old_records_and_invalid_reference_edits() {
    let mut t = train();
    let old = save_train(&t).unwrap();
    assert_eq!(old[12 + 4 + 2 * 33 + 4], 12);
    let restored = load(&old).unwrap();
    assert_eq!(restored.motor_reference(0, 0.125).unwrap().rate, 0.);
    assert_eq!(save_train(&restored).unwrap(), old);
    assert!(t.set_motor_reference(0, 0., -1.));
    assert_eq!(save_train(&t).unwrap().len(), old.len() + 8);
    assert!(t.set_motor_reference(0, 0., 0.));
    assert_eq!(save_train(&t).unwrap(), old);
    let p = t
        .add_driven_motor(0, 1, MotorMode::Position, MotorFunction::Constant(0.))
        .unwrap();
    let before = save_train(&t).unwrap();
    assert!(!t.set_motor_reference(p, 1., 2.));
    assert!(!t.set_motor_reference(0, f64::NAN, 1.));
    assert!(!t.set_motor_reference(0, 1., f64::INFINITY));
    assert!(t.motor_reference(p, 0.125).is_none());
    assert!(t.motor_reference(0, 0.).is_none());
    assert!(t.motor_reference(0, f64::NAN).is_none());
    assert_eq!(save_train(&t).unwrap(), before);
}

#[test]
fn auxiliary_rate_uses_the_scattered_phase_difference() {
    let mut t = train();
    let phase = 2f64.powi(54);
    let dt = 1. / 128.;
    assert!(t.set_motor_reference(0, phase, 7.));
    let r = t.motor_reference(0, dt).unwrap();
    assert_eq!(r.command, 2.);
    // The phase increment is smaller than an ulp at this magnitude.
    assert_eq!(r.next_phase, phase);
    assert_eq!(r.next_rate, 0.);
    assert_eq!(r.correction, -0.6);
    t.step(dt).unwrap();
    assert_eq!(t.motor_reference(0, dt).unwrap().rate, 0.);
}
