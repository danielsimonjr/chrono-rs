//! ChLinkMotorRotationAngle, -Speed, -Torque and ChLinkMotorLinearPosition, -Speed, -Force replayed against the compiled
//! classes (src/tests/rust/link-motor.sh): sixteen motors with every form of spindle and guide, offset and drift
//! avoidance, at nine poses over more than one turn, the last with the motor disabled. The rows hold the inputs, so this
//! file and link_motor.mjs run the same cases. Then the documented behaviour where the compiled classes differ from it.
//!
//! Tolerance, relative above one: 5e-13 (measured 7.2e-14 native and Wasm).
use chrono_rs::{
    coupled::{Guide, Spindle},
    joints::{LockBodyState, MotorKind, MotorLink},
    math::{Frame, Quat, Vec3, Wrench},
    shaft::MotorFunction,
};
use std::f64::consts::{PI, TAU};

const TOL: f64 = 5e-13;

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}
fn frame(v: &[f64]) -> Frame {
    Frame {
        position: vec3(v),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
    }
}
fn body(v: &[f64]) -> LockBodyState {
    LockBodyState {
        position: vec3(v),
        rotation: frame(v).rotation,
        velocity: vec3(&v[7..]),
        angular_velocity: vec3(&v[10..]),
        acceleration: vec3(&v[13..]),
        angular_acceleration: vec3(&v[16..]),
    }
}
fn bodies(row: &[f64]) -> [LockBodyState; 2] {
    [body(&row[3..]), body(&row[22..])]
}

/// The input row and the pose rows of each case, without the two leading fields.
fn cases() -> Vec<(Vec<f64>, Vec<Vec<f64>>)> {
    let mut out: Vec<(Vec<f64>, Vec<Vec<f64>>)> = Vec::new();
    for line in include_str!("link-motor.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        if v[0] == 0. {
            out.push((v[2..].to_vec(), Vec::new()));
        } else {
            out.last_mut().unwrap().1.push(v[2..].to_vec());
        }
    }
    assert_eq!(out.len(), 16);
    assert!(out.iter().all(|c| c.1.len() == 9));
    out
}

fn law(v: &[f64]) -> MotorFunction {
    match *v {
        [0., value, ..] => MotorFunction::Constant(value),
        [1., intercept, slope, ..] => MotorFunction::Ramp { intercept, slope },
        [_, amplitude, frequency_hz, phase, shift] => MotorFunction::Sine {
            amplitude,
            frequency_hz,
            phase,
            shift,
        },
        _ => unreachable!(),
    }
}

fn make(v: &[f64], start: [LockBodyState; 2], compiled: bool) -> MotorLink {
    let kind = MotorKind::ALL[v[0] as usize];
    let mut link = MotorLink::new(kind);
    assert_eq!(link.kind(), kind);
    assert_eq!(link.function(), MotorFunction::Constant(0.));
    let load = matches!(kind, MotorKind::RotationTorque | MotorKind::LinearForce);
    assert_eq!(link.set_offset(v[6]), !load);
    let speed = matches!(kind, MotorKind::RotationSpeed | MotorKind::LinearSpeed);
    assert_eq!(link.set_avoid_drift(v[7] == 1.), speed);
    assert!(!speed || link.avoid_drift() == (v[7] == 1.));
    assert!(link.set_function(law(&v[8..13])));
    link.set_constraint(std::array::from_fn(|i| v[1 + i] == 1.));
    assert!(link.initialize(start, true, [frame(&v[13..]), frame(&v[20..])]));
    link.set_use_tangent_stiffness(true);
    link.set_compiled_quirks(compiled);
    assert_eq!(link.compiled_quirks(), compiled);
    link
}

/// Update the motor with `row`, take the multipliers of the generator and return its result columns.
fn step(link: &mut MotorLink, k: usize, row: &[f64]) -> Vec<f64> {
    link.set_disabled(row[1] == 1.);
    let states = link.num_coords_pos_level();
    assert_eq!(link.set_hidden(row[2]), states == 1);
    link.update(row[0], bodies(row)).unwrap();
    let sign = if k.is_multiple_of(3) { -1. } else { 1. };
    let n = link.num_constraints();
    let l: Vec<f64> = (0..n).map(|j| 20. * (j as f64 + 0.5) * sign).collect();
    assert!(link.int_state_scatter_reactions(&l));
    assert_eq!(link.int_state_gather_reactions(), l);
    let load = if link.kind().is_rotation() {
        assert_eq!(link.motor_force(), None);
        link.motor_torque()
    } else {
        assert_eq!(link.motor_torque(), None);
        link.motor_force()
    };
    let mut v = vec![
        link.position(),
        link.position_dt(),
        link.position_dt2(),
        load.unwrap(),
        link.angle_wrapped().unwrap_or(0.),
        f64::from(link.num_turns().unwrap_or(0)),
        states as f64,
    ];
    for w in [link.reaction1(), link.reaction2()] {
        for u in [w.force, w.torque] {
            v.extend([u.x, u.y, u.z]);
        }
    }
    v.extend(link.int_load_residual_f(2.).concat());
    v.extend([link.hidden_load(2.), n as f64]);
    let c = link.int_load_constraint_c(2., false, 0.);
    let clamped = link.int_load_constraint_c(2., true, 0.1);
    let rate = link.int_load_constraint_ct(2.);
    for (j, violation) in link.constraint_violation()[..n].iter().enumerate() {
        let mut unit = vec![0.; n];
        unit[j] = 1.;
        v.extend([*violation, c[j], clamped[j], rate[j]]);
        v.extend(link.int_load_residual_cql(&unit, 1.).unwrap().concat());
        if !link.is_disabled() {
            assert_eq!(v[v.len() - 12..], link.jacobians()[j]);
        }
    }
    v.extend(link.load_krm(1.5).iter().flatten().flatten());
    v
}

#[test]
fn compiled_motors_match_chrono() {
    let mut worst = 0_f64;
    for (c, (input, rows)) in cases().iter().enumerate() {
        let mut link = make(input, bodies(&rows[0]), true);
        for (k, row) in rows.iter().enumerate() {
            let (got, want) = (step(&mut link, k, row), &row[41..]);
            assert_eq!(got.len(), want.len());
            for (i, (g, w)) in got.iter().zip(want).enumerate() {
                let e = (g - w).abs() / w.abs().max(1.);
                assert!(e <= TOL, "case {c} step {k} column {i}: {g} against {w}");
                worst = worst.max(e);
            }
        }
    }
    println!("worst {worst:.2e}");
    assert!(worst > 0.);
}

/// The load of a wrench given in frame `f` on a body at `b`: the force in world axes, the torque about the body center in
/// its own axes.
fn load(w: Wrench, f: Frame, b: LockBodyState) -> [f64; 6] {
    let force = f.rotation.rotate(w.force);
    let torque = f.rotation.rotate(w.torque) + (f.position - b.position).cross(force);
    let t = b.rotation.conjugate().rotate(torque);
    [force.x, force.y, force.z, t.x, t.y, t.z]
}

#[test]
fn reactions_are_the_loads_of_the_rows() {
    for (input, rows) in cases() {
        let mut link = make(&input, bodies(&rows[0]), false);
        for (k, row) in rows[..8].iter().enumerate() {
            step(&mut link, k, row);
            let l = link.int_state_gather_reactions();
            let want = link.int_load_residual_cql(&l, 1.).unwrap();
            for (i, w) in [link.reaction1(), link.reaction2()].into_iter().enumerate() {
                let got = load(w, link.frames_abs()[i], bodies(row)[i]);
                let gap = (0..6).map(|k| (got[k] - want[i][k]).abs());
                assert!(gap.fold(0., f64::max) < 1e-11);
            }
        }
    }
}

/// By default the stiffness is the derivative of the loads of the rows for every motor. The compiled matrix is wrong for
/// those that take it from ChLinkMateGeneric, when body 2 is turned.
#[test]
fn the_stiffness_is_the_derivative_of_the_loads() {
    let h = 1e-6;
    for (input, rows) in cases() {
        // Without drift avoidance the shadow frame follows the bodies, which the matrix leaves out.
        if input[7] == 0. && input[0] == 1. {
            continue;
        }
        for compiled in [false, true] {
            let mut link = make(&input, bodies(&rows[0]), compiled);
            let mut worst = 0_f64;
            for (k, row) in rows[..8].iter().enumerate() {
                step(&mut link, k, row);
                let matrix = link.load_krm(1.).unwrap();
                let l = link.int_state_gather_reactions();
                for j in 0..12 {
                    let loads = [h, -h].map(|h| {
                        let mut moved = bodies(row);
                        let axis = [Vec3::X, Vec3::Y, Vec3::Z][j % 3];
                        let b = &mut moved[j / 6];
                        if j % 6 < 3 {
                            b.position += axis * h;
                        } else {
                            b.rotation = (b.rotation * Quat::from_axis_angle(axis, h)).normalized();
                        }
                        let mut link = link.clone();
                        link.update(row[0], moved).unwrap();
                        link.int_load_residual_cql(&l, 1.).unwrap().concat()
                    });
                    for (i, r) in matrix.iter().enumerate() {
                        let d = (loads[1][i] - loads[0][i]) / (2. * h);
                        worst = worst.max((d - r[j]).abs());
                    }
                }
            }
            // A matrix without position rows has no force to turn.
            let forces = input[1] + input[2] > 0. || input[0] == 3. || input[0] == 4.;
            let wrong = compiled && input[0] > 1. && forces;
            assert_eq!(worst > 1e-6, wrong, "{} {compiled} {worst}", input[0]);
        }
    }
}

/// The derivatives of the angle or position are those of the motion of the bodies.
#[test]
fn rates_are_the_derivatives_of_the_motion() {
    let h = 1e-4;
    for (input, rows) in cases() {
        for row in &rows[..8] {
            // The motion of the bodies with constant accelerations about the state of the row.
            let at = |t: f64| {
                bodies(row).map(|b| {
                    let spin = b.angular_velocity + b.angular_acceleration * (t / 2.);
                    let turn = Quat::from_rotation_vector(spin * t).unwrap();
                    LockBodyState {
                        position: b.position + b.velocity * t + b.acceleration * (t * t / 2.),
                        rotation: (b.rotation * turn).normalized(),
                        ..b
                    }
                })
            };
            let mut link = make(&input, at(0.), false);
            link.update(row[0], at(0.)).unwrap();
            let relative = |t: f64| {
                let mut link = link.clone();
                link.update(row[0], at(t)).unwrap();
                let [f1, f2] = link.frames_abs();
                (
                    f2.rotation.conjugate().rotate(f1.position - f2.position),
                    f2.rotation.conjugate() * f1.rotation,
                )
            };
            let (a, o, b) = (relative(-h), relative(0.), relative(h));
            let (dt, dt2) = if link.kind().is_rotation() {
                // Twice the vector part of the turn from the middle pose, in the axes of frame 1.
                let turn = |q: Quat| 2. * (o.1.conjugate() * q).vector().z;
                let (p, m) = (turn(b.1), turn(a.1));
                ((p - m) / (2. * h), (p + m) / (h * h))
            } else {
                let (p, m) = (b.0.z, a.0.z);
                ((p - m) / (2. * h), (p + m - 2. * o.0.z) / (h * h))
            };
            assert!((link.position_dt() - dt).abs() < 1e-6);
            assert!((link.position_dt2() - dt2).abs() < 1e-5);
        }
    }
}

#[test]
fn angles_wrap_as_documented() {
    let mut turned = 0;
    for (input, rows) in cases() {
        let mut link = make(&input, bodies(&rows[0]), false);
        for (k, row) in rows.iter().enumerate() {
            step(&mut link, k, row);
            let Some(wrapped) = link.angle_wrapped() else {
                assert!(input[0] > 2. && link.num_turns().is_none());
                continue;
            };
            assert!(wrapped.abs() <= PI);
            let turns = (link.position() - wrapped) / TAU;
            assert!((turns - turns.round()).abs() < 1e-12);
            turned += i32::from(turns.round() != 0.);
        }
    }
    assert!(turned > 0);
}

#[test]
fn archives_and_internal_states_restore_the_motor() {
    for (input, rows) in cases() {
        for compiled in [false, true] {
            let mut link = make(&input, bodies(&rows[0]), compiled);
            for (k, row) in rows[..7].iter().enumerate() {
                step(&mut link, k, row);
            }
            let bytes = link.write_archive();
            let mut restored = MotorLink::read_archive(&bytes).unwrap();
            assert_eq!(restored, link);
            // The turns alone: a new motor at the same pose counts on from them.
            let mut fresh = make(&input, bodies(&rows[6]), compiled);
            if let Some(angle) = link.save_internal_state() {
                assert!(fresh.load_internal_state(angle));
                assert!(!fresh.load_internal_state(f64::NAN));
            } else {
                assert!(!fresh.load_internal_state(1.));
            }
            for (k, row) in rows.iter().enumerate().skip(7) {
                let want = step(&mut link, k, row);
                assert_eq!(step(&mut restored, k, row), want);
                assert_eq!(step(&mut fresh, k, row), want);
            }
            assert!(link.is_disabled() && link.load_krm(1.).is_none());
            for i in 0..bytes.len() {
                let mut bad = bytes.clone();
                bad[i] ^= 1;
                assert!(MotorLink::read_archive(&bad).is_none(), "byte {i}");
            }
        }
    }
}

/// The archive keeps the angle as loaded, before an update counts its turns, and new accelerations keep the angle.
#[test]
fn the_angle_changes_only_with_an_update() {
    let still = [LockBodyState::at_rest(Frame::IDENTITY); 2];
    let mut turn = MotorLink::new(MotorKind::RotationSpeed);
    assert!(turn.initialize(still, true, [Frame::IDENTITY; 2]));
    assert!(turn.load_internal_state(5.));
    let restored = MotorLink::read_archive(&turn.write_archive()).unwrap();
    assert_eq!(restored.position(), 5.);
    let mut spinning = still;
    spinning[0].rotation = Quat::from_axis_angle(Vec3::Z, 0.4);
    spinning[0].angular_velocity = Vec3::Z * 3.;
    turn.int_state_scatter_acceleration(spinning).unwrap();
    assert_eq!((turn.position(), turn.position_dt()), (5., 3.));
}

/// New velocities and accelerations reach the rates of every motor by default. The compiled linear motors keep those of the
/// last update (ChLinkMotorLinearSpeed.cpp, `IntStateScatterAcceleration`; the other two have no such function).
#[test]
fn a_solve_gives_new_rates() {
    let still = [LockBodyState::at_rest(Frame::IDENTITY); 2];
    let mut moved = still;
    moved[0].velocity = Vec3::Z * 3.;
    moved[0].angular_velocity = Vec3::Z * 3.;
    moved[0].acceleration = Vec3::Z * 4.;
    moved[0].angular_acceleration = Vec3::Z * 4.;
    for kind in MotorKind::ALL {
        for compiled in [false, true] {
            let mut link = MotorLink::new(kind);
            link.set_compiled_quirks(compiled);
            assert!(link.set_function(MotorFunction::Constant(2.)));
            link.update(0., still).unwrap();
            link.int_state_scatter_acceleration(moved).unwrap();
            let kept = compiled && !kind.is_rotation();
            let want = if kept { (0., 0.) } else { (3., 4.) };
            assert_eq!((link.position_dt(), link.position_dt2()), want, "{kind:?}");
            let speed = matches!(kind, MotorKind::RotationSpeed | MotorKind::LinearSpeed);
            assert_eq!(link.hidden_rate(), if speed { 2. } else { 0. });
        }
    }
}

#[test]
fn settings_and_named_constraints() {
    let still = [LockBodyState::at_rest(Frame::IDENTITY); 2];
    let mut turn = MotorLink::new(MotorKind::RotationSpeed);
    assert_eq!(turn.constraint(), [true; 5]);
    assert!(turn.avoid_drift() && !turn.is_disabled() && !turn.compiled_quirks());
    assert!(!turn.set_guide_constraint(Guide::Free));
    for (spindle, held) in [
        (Spindle::Free, [false; 5]),
        (Spindle::Revolute, [true; 5]),
        (Spindle::Cylindrical, [true, true, false, true, true]),
        (Spindle::Oldham, [false, false, false, true, true]),
    ] {
        assert!(turn.set_spindle_constraint(spindle));
        assert_eq!(turn.constraint(), held);
        let rows = held.iter().filter(|on| **on).count() + 1;
        assert_eq!(turn.num_constraints(), rows);
    }
    let mut slide = MotorLink::new(MotorKind::LinearForce);
    assert!(!slide.set_spindle_constraint(Spindle::Free));
    for (guide, held) in [
        (Guide::Free, [false; 5]),
        (Guide::Prismatic, [true; 5]),
        (Guide::Spherical, [true, true, false, false, false]),
    ] {
        assert!(slide.set_guide_constraint(guide));
        assert_eq!(slide.constraint(), held);
        assert_eq!(
            slide.num_constraints(),
            held.iter().filter(|on| **on).count()
        );
    }
    // The hidden variable of a speed motor gains the speed, and its rate is the speed.
    assert!(turn.set_function(MotorFunction::Constant(2.)));
    turn.update(0., still).unwrap();
    assert!(turn.advance(0.25) && !slide.advance(0.25));
    assert_eq!((turn.hidden(), turn.hidden_rate()), (0.5, 0.));
    // The solve gives new rates without a new angle.
    let mut spun = still;
    spun[0].angular_velocity = Vec3::Z * 3.;
    spun[0].angular_acceleration = Vec3::Z * 4.;
    turn.int_state_scatter_acceleration(spun).unwrap();
    assert_eq!((turn.position_dt(), turn.position_dt2()), (3., 4.));
    assert_eq!((turn.position(), turn.hidden_rate()), (0., 2.));
    turn.set_offset(0.25);
    assert_eq!(turn.offset(), 0.25);
}

#[test]
fn rejected_input_leaves_the_motor_unchanged() {
    let still = [LockBodyState::at_rest(Frame::IDENTITY); 2];
    let mut nan = still[0];
    nan.acceleration.y = f64::NAN;
    let mut skewed = Frame::IDENTITY;
    skewed.rotation.w = 2.;
    for (input, rows) in cases() {
        let mut link = make(&input, bodies(&rows[0]), false);
        step(&mut link, 1, &rows[1]);
        let before = link.clone();
        assert!(!link.set_function(MotorFunction::Constant(f64::NAN)));
        assert!(!link.set_offset(f64::INFINITY) && !link.set_hidden(f64::NAN));
        assert!(!link.advance(f64::NAN));
        assert!(link.update(f64::NAN, still).is_none());
        assert!(link.update(0., [still[0], nan]).is_none());
        assert!(link
            .int_state_scatter_acceleration([nan, still[0]])
            .is_none());
        assert!(!link.initialize([nan, still[0]], true, [Frame::IDENTITY; 2]));
        assert!(!link.initialize(still, false, [Frame::IDENTITY, skewed]));
        assert!(!link.int_state_scatter_reactions(&[0.; 7]));
        assert!(link.int_load_residual_cql(&[0.; 7], 1.).is_none());
        assert_eq!(link, before);
        // A law that leaves the numbers later.
        assert!(link.set_function(MotorFunction::Ramp {
            intercept: 0.,
            slope: 1e300
        }));
        let before = link.clone();
        assert!(link.update(1e10, still).is_none() && link == before);
    }
}
