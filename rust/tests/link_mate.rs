//! ChLinkMateGeneric, ChLinkMateRevolute and ChLinkMotionImposed replayed against the compiled classes
//! (src/tests/rust/link-mate.sh): every form of `Initialize`, flipped hinges and imposed motions in the four angle
//! sequences at eight poses, the last with the joint disabled. The rows hold the inputs, so this file and link_mate.mjs run
//! the same cases. Then the documented behaviour where the compiled classes differ from it.
//!
//! Tolerance, relative above one: 5e-13 (measured 6.4e-14 in a native build, in the stiffness).
use chrono_rs::{
    joints::{MateLink, MotionLaws},
    math::{Frame, Quat, Vec3, Wrench},
    rotation::AngleSequence,
    shaft::MotorFunction,
};

const TOL: f64 = 5e-13;

fn frame(v: &[f64]) -> Frame {
    Frame {
        position: Vec3::new(v[0], v[1], v[2]),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
    }
}
fn bodies(row: &[f64]) -> [Frame; 2] {
    [frame(&row[2..]), frame(&row[9..])]
}

/// The input row and the pose rows of each case, without the two leading fields.
fn cases() -> Vec<(Vec<f64>, Vec<Vec<f64>>)> {
    read_cases(include_str!("link-mate.csv"), 12)
}

fn read_cases(text: &str, count: usize) -> Vec<(Vec<f64>, Vec<Vec<f64>>)> {
    let mut out: Vec<(Vec<f64>, Vec<Vec<f64>>)> = Vec::new();
    for line in text.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        if v[0] == 0. {
            out.push((v[2..].to_vec(), Vec::new()));
        } else {
            out.last_mut().unwrap().1.push(v[2..].to_vec());
        }
    }
    assert_eq!(out.len(), count);
    assert!(out.iter().all(|c| c.1.len() == 8));
    out
}

fn laws(v: &[f64]) -> MotionLaws {
    let law = |i: usize| match v[1 + 5 * i..6 + 5 * i] {
        [0., v, ..] => MotorFunction::Constant(v),
        [1., intercept, slope, ..] => MotorFunction::Ramp { intercept, slope },
        [_, amplitude, frequency_hz, phase, shift] => MotorFunction::Sine {
            amplitude,
            frequency_hz,
            phase,
            shift,
        },
        _ => unreachable!(),
    };
    MotionLaws {
        position: [law(0), law(1), law(2)],
        angles: [law(3), law(4), law(5)],
        sequence: [
            AngleSequence::EulerZxz,
            AngleSequence::CardanZxy,
            AngleSequence::CardanZyx,
            AngleSequence::CardanXyz,
        ][v[0] as usize],
    }
}

fn make(v: &[f64], start: [Frame; 2], compiled: bool) -> MateLink {
    let mask = std::array::from_fn(|i| v[1 + i] == 1.);
    let (form, flip, f) = (v[7], v[8], [frame(&v[9..]), frame(&v[16..])]);
    let mut link = match v[0] as u32 {
        // ChLinkMateFix holds every movement.
        0 if mask == [true; 6] => MateLink::fix(),
        0 => MateLink::new(mask),
        1 => MateLink::revolute(),
        _ => MateLink::motion_imposed(laws(&v[23..])).unwrap(),
    };
    assert_eq!(link.constrained_coords(), mask);
    link.set_flipped(flip == 1.);
    let ok = match form as u32 {
        0 => link.initialize_frames(start, false, [f[0]; 2]),
        1 | 2 => link.initialize_frames(start, form == 1., f),
        _ => {
            let z = f.map(|f| f.rotation.rotate(Vec3::Z) * 2.);
            link.initialize_points(start, form == 3., f.map(|f| f.position), z)
        }
    };
    assert!(ok);
    link.set_flipped(flip != 0.);
    assert_eq!(link.is_flipped(), flip != 0.);
    link.set_use_tangent_stiffness(true);
    link.set_compiled_quirks(compiled);
    assert_eq!(link.compiled_quirks(), compiled);
    link
}

fn multipliers(link: &MateLink, k: usize) -> Vec<f64> {
    let sign = if k.is_multiple_of(3) { -1. } else { 1. };
    (0..link.num_constraints())
        .map(|j| 20. * (j as f64 + 0.5) * sign)
        .collect()
}

/// Update the joint with `row`, take the multipliers of the generator and return its result columns.
fn step(link: &mut MateLink, k: usize, row: &[f64]) -> Vec<f64> {
    link.set_disabled(row[1] == 1.);
    link.update(row[0], bodies(row)).unwrap();
    let l = multipliers(link, k);
    assert!(link.int_state_scatter_reactions(&l));
    assert_eq!(link.int_state_gather_reactions(), l);
    let mut v = vec![l.len() as f64];
    let ([r1, r2], [a1, a2]) = (link.frames_rel(), link.frames_abs());
    for f in [r1, r2, a1, a2, link.visual_model_frame(), link.frame_m2()] {
        let (p, q) = (f.position, f.rotation);
        v.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    }
    for w in [link.reaction1(), link.reaction2()] {
        for u in [w.force, w.torque] {
            v.extend([u.x, u.y, u.z]);
        }
    }
    let c = link.int_load_constraint_c(2., false, 0.);
    let clamped = link.int_load_constraint_c(2., true, 0.1);
    let rate = link.int_load_constraint_ct(2.);
    for (j, violation) in link.constraint_violation()[..l.len()].iter().enumerate() {
        let mut unit = vec![0.; l.len()];
        unit[j] = 1.;
        v.extend([*violation, c[j], clamped[j], rate[j]]);
        v.extend(link.int_load_residual_cql(&unit, 1.).unwrap().concat());
    }
    v.extend(link.load_krm(1.5).iter().flatten().flatten());
    v
}

#[test]
fn compiled_mates_match_chrono() {
    let mut worst = 0_f64;
    let archived = read_cases(include_str!("link-mate-archive.csv"), 4);
    for (c, (input, rows)) in cases().into_iter().chain(archived).enumerate() {
        // Generic mates still require the compiled stiffness convention.
        // Imposed links use the old reaction arm only in the archived cases.
        let mut link = make(&input, bodies(&rows[0]), input[0] != 2. || c >= 12);
        for (k, row) in rows.iter().enumerate() {
            let (got, want) = (step(&mut link, k, row), &row[16..]);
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
fn load(w: Wrench, f: Frame, b: Frame) -> [f64; 6] {
    let force = f.rotation.rotate(w.force);
    let torque = f.rotation.rotate(w.torque) + (f.position - b.position).cross(force);
    let t = b.rotation.conjugate().rotate(torque);
    [force.x, force.y, force.z, t.x, t.y, t.z]
}

/// By default the reactions are the loads of the rows on both bodies, at every pose. Pre-#671 imposed reactions
/// include an extra torque from the original marker offset.
#[test]
fn reactions_are_the_loads_of_the_rows() {
    for (input, rows) in cases() {
        for compiled in [false, true] {
            let mut link = make(&input, bodies(&rows[0]), compiled);
            let mut worst = 0_f64;
            for (k, row) in rows[..7].iter().enumerate() {
                step(&mut link, k, row);
                let l = link.int_state_gather_reactions();
                let want = link.int_load_residual_cql(&l, 1.).unwrap();
                let scaled = link.int_load_residual_cql(&l, -2.5).unwrap().concat();
                let gap = |(a, b): (&f64, f64)| (a + 2.5 * b).abs() < 1e-11;
                assert!(scaled.iter().zip(want.concat()).all(gap));
                for (i, w) in [link.reaction1(), link.reaction2()].into_iter().enumerate() {
                    let got = load(w, link.frames_abs()[i], bodies(row)[i]);
                    let gap = (0..6).map(|k| (got[k] - want[i][k]).abs());
                    worst = worst.max(gap.fold(0., f64::max));
                }
            }
            let wrong = compiled && input[0] == 2.;
            assert_eq!(worst > 1e-11, wrong, "{} {worst}", input[0]);
        }
    }
}

/// By default the stiffness is the derivative of the loads of the rows, for every joint. The compiled matrix of a mate is
/// not, when body 2 is turned.
#[test]
fn the_stiffness_is_the_derivative_of_the_loads() {
    let h = 1e-6;
    for (input, rows) in cases() {
        for compiled in [false, true] {
            let mut link = make(&input, bodies(&rows[0]), compiled);
            let mut worst = 0_f64;
            for (k, row) in rows[..7].iter().enumerate() {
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
            // Measured 1.6e-7: rounding of loads near 100 N over the difference step.
            let wrong = compiled && input[0] != 2.;
            assert_eq!(worst > 1e-6, wrong, "{} {compiled} {worst}", input[0]);
        }
    }
}

/// ChLinkMate.h, `SetFlipped`: a flipped mate holds the two axes opposed. By default every form of `Initialize` keeps the
/// choice; the compiled forms with frames lose it, though `IsFlipped` stays true.
#[test]
fn a_flipped_mate_holds_opposed_axes_after_initialize() {
    let still = [Frame::IDENTITY; 2];
    let half = Frame::new(Vec3::ZERO, Quat::new(0., 0., 1., 0.));
    for relative in [false, true] {
        for compiled in [false, true] {
            let mut link = MateLink::revolute();
            link.set_compiled_quirks(compiled);
            link.set_flipped(true);
            assert!(link.initialize_frames(still, relative, [Frame::IDENTITY, half]));
            assert!(link.is_flipped());
            let [a, b] = link.frames_abs().map(|f| f.rotation.rotate(Vec3::Z));
            // The frames are given with opposed axes: the default turns frame 1, so they agree.
            assert_eq!(a.dot(b), if compiled { -1. } else { 1. });
            assert!(link.initialize_points(still, relative, [Vec3::ZERO; 2], [Vec3::Z; 2]));
            let [a, b] = link.frames_abs().map(|f| f.rotation.rotate(Vec3::Z));
            assert_eq!(a.dot(b), -1.);
        }
    }
}

#[test]
fn archives_restore_the_joint() {
    for (input, rows) in cases() {
        for compiled in [false, true] {
            let mut link = make(&input, bodies(&rows[0]), compiled);
            for (k, row) in rows[..4].iter().enumerate() {
                step(&mut link, k, row);
            }
            let bytes = link.write_archive();
            let mut restored = MateLink::read_archive(&bytes).unwrap();
            assert_eq!(restored, link);
            assert_eq!(restored.laws().is_some(), input[0] == 2.);
            for (k, row) in rows.iter().enumerate().skip(4) {
                assert_eq!(step(&mut restored, k, row), step(&mut link, k, row));
            }
            assert!(link.is_disabled() && link.load_krm(1.).is_none());
            assert_eq!(link.reaction2(), Wrench::default());
            for i in 0..bytes.len() {
                let mut bad = bytes.clone();
                bad[i] ^= 1;
                assert!(MateLink::read_archive(&bad).is_none(), "byte {i}");
            }
        }
    }
}

#[test]
fn settings_and_rejected_input() {
    let still = [Frame::IDENTITY; 2];
    let mut link = MateLink::motion_imposed(MotionLaws::default()).unwrap();
    assert_eq!(link.laws(), Some(MotionLaws::default()));
    assert_eq!((link.num_constraints(), link.is_flipped()), (6, false));
    assert!(!link.is_disabled() && !link.compiled_quirks() && !link.use_tangent_stiffness());
    let lift = MotionLaws {
        position: [0., 0., 2.].map(MotorFunction::Constant),
        ..MotionLaws::default()
    };
    assert!(link.set_laws(lift));
    link.update(0., still).unwrap();
    assert_eq!(link.frame_m2().position, Vec3::Z * 2.);
    assert_eq!(link.constraint_violation(), [0., 0., -2., 0., 0., 0.]);
    link.set_constrained_coords([false, false, true, false, false, true]);
    assert_eq!(link.constraint_violation(), [-2., 0.]);
    assert!(link.int_state_scatter_reactions(&[3., 4.]));
    assert!(link.load_krm(1.).is_none());

    let before = link.clone();
    let bad = MotionLaws {
        position: [f64::NAN, 0., 0.].map(MotorFunction::Constant),
        ..lift
    };
    assert!(!link.set_laws(bad) && MateLink::motion_imposed(bad).is_none());
    // A ramp that leaves the numbers later.
    let mut steep = link.clone();
    assert!(steep.set_laws(MotionLaws {
        position: [MotorFunction::Ramp {
            intercept: 0.,
            slope: 1e300
        }; 3],
        ..lift
    }));
    let kept = steep.clone();
    assert!(steep.update(1e10, still).is_none() && steep == kept);
    let turned = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(2., 0., 0., 0.),
    };
    let far = Frame {
        position: Vec3::X * f64::INFINITY,
        rotation: Quat::IDENTITY,
    };
    for f in [turned, far] {
        assert!(link.update(0., [f, still[0]]).is_none());
        assert!(!link.initialize_frames(still, true, [still[0], f]));
        assert!(!link.initialize_frames([f, still[0]], false, still));
        assert!(!link.initialize_points([f, still[0]], true, [Vec3::X; 2], [Vec3::Z; 2]));
    }
    assert!(link.update(f64::NAN, still).is_none());
    let nan = Vec3::X * f64::NAN;
    assert!(!link.initialize_points(still, true, [Vec3::X; 2], [Vec3::Z, nan]));
    assert!(!link.initialize_points(still, false, [Vec3::X, nan], [Vec3::Z; 2]));
    assert!(!link.int_state_scatter_reactions(&[1.]));
    assert!(!link.int_state_scatter_reactions(&[1., f64::NAN]));
    assert!(link.int_load_residual_cql(&[1.], 1.).is_none());
    assert_eq!(link, before);
}
