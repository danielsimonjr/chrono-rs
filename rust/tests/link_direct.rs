//! ChLinkRevolute, ChLinkRevoluteSpherical, ChLinkRevoluteTranslational and ChLinkUniversal replayed against the
//! compiled classes (src/tests/rust/link-direct.sh): the three forms of `Initialize` of each and eight poses, the last with the
//! joint disabled. The rows hold the inputs, so this file and link_direct.mjs run the same cases. Then the documented
//! behaviour where the compiled classes differ from it.
//!
//! Tolerance, relative above one: 1e-13 (measured 4.3e-14, native and Wasm, in the torque of a reaction near 100 N·m).
use chrono_rs::{
    chrono_archive::DistanceArchive,
    joints::{DirectLink, DirectPoints, DirectType, Mode},
    math::{Frame, Quat, Vec3, Wrench},
};
use std::f64::consts::FRAC_PI_2;

const TOL: f64 = 1e-13;
const KINDS: [DirectType; 4] = [
    DirectType::Revolute,
    DirectType::RevoluteSpherical,
    DirectType::RevoluteTranslational,
    DirectType::Universal,
];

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
    let mut out: Vec<(Vec<f64>, Vec<Vec<f64>>)> = Vec::new();
    for line in include_str!("link-direct.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        if v[0] == 0. {
            out.push((v[2..].to_vec(), Vec::new()));
        } else if v[0] == 1. {
            out.last_mut().unwrap().1.push(v[2..].to_vec());
        }
    }
    assert_eq!(out.len(), 12);
    assert!(out.iter().all(|c| c.1.len() == 8));
    out
}

fn make(v: &[f64], start: [Frame; 2], compiled: bool) -> DirectLink {
    let (kind, f) = (KINDS[v[0] as usize], [frame(&v[4..]), frame(&v[11..])]);
    let (local, distance) = (v[1] == 1., (v[2] == 0.).then_some(v[3]));
    let mut link = if v[1] == 0. {
        DirectLink::from_frame(kind, start, f[0], v[3])
    } else if matches!(kind, DirectType::Revolute | DirectType::Universal) {
        DirectLink::from_frames(kind, start, local, f)
    } else {
        let points = DirectPoints {
            points: f.map(|f| f.position),
            axis: f[0].rotation.rotate(Vec3::Z) * 2.,
            guides: [Vec3::X, Vec3::Y].map(|v| f[1].rotation.rotate(v) * 2.),
            distance,
        };
        DirectLink::from_points(kind, start, local, points)
    }
    .unwrap();
    link.set_compiled_quirks(compiled);
    assert_eq!(link.compiled_quirks(), compiled);
    link
}

fn multipliers(link: &DirectLink, k: usize) -> Vec<f64> {
    let sign = if k.is_multiple_of(3) { -1. } else { 1. };
    (0..link.num_constraints_bilateral())
        .map(|j| 20. * (j as f64 + 0.5) * sign)
        .collect()
}

/// Update the joint with `row`, take the multipliers of the generator and return its result columns.
fn step(link: &mut DirectLink, row: &[f64]) -> Vec<f64> {
    link.set_disabled(row[1] == 1.);
    link.update(bodies(row)).unwrap();
    let l = multipliers(link, row[0] as usize);
    assert!(link.int_state_scatter_reactions(&l));
    let mut v = vec![
        link.num_constraints_bilateral() as f64,
        link.num_affected_coords() as f64,
    ];
    let ([r1, r2], [a1, a2]) = (link.frames_rel(), link.frames_abs());
    for f in [r1, r2, a1, a2, link.visual_model_frame()] {
        let (p, q) = (f.position, f.rotation);
        v.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    }
    let put = |v: &mut Vec<f64>, u: Vec3| v.extend([u.x, u.y, u.z]);
    for w in [link.reaction1(), link.reaction2()] {
        put(&mut v, w.force);
        put(&mut v, w.torque);
    }
    let points = matches!(
        link.kind(),
        DirectType::RevoluteSpherical | DirectType::RevoluteTranslational
    );
    let slider = link.kind() == DirectType::RevoluteTranslational;
    let or_zero = |on: bool, u: Vec3| if on { u } else { Vec3::ZERO };
    v.push(link.imposed_distance());
    v.push(if points { link.current_distance() } else { 0. });
    let ([p1, p2], [x2, y2]) = (link.points_abs(), link.guides_abs());
    for u in [p1, p2, link.axis_abs()] {
        put(&mut v, or_zero(points, u));
    }
    for u in [x2, y2] {
        put(&mut v, or_zero(slider, u));
    }
    let mut c = link.int_load_constraint_c(2., false, 0.);
    let mut clamped = link.int_load_constraint_c(2., true, 0.1);
    c.resize(l.len(), 0.);
    clamped.resize(l.len(), 0.);
    for (j, violation) in link.constraint_violation().into_iter().enumerate() {
        let mut unit = vec![0.; l.len()];
        unit[j] = 1.;
        v.extend([violation, c[j], clamped[j]]);
        v.extend(link.int_load_residual_cql(&unit, 1.).unwrap().concat());
    }
    v
}

#[test]
fn compiled_joints_match_chrono() {
    let mut worst = 0_f64;
    for (c, (input, rows)) in cases().iter().enumerate() {
        let mut link = make(input, bodies(&rows[0]), true);
        for (k, row) in rows.iter().enumerate() {
            let (got, want) = (step(&mut link, row), &row[16..]);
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

/// `ChLinkDistance()` against the compiled class.
#[test]
fn a_distance_link_starts_blank() {
    let line = include_str!("link-direct.csv").lines().last().unwrap();
    let want: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
    let a = DistanceArchive::default();
    let mut got = vec![2., f64::from(a.tag), a.time];
    got.extend([a.disabled, a.valid, a.broken].map(f64::from));
    got.extend(a.local.iter().flat_map(|p| [p.x, p.y, p.z]));
    got.extend([a.length, f64::from(u8::from(a.mode != Mode::Rod))]);
    assert_eq!(got, want);
    assert!(a.name.is_empty());
    // Not a link of an archive until it has bodies and a length.
    assert!(a.to_json().is_none());
    let ready = DistanceArchive {
        body_ids: [1, 2],
        length: 1.,
        ..a
    };
    assert_eq!(
        DistanceArchive::from_json(&ready.to_json().unwrap()),
        Some(ready)
    );
}

/// A disabled joint has no loads. The compiled joints of points do not test `IsActive` in `IntLoadResidual_CqL`.
#[test]
fn a_disabled_joint_has_no_loads() {
    for (input, rows) in cases() {
        for compiled in [false, true] {
            let mut link = make(&input, bodies(&rows[0]), compiled);
            let l = multipliers(&link, 1);
            let on = link.int_load_residual_cql(&l, 1.).unwrap();
            link.set_disabled(true);
            let off = link.int_load_residual_cql(&l, 1.).unwrap();
            let points = matches!(
                link.kind(),
                DirectType::RevoluteSpherical | DirectType::RevoluteTranslational
            );
            let want = if compiled && points { on } else { [[0.; 6]; 2] };
            assert_eq!(off, want, "{:?} {compiled}", link.kind());
        }
    }
}

/// The load of a wrench given in frame `f` on a body at `b`: the force in world axes, the torque about the body center in
/// its own axes.
fn load(w: Wrench, f: Frame, b: Frame) -> [f64; 6] {
    let force = f.rotation.rotate(w.force);
    let torque = f.rotation.rotate(w.torque) + (f.position - b.position).cross(force);
    let t = b.rotation.conjugate().rotate(torque);
    [force.x, force.y, force.z, t.x, t.y, t.z]
}

/// By default GetReaction1 is the load of the rows on body 1 and GetReaction2 its opposite on body 2, for every joint; the
/// compiled revolute-translational joint gives zero.
#[test]
fn reactions_are_the_loads_of_the_rows() {
    for (input, rows) in cases() {
        // A joint that holds: the frame form, at its first pose moved as one body.
        if input[1] != 0. {
            continue;
        }
        let start = bodies(&rows[0]);
        for compiled in [false, true] {
            let mut link = make(&input, start, compiled);
            let motion = Frame::new(
                Vec3::new(0.3, -1., 2.),
                Quat::from_axis_angle(Vec3::new(0.6, 0., 0.8), 1.3),
            );
            let moved = start.map(|b| motion * b);
            link.update(moved).unwrap();
            assert!(link.constraint_violation().iter().all(|c| c.abs() < 1e-14));
            let l = multipliers(&link, 1);
            assert!(link.int_state_scatter_reactions(&l));
            assert_eq!(link.int_state_gather_reactions(), l);
            let rows = link.int_load_residual_cql(&l, 1.).unwrap();
            let scaled = link.int_load_residual_cql(&l, -2.5).unwrap().concat();
            let gap = |(a, b): (&f64, f64)| (a + 2.5 * b).abs() < 1e-12;
            assert!(scaled.iter().zip(rows.concat()).all(gap));
            let frames = link.frames_abs();
            for (i, w) in [link.reaction1(), link.reaction2()].into_iter().enumerate() {
                if compiled && link.kind() == DirectType::RevoluteTranslational {
                    assert_eq!((w.force.norm(), w.torque.norm()), (0., 0.));
                    continue;
                }
                // The compiled plane row of a revolute-spherical joint turns body 1 the wrong way.
                let wrong = compiled && i == 0 && link.kind() == DirectType::RevoluteSpherical;
                let got = load(w, frames[i], moved[i]);
                let gap = (0..6)
                    .map(|k| (got[k] - rows[i][k]).abs())
                    .fold(0., f64::max);
                assert_eq!(gap > 1e-12, wrong, "{:?} {i}: {gap}", link.kind());
            }
        }
    }
}

/// The Jacobians of the default joints are the derivatives of their violations.
#[test]
fn jacobians_are_the_derivatives_of_the_violations() {
    let h = 1e-6;
    for (input, rows) in cases() {
        let mut link = make(&input, bodies(&rows[0]), false);
        for row in &rows[..7] {
            let start = bodies(row);
            link.update(start).unwrap();
            let jac = link.jacobians();
            assert_eq!(jac.len(), link.num_constraints_bilateral());
            for i in 0..12 {
                let c = [h, -h].map(|h| {
                    let mut moved = start;
                    let axis = [Vec3::X, Vec3::Y, Vec3::Z][i % 3];
                    let b = &mut moved[i / 6];
                    if i % 6 < 3 {
                        b.position += axis * h;
                    } else {
                        b.rotation = (b.rotation * Quat::from_axis_angle(axis, h)).normalized();
                    }
                    let mut link = link.clone();
                    link.update(moved).unwrap();
                    link.constraint_violation()
                });
                for (r, j) in jac.iter().enumerate() {
                    let d = (c[0][r] - c[1][r]) / (2. * h);
                    // Measured 3.6e-10: rounding over the difference step.
                    assert!(
                        (d - j[i]).abs() < 3e-9,
                        "{:?} {r} {i}: {d} {}",
                        link.kind(),
                        j[i]
                    );
                }
            }
        }
    }
}

/// By default a link frame is a rotation also when the violated joint does not hold its axes perpendicular.
#[test]
fn link_frames_are_rotations() {
    let mut skewed = 0;
    for (input, rows) in cases() {
        for row in &rows {
            for compiled in [false, true] {
                let link = make(&input, bodies(row), compiled);
                for f in link.frames_rel() {
                    let e = (f.rotation.norm() - 1.).abs();
                    assert!(compiled || e < 1e-14);
                    skewed += usize::from(e > 1e-3);
                }
            }
        }
    }
    assert!(skewed > 0);
}

#[test]
fn getters_give_the_geometry_of_the_constructors() {
    let still = [Frame::IDENTITY; 2];
    let turned = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::X, FRAC_PI_2));
    for kind in KINDS {
        let link = DirectLink::from_frame(kind, still, turned, 0.5).unwrap();
        assert_eq!((link.kind(), link.is_disabled()), (kind, false));
        assert!(!link.compiled_quirks());
        assert!((link.axis_rel() + Vec3::Y).norm() < 1e-15);
        assert!((link.axis_abs() + Vec3::Y).norm() < 1e-15);
        let slides = matches!(
            kind,
            DirectType::RevoluteSpherical | DirectType::RevoluteTranslational
        );
        let span = if slides { 0.5 } else { 0. };
        assert_eq!(link.imposed_distance(), span);
        assert!((link.current_distance() - span).abs() < 1e-15);
        assert_eq!(link.points_rel(), [Vec3::X, Vec3::X * (1. + span)]);
        let [x, y] = link.guides_abs();
        assert!((x - Vec3::X).norm() + (y - Vec3::Z).norm() < 1e-15);
        assert_eq!(link.int_state_gather_reactions().iter().sum::<f64>(), 0.);
    }
}

#[test]
fn archives_restore_the_joint() {
    for (input, rows) in cases() {
        for compiled in [false, true] {
            let mut link = make(&input, bodies(&rows[0]), compiled);
            for row in &rows[..4] {
                step(&mut link, row);
            }
            let bytes = link.write_archive();
            let mut restored = DirectLink::read_archive(&bytes).unwrap();
            assert_eq!(restored, link);
            for row in &rows[4..] {
                assert_eq!(step(&mut restored, row), step(&mut link, row));
            }
            assert!(link.is_disabled() && link.int_state_gather_reactions().is_empty());
            let off = link.write_archive();
            assert!(DirectLink::read_archive(&off).unwrap().is_disabled());
            for i in 0..bytes.len() {
                let mut bad = bytes.clone();
                bad[i] ^= 1;
                assert!(DirectLink::read_archive(&bad).is_none(), "byte {i}");
            }
        }
    }
}

#[test]
fn rejected_input_leaves_the_joint_unchanged() {
    let good = [Frame::IDENTITY; 2];
    let bad_frames = [
        Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.),
        },
        Frame {
            position: Vec3::new(f64::NAN, 0., 0.),
            rotation: Quat::IDENTITY,
        },
    ];
    let points = DirectPoints {
        points: [Vec3::ZERO, Vec3::X],
        axis: Vec3::Z,
        guides: [Vec3::X, Vec3::Y],
        distance: None,
    };
    for kind in KINDS {
        let slides = matches!(
            kind,
            DirectType::RevoluteSpherical | DirectType::RevoluteTranslational
        );
        for bad in bad_frames {
            assert!(DirectLink::from_frame(kind, good, bad, 1.).is_none());
            assert!(DirectLink::from_frame(kind, [good[0], bad], good[0], 1.).is_none());
            assert!(DirectLink::from_frames(kind, good, true, [good[0], bad]).is_none());
            assert!(DirectLink::from_points(kind, [bad, good[0]], true, points).is_none());
        }
        assert_eq!(
            DirectLink::from_frames(kind, good, true, good).is_none(),
            slides
        );
        assert_eq!(
            DirectLink::from_points(kind, good, true, points).is_some(),
            slides
        );
        assert_eq!(
            DirectLink::from_frame(kind, good, good[0], f64::NAN).is_none(),
            slides
        );
        if slides {
            for bad in [
                DirectPoints {
                    axis: Vec3::ZERO,
                    ..points
                },
                DirectPoints {
                    points: [Vec3::ZERO, Vec3::X * f64::INFINITY],
                    ..points
                },
                DirectPoints {
                    distance: Some(f64::NAN),
                    ..points
                },
            ] {
                assert!(DirectLink::from_points(kind, good, false, bad).is_none());
            }
        }
        let mut link = DirectLink::from_frame(kind, good, good[0], 1.).unwrap();
        let l = multipliers(&link, 1);
        assert!(link.int_state_scatter_reactions(&l));
        let before = link.clone();
        for bad in bad_frames {
            assert!(link.update([bad, good[0]]).is_none());
        }
        assert!(!link.int_state_scatter_reactions(&l[1..]));
        assert!(!link.int_state_scatter_reactions(&vec![f64::NAN; l.len()]));
        assert!(link.int_load_residual_cql(&l[1..], 1.).is_none());
        if kind == DirectType::RevoluteSpherical {
            // The ball on the pivot: the connector has no direction.
            let mut met = good;
            met[1].position = -Vec3::X;
            assert!(link.update(met).is_none());
            assert!(DirectLink::from_frame(kind, good, good[0], 0.).is_none());
        }
        assert_eq!(link, before);
    }
    let flat = DirectPoints {
        guides: [Vec3::X, Vec3::ZERO],
        ..points
    };
    assert!(DirectLink::from_points(DirectType::RevoluteTranslational, good, true, flat).is_none());
}
