//! The lock joints replayed against the historical C++ build 47d2a9b0d1 (src/tests/rust/link-lock-law.sh): the pulley,
//! the gear with rigid and compliant teeth, the pin with clearance and the brake, 20 updates in each of 13 cases. The
//! rows hold the inputs, so this file and link_lock_law.mjs run the same cases. Then the documented behaviour where the
//! compiled classes differ from it.
//!
//! Tolerance, relative above one: 9e-12 (measured 9.6e-13, native and Wasm, in the bevel gear, whose radius divides by
//! the sine of the shaft angle and whose stiffness multiplies the residual by 5e3).
use chrono_rs::{
    joints::{
        BrakeMode, GearSpec, LinkLock, LinkLockBrake, LinkLockClearance, LinkLockGear,
        LinkLockPulley, LockBodyState, LockForceDof, LockLimitDof,
    },
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

const TOL: f64 = 9e-12;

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
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
        velocity: vec3(&v[7..]),
        angular_velocity: vec3(&v[10..]),
        acceleration: vec3(&v[13..]),
        angular_acceleration: vec3(&v[16..]),
    }
}

/// The input row and the update rows of each case, without the two leading fields.
fn cases() -> Vec<(Vec<f64>, Vec<Vec<f64>>)> {
    let mut out: Vec<(Vec<f64>, Vec<Vec<f64>>)> = Vec::new();
    for line in include_str!("link-lock-law.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        if v[0] == 0. {
            out.push((v[2..].to_vec(), Vec::new()));
        } else {
            out.last_mut().unwrap().1.push(v[2..].to_vec());
        }
    }
    assert_eq!(out.len(), 13);
    assert!(out.iter().all(|c| c.1.len() == 20));
    out
}

#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
enum Law {
    Pulley(LinkLockPulley),
    Gear(LinkLockGear),
    Clearance(LinkLockClearance),
    Brake(LinkLockBrake),
}
use Law::*;

impl Law {
    fn link(&self) -> &LinkLock {
        match self {
            Pulley(l) => l.link(),
            Gear(l) => l.link(),
            Clearance(l) => l.link(),
            Brake(l) => l.link(),
        }
    }
    fn link_mut(&mut self) -> &mut LinkLock {
        match self {
            Pulley(l) => l.link_mut(),
            Gear(l) => l.link_mut(),
            Clearance(l) => l.link_mut(),
            Brake(l) => l.link_mut(),
        }
    }
    fn update(&mut self, t: f64, [a, b]: &[LockBodyState; 2], visual: bool) -> Option<()> {
        match self {
            Pulley(l) => l.update(t, a, b, visual),
            Gear(l) => l.update(t, a, b, visual),
            Clearance(l) => l.update(t, a, b),
            Brake(l) => l.update(t, a, b),
        }
    }
    fn write_archive(&self) -> Vec<u8> {
        match self {
            Pulley(l) => l.write_archive(),
            Gear(l) => l.write_archive(),
            Clearance(l) => l.write_archive(),
            Brake(l) => l.write_archive(),
        }
    }
    fn read_archive(&self, b: &[u8]) -> Option<Self> {
        Some(match self {
            Pulley(_) => Pulley(LinkLockPulley::read_archive(b)?),
            Gear(_) => Gear(LinkLockGear::read_archive(b)?),
            Clearance(_) => Clearance(LinkLockClearance::read_archive(b)?),
            Brake(_) => Brake(LinkLockBrake::read_archive(b)?),
        })
    }
}

fn bodies(row: &[f64]) -> [LockBodyState; 2] {
    [body(&row[4..]), body(&row[23..])]
}

/// The joint of input row `v` at the bodies of its first update.
fn make(v: &[f64], start: &[LockBodyState; 2], compiled: bool) -> Law {
    let (s, [b1, b2]) = (&v[2..10], start);
    let (f1, f2) = (frame(&v[10..]), frame(&v[17..]));
    let mut law = match v[0] as u32 {
        0 => {
            let mut p = LinkLockPulley::new();
            assert!(p.set_radius1(s[0]) && p.set_radius2(s[1]) && p.set_phase(s[2]));
            p.set_enforce_phase(s[3] == 1.);
            assert!(p.set_frame_shaft(0, f1) && p.set_frame_shaft(1, f2));
            if s[4] == 1. {
                let l = p.link_mut().limit_y();
                l.set_active(true);
                assert!(l.set_max(0.4) && l.set_min(-0.3));
            }
            Pulley(p)
        }
        1 => {
            let mut g = LinkLockGear::new();
            assert!(g.set_spec(GearSpec {
                ratio: s[0],
                pressure_angle: s[1],
                helix_angle: s[2],
                epicyclic: s[3] == 1.,
                enforce_phase: s[4] != 0.,
                phase: s[5],
                automatic_phase: s[4] == 2.,
            }));
            if s[0] == 1.5 {
                assert!(g.set_transmission_ratio_teeth(30., 20.));
            }
            match s[6] as u32 {
                1 => assert!(g.set_teeth_compliant(true, s[7], 30.)),
                2 => assert!(g.set_teeth_damping(30.) && g.set_teeth_stiffness_tangential(s[7])),
                _ => (),
            }
            assert!(g.set_frame_shaft(0, f1) && g.set_frame_shaft(1, f2));
            Gear(g)
        }
        2 => {
            let mut c = LinkLockClearance::new();
            assert!(c.set_clearance(s[0]) && c.set_friction(s[1]));
            assert!(c.set_restitution(s[2]) && c.set_diameter(s[3]));
            if s[4] == 1. {
                c.link_mut()
                    .build_link_mask([true, false, false, false, true, true, false]);
            }
            Clearance(c)
        }
        _ => {
            let mut b = LinkLockBrake::new();
            assert!(b.set_brake_torque(s[0]) && b.set_sticking_coeff(s[1]));
            let mut dof = LockForceDof::Rz;
            if s[2] == 1. {
                b.set_brake_mode(BrakeMode::TranslateX);
                dof = LockForceDof::X;
            }
            if s[3] != 0. {
                let f = b.link_mut().force_mut(dof);
                f.set_active(true);
                assert!(f.set_spring_coefficient(s[3]));
            }
            Brake(b)
        }
    };
    law.link_mut().set_compiled_quirks(compiled);
    let (f1, f2) = if v[0] < 2. {
        (Frame::IDENTITY, Frame::IDENTITY)
    } else {
        (f1, f2)
    };
    assert!(law.link_mut().initialize_frames(b1, b2, false, f1, f2));
    law
}

fn multipliers(law: &Law, k: usize) -> Vec<f64> {
    let sign = if k.is_multiple_of(3) { -1. } else { 1. };
    (0..law.link().num_constraints())
        .map(|j| 20. * (j as f64 + 0.5) * sign)
        .collect()
}

/// Update the joint with `row`, take the multipliers of the generator and return its result columns.
fn step(law: &mut Law, row: &[f64]) -> Vec<f64> {
    let (k, pair) = (row[0] as usize, bodies(row));
    let [b1, b2] = &pair;
    if let Brake(b) = law {
        if (row[3] == 1.) != b.link().is_disabled() {
            b.set_disabled(row[3] == 1.);
        }
    }
    law.update(row[1], &pair, row[2] == 1.).unwrap();
    let l = multipliers(law, k);
    let (f, cql, c) = match &*law {
        Gear(g) => (
            g.int_load_residual_f(1.5, b1, b2),
            g.int_load_residual_cql(&l, 0.5, b1, b2).unwrap(),
            g.int_load_constraint_c(2., false, 0.),
        ),
        law => {
            let link = law.link();
            (
                link.int_load_residual_f(1.5, b1, b2),
                link.int_load_residual_cql(&l, 0.5, b1, b2).unwrap(),
                link.int_load_constraint_c(2., false, 0.),
            )
        }
    };
    assert!(law.link_mut().int_state_scatter_reactions(&l));
    let link = law.link();
    let s = link.lock_state();
    let mut v = vec![link.num_constraints() as f64];
    let put = |v: &mut Vec<f64>, u: Vec3| v.extend([u.x, u.y, u.z]);
    let put_frame = |v: &mut Vec<f64>, f: Frame| {
        let (p, q) = (f.position, f.rotation);
        v.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    };
    put(&mut v, s.rel_m.pos);
    put(&mut v, s.rel_m_dt.pos);
    v.push(s.c.first().copied().unwrap_or(0.));
    v.push(s.c_dt.first().copied().unwrap_or(0.));
    v.extend(s.cqw1.first().copied().unwrap_or([0.; 6]));
    v.extend(s.cqw2.first().copied().unwrap_or([0.; 6]));
    put(&mut v, s.c_force);
    put(&mut v, s.c_torque);
    for m in link.marker_frames() {
        put_frame(&mut v, m);
    }
    // The generator writes zeros for a class without imposed coordinates.
    put(&mut v, s.delta_c.pos);
    v.push(s.delta_c_dtdt.pos.x);
    v.extend(f.concat());
    v.extend(cql.concat());
    v.push(c.first().copied().unwrap_or(0.));
    let (force, torque) = link.reaction2();
    put(&mut v, force);
    put(&mut v, torque);
    let axes = |v: &mut Vec<f64>, shafts: [Frame; 2]| {
        for f in shafts {
            put(v, f.rotation.rotate(Vec3::Z));
        }
        for f in shafts {
            put(v, f.position);
        }
    };
    match law {
        Pulley(p) => {
            v.extend([p.transmission_ratio(), p.shafts_distance()]);
            for u in [p.belt_up(), p.belt_bottom()].concat() {
                put(&mut v, u);
            }
            axes(&mut v, p.shafts_abs(b1, b2));
            v.extend(p.save_internal_state());
        }
        Gear(g) => {
            v.extend([
                g.spec().ratio,
                g.contact_force(),
                g.load_krm(0.7, 0.3).unwrap(),
                g.teeth_stiffness(),
                g.teeth_damping(),
            ]);
            axes(&mut v, g.shafts_abs(b1, b2));
            v.extend(g.save_internal_state());
        }
        Clearance(c) => {
            v.extend([
                c.eccentricity(),
                c.axis_angular_location(),
                c.rotation_angle(),
            ]);
            put(&mut v, c.contact_pos_abs());
            put(&mut v, c.contact_normal_abs());
            put(&mut v, c.contact_force_abs());
            v.extend([
                c.contact_force_normal(),
                c.contact_force_tangential(),
                c.contact_speed_tangential(),
            ]);
        }
        Brake(b) => v.extend([f64::from(b.last_direction()), f64::from(b.must_stick())]),
    }
    v
}

fn compare(got: &[f64], want: &[f64], what: &str) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}");
    let mut worst = 0_f64;
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        let e = (g - w).abs() / w.abs().max(1.);
        assert!(e <= TOL, "{what} column {i}: {g} against {w}");
        worst = worst.max(e);
    }
    worst
}

#[test]
fn compiled_laws_match_chrono() {
    let mut worst = 0_f64;
    for (c, (input, rows)) in cases().iter().enumerate() {
        // The C++ subclass in case 2 keeps the imposed length and updates the
        // belt even without VISUAL_ASSETS. The other cases use historical behavior.
        if c == 2 {
            assert_eq!(rows.iter().filter(|r| r[2] == 0.).count(), 5);
            assert_eq!(input[1], 1.);
        }
        let mut law = make(input, &bodies(&rows[0]), input[1] == 0.);
        for (k, row) in rows.iter().enumerate() {
            let got = step(&mut law, row);
            worst = worst.max(compare(&got, &row[42..], &format!("case {c} step {k}")));
        }
    }
    println!("worst {worst:.2e}");
    assert!(worst > 0.);
}

/// By default the pulley holds the belt length: the residual is the phase correction alone, zero without a phase, where
/// the historical compiled residual was the whole belt length.
#[test]
fn the_pulley_holds_its_belt_length() {
    for (input, rows) in &cases()[..2] {
        let start = bodies(&rows[0]);
        let mut held = make(input, &start, false);
        for row in rows.iter().filter(|r| r[2] == 1.) {
            step(&mut held, row);
            let Pulley(p) = &held else { unreachable!() };
            let ([a1, a2], c) = (p.rotations(), p.link().constraint_violation()[0]);
            let mut delta = a1 - p.phase() - a2 / p.transmission_ratio();
            if delta > PI {
                delta -= TAU;
            }
            let want = if p.enforce_phase() {
                delta.clamp(-FRAC_PI_4, FRAC_PI_4) * p.radius1()
            } else {
                0.
            };
            assert!((c - want).abs() < 1e-14, "{c} {want}");
            assert!(row[42 + 7] < -0.5);
        }
        // The belt speeds of the two pulleys enter the row with their radii: shafts through the body centers.
        let Pulley(p) = &mut held else { unreachable!() };
        assert!(p.set_frame_shaft(0, Frame::IDENTITY) && p.set_frame_shaft(1, Frame::IDENTITY));
        let [b1, b2] = bodies(&rows[0]);
        p.update(0., &b1, &b2, true).unwrap();
        let [r1, r2] = [p.link().cqw1()[0], p.link().cqw2()[0]];
        assert!((r1[5] + p.radius1()).abs() < 1e-14 && (r2[5] - p.radius2()).abs() < 1e-14);
    }
}

// A first physics update places the teeth, then solver trials hold the local frames (#788).
#[test]
fn gear_places_the_teeth_before_the_first_solve() {
    let [mut a, mut b] = [Frame::IDENTITY; 2].map(LockBodyState::at_rest);
    b.position = Vec3::X * 0.6;
    let mut gear = LinkLockGear::new();
    assert!(gear.link_mut().initialize(&a, &b, Frame::IDENTITY));
    assert!(gear.set_spec(GearSpec {
        phase: 0.125,
        enforce_phase: true,
        automatic_phase: true,
        ..GearSpec::default()
    }));
    gear.update(0., &a, &b, false).unwrap();
    assert_eq!(gear.radii(), [0.3; 2]);
    assert_eq!(gear.spec().phase, 0.);
    assert!(!gear.spec().automatic_phase);
    let markers = gear.link().marker_frames();
    a.rotation = Quat::from_axis_angle(Vec3::Z, 0.2);
    gear.update(0.001, &a, &b, false).unwrap();
    assert_eq!(gear.link().marker_frames(), markers);
    assert_eq!(gear.rotations(), [0.; 2]);
    gear.update(0.001, &a, &b, true).unwrap();
    assert!((gear.rotations()[0] + 0.2).abs() < 1e-12);
}

// Same two archived tooth laws as LinkLimits.GearArchivePreservesToothLaw (#785).
#[test]
fn gear_archive_preserves_tooth_law() {
    let [a, mut b] = [Frame::IDENTITY; 2].map(LockBodyState::at_rest);
    b.position = Vec3::X * 0.6;
    for (soft, stiffness, damping) in [(true, 43210., 12.5), (false, 5700., 8.)] {
        let mut gear = LinkLockGear::new();
        assert!(gear.link_mut().initialize(&a, &b, Frame::IDENTITY));
        assert!(gear.set_teeth_compliant(true, stiffness, damping));
        if !soft {
            gear.set_teeth_rigid();
        }
        assert!(gear.set_spec(GearSpec {
            phase: -0.3,
            enforce_phase: soft,
            ..GearSpec::default()
        }));
        let mut saved = LinkLockGear::read_archive(&gear.write_archive()).unwrap();
        assert_eq!(saved.is_teeth_compliant(), soft);
        assert_eq!(saved.teeth_stiffness(), stiffness);
        assert_eq!(saved.teeth_damping(), damping);
        assert_eq!(saved.spec().enforce_phase, soft);
        saved.update(0., &a, &b, true).unwrap();
        let gap = if soft { 0.3 * 0.3_f64.sin() } else { 0. };
        assert!((saved.link().constraint_violation()[0] - gap).abs() < 1e-12);
        assert!((saved.contact_force() - stiffness * gap).abs() < 1e-8);
    }
}

/// A phase error above half a turn is corrected the short way round.
#[test]
fn the_phase_correction_takes_the_short_way() {
    let [b1, mut b2] = [Frame::IDENTITY; 2].map(LockBodyState::at_rest);
    b2.position = Vec3::X * 2.;
    for (phase, turn) in [(-3., 1.), (-4., -1.)] {
        let mut p = LinkLockPulley::new();
        assert!(p.set_radius1(0.4) && p.set_radius2(0.4) && p.set_phase(phase));
        p.set_enforce_phase(true);
        assert!(p.link_mut().initialize(&b1, &b2, Frame::IDENTITY));
        assert!(p.set_frame_shaft(0, Frame::IDENTITY) && p.set_frame_shaft(1, Frame::IDENTITY));
        p.update(0., &b1, &b2, true).unwrap();
        let [a1, a2] = p.rotations();
        assert!((a1 - a2).abs() < 1e-15);
        let c = p.link().constraint_violation()[0];
        assert!((c - turn * FRAC_PI_4 * 0.4).abs() < 1e-14, "{phase} {c}");
    }
}

/// The phase correction of the pulley and of the gear does not depend on full turns in the phase. The compiled classes take
/// a full turn off a phase error above half a turn only, so an error below minus half a turn is corrected the long way.
#[test]
fn a_phase_error_of_either_sign_takes_the_short_way() {
    let [b1, mut b2] = [Frame::IDENTITY; 2].map(LockBodyState::at_rest);
    b2.position = Vec3::X * 2.;
    let pulley = |phase: f64, compiled: bool| {
        let mut p = LinkLockPulley::new();
        assert!(p.set_radius1(0.4) && p.set_radius2(0.4) && p.set_phase(phase));
        p.set_enforce_phase(true);
        assert!(p.link_mut().initialize(&b1, &b2, Frame::IDENTITY));
        p.link_mut().set_compiled_quirks(compiled);
        p.update(0., &b1, &b2, true).unwrap();
        // Physics-only updates recompute the belt, including the phase correction.
        if compiled {
            assert_eq!(p.save_internal_state()[15], 0.);
        }
        p.link_mut().set_compiled_quirks(false);
        p.update(0., &b1, &b2, false).unwrap();
        // The imposed X position after the belt length of 2 m.
        -2. - p.save_internal_state()[15]
    };
    let gear = |phase: f64, compiled: bool| {
        let mut g = LinkLockGear::new();
        let spec = GearSpec {
            enforce_phase: true,
            phase,
            ..GearSpec::default()
        };
        assert!(g.set_spec(spec) && g.link_mut().initialize(&b1, &b2, Frame::IDENTITY));
        g.link_mut().set_compiled_quirks(compiled);
        g.update(0., &b1, &b2, true).unwrap();
        // Equal pitch circles touch halfway.
        assert!((g.contact_point() - Vec3::X).norm() < 1e-14);
        assert!(g.radii().iter().all(|r| (r - 1.).abs() < 1e-14));
        g.link().marker_frames()[0].position.y
    };
    let sine = FRAC_PI_4.sin();
    // The phase error is minus the phase: -4 rad is 2.28 rad the short way.
    for (phase, want) in [(4., 1.), (-4., -1.), (4. - TAU, 1.), (4. + TAU, 1.)] {
        assert!((pulley(phase, false) - want * FRAC_PI_4 * 0.4).abs() < 1e-14);
        assert!((gear(phase, false) - want * sine).abs() < 1e-14, "{phase}");
    }
    assert!((gear(4., true) + sine).abs() < 1e-14 && (gear(-4., true) + sine).abs() < 1e-14);
    for phase in [4., -4.] {
        assert_eq!(pulley(phase, true), pulley(phase, false));
    }
}

#[test]
fn setters_and_getters_of_the_laws_agree() {
    let mut p = LinkLockPulley::default();
    assert_eq!(
        (p.radius1(), p.radius2(), p.transmission_ratio()),
        (1., 1., 1.)
    );
    assert!(p.set_radius1(0.3) && p.set_radius2(0.6) && p.set_phase(-0.2));
    p.set_enforce_phase(true);
    assert_eq!(
        (p.radius1(), p.radius2(), p.transmission_ratio()),
        (0.3, 0.6, 0.5)
    );
    assert_eq!((p.phase(), p.enforce_phase()), (-0.2, true));
    let shaft = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::Y, 0.2));
    assert!(p.set_frame_shaft(1, shaft));
    assert_eq!(p.frame_shafts(), [Frame::IDENTITY, shaft]);

    let mut g = LinkLockGear::default();
    assert_eq!(
        (g.spec(), g.is_teeth_compliant()),
        (GearSpec::default(), false)
    );
    assert_eq!((g.teeth_stiffness(), g.teeth_damping()), (1e4, 1.));
    assert!(g.set_transmission_ratio_teeth(-10., 40.));
    assert_eq!((g.spec().ratio, g.spec().enforce_phase), (0.25, false));
    // Every setter of the teeth enforces the phase, even the one that keeps them rigid.
    assert!(g.set_teeth_compliant(false, 7., 8.));
    assert!(g.spec().enforce_phase && !g.is_teeth_compliant());
    assert!(g.set_teeth_stiffness(9.) && g.is_teeth_compliant());
    assert_eq!((g.teeth_stiffness(), g.teeth_damping()), (9., 8.));
    assert_eq!(g.load_krm(2., 3.), Some(1. / 42.));
    assert_eq!(g.load_krm(0., 0.), None);
    g.set_teeth_rigid();
    assert_eq!(
        (g.is_teeth_compliant(), g.load_krm(0., 0.)),
        (false, Some(0.))
    );
    assert!(g.set_teeth_damping(2.) && g.is_teeth_compliant());
    assert!(g.set_frame_shaft(0, shaft));
    assert_eq!(g.frame_shafts(), [shaft, Frame::IDENTITY]);

    let mut c = LinkLockClearance::default();
    let get = |c: &LinkLockClearance| [c.clearance(), c.friction(), c.restitution(), c.diameter()];
    assert_eq!(get(&c), [0.1, 0., 0.9, 0.8]);
    assert_eq!(
        (c.contact_pos_abs(), c.contact_normal_abs()),
        (Vec3::ZERO, Vec3::X)
    );
    assert!(c.set_clearance(0.2) && c.set_friction(0.4));
    assert!(c.link_mut().limit_x().set_spring_coefficient_max(123.));
    assert!(c.set_restitution(0.5) && c.set_diameter(0.7));
    assert_eq!(get(&c), [0.2, 0.4, 0.5, 0.7]);
    let limit = c.link().limit(LockLimitDof::X).unwrap();
    assert_eq!((limit.max(), limit.spring_coefficient_max()), (0.2, 123.));
    assert!(c.supports_checkpoint());

    let mut b = LinkLockBrake::default();
    assert_eq!((b.brake_torque(), b.sticking_coeff()), (0., 1.1));
    assert_eq!((b.brake_mode(), b.is_stuck()), (BrakeMode::Rotation, false));
    assert!(b.set_brake_torque(3.) && b.set_sticking_coeff(2.));
    b.set_brake_mode(BrakeMode::TranslateX);
    assert_eq!((b.brake_torque(), b.sticking_coeff()), (3., 2.));
    assert_eq!(b.brake_mode(), BrakeMode::TranslateX);
}

#[test]
fn reset_rotations_starts_the_turns_again() {
    for (input, rows) in [&cases()[1], &cases()[4]] {
        let mut law = make(input, &bodies(&rows[0]), true);
        for row in &rows[..11] {
            step(&mut law, row);
        }
        let before = match &mut law {
            Pulley(p) => {
                let r = p.rotations();
                p.reset_rotations();
                assert_eq!(p.rotations(), [0.; 2]);
                r
            }
            Gear(g) => {
                let r = g.rotations();
                g.reset_rotations();
                assert_eq!(g.rotations(), [0.; 2]);
                r
            }
            _ => unreachable!(),
        };
        // The same pose again: the same angle in the half turn about zero.
        step(&mut law, &rows[10]);
        let after = match &law {
            Pulley(p) => p.rotations(),
            Gear(g) => g.rotations(),
            _ => unreachable!(),
        };
        assert!(before[0].abs() > PI);
        for (a, b) in after.iter().zip(before) {
            assert!(a.abs() <= PI);
            let turns = (b - a) / TAU;
            assert!((turns - turns.round()).abs() < 1e-12, "{a} {b}");
        }
    }
}

/// By default a pin on the wall feels Coulomb friction against its sliding; the historical class gives none, because the X
/// row of its mask is free.
#[test]
fn friction_acts_on_the_wall_of_the_clearance() {
    let hole = LockBodyState::at_rest(Frame::IDENTITY);
    let mut pin = LockBodyState::at_rest(Frame::new(Vec3::new(0.1, 0., 0.), Quat::IDENTITY));
    pin.velocity = Vec3::new(0., 2., 0.);
    for compiled in [false, true] {
        let mut c = LinkLockClearance::new();
        assert!(c.set_friction(0.3) && c.set_diameter(0.4));
        c.link_mut().set_compiled_quirks(compiled);
        assert!(c.link_mut().initialize_frames(
            &pin,
            &hole,
            true,
            Frame::IDENTITY,
            Frame::IDENTITY
        ));
        c.update(0., &pin, &hole).unwrap();
        // The rows E1, E2 and the lower and upper stop of X: the upper one presses with 50 N.
        assert_eq!(c.link().num_constraints(), 4);
        assert!(c.link_mut().int_state_scatter_reactions(&[0., 0., 0., 50.]));
        c.update(0., &pin, &hole).unwrap();
        assert!((c.contact_pos_abs() - Vec3::new(0.3, 0., 0.)).norm() < 1e-15);
        assert_eq!(c.eccentricity(), 0.1);
        let [f1, f2] = c.link().int_load_residual_f(1., &pin, &hole);
        if compiled {
            assert_eq!((f1, f2), ([0.; 6], [0.; 6]));
            assert_eq!(c.contact_force_tangential(), 0.);
            assert_eq!(c.contact_speed_tangential(), 0.);
        } else {
            // 0.3 · 50 N against the speed of 2 m/s along Y.
            assert!((f1[1] + 15.).abs() < 1e-13 && (f2[1] - 15.).abs() < 1e-13);
            assert!((f1[5] + 3.).abs() < 1e-13 && (f2[5] - 4.5).abs() < 1e-13);
            assert!((c.contact_force_tangential() - 15.).abs() < 1e-13);
            assert_eq!(c.contact_speed_tangential(), 2.);
            let mut shifted = pin;
            shifted.position.z = 0.75;
            let mut axial = c.clone();
            axial.update(0., &shifted, &hole).unwrap();
            assert!((axial.contact_pos_abs().z - 0.75).abs() < 1e-14);
            let [force, _] = axial.link().int_load_residual_f(1., &shifted, &hole);
            assert!(force[3].abs() < 1e-13 && (force[5] + 3.).abs() < 1e-13);
        }
        assert_eq!(c.contact_force_normal(), 50.);
        // A centered pin has no direction to the wall: marker 2 keeps the hole axis and X takes one across it.
        let mut centered = c.clone();
        centered.update(0., &hole, &hole).unwrap();
        if !compiled {
            assert_eq!(centered.contact_force_abs(), Vec3::ZERO);
            assert_eq!(centered.contact_speed_tangential(), 0.);
        }
        let s = centered.link().lock_state();
        assert_eq!((s.dist, s.delta_c_dtdt.pos.x), (0., 0.));
        assert!(
            (centered.link().marker_frames()[1].rotation.rotate(Vec3::Z) - Vec3::Z).norm() < 1e-15
        );
    }
}

#[test]
fn centered_and_axial_offsets_keep_the_hole_axis() {
    let hole = LockBodyState::at_rest(Frame::IDENTITY);
    for angle in [0., FRAC_PI_2, 0.7] {
        let q = Quat::from_axis_angle(Vec3::Y, angle);
        let marker = Frame::new(Vec3::ZERO, q);
        let (axis, tangent) = (q.rotate(Vec3::Z), q.rotate(Vec3::X));
        let mut c = LinkLockClearance::new();
        assert!(c.set_clearance(0.05) && c.set_restitution(0.));
        assert!(c
            .link_mut()
            .initialize_frames(&hole, &hole, true, marker, marker));
        for axial in [0., 0.25] {
            for radial in [0., 0.05, 0., -0.05, 0.] {
                let mut pin = hole;
                pin.position = axial * axis + radial * tangent;
                c.update(0., &pin, &hole).unwrap();
                let orientation = c.link().marker_frames()[1].rotation;
                assert!((orientation.rotate(Vec3::Z) - axis).norm() < 1e-12);
                assert_eq!(c.link().lock_state().delta_c_dtdt.pos.x, 0.);
                if radial != 0. {
                    assert!((c.contact_normal_abs() + radial.signum() * tangent).norm() < 1e-12);
                }
            }
        }
    }
}

#[test]
fn pulley_geometry_updates_without_visual_assets() {
    let [a, mut b] = [Frame::IDENTITY; 2].map(LockBodyState::at_rest);
    b.position = 2. * Vec3::X;
    let mut pulley = LinkLockPulley::new();
    assert!(pulley.link_mut().initialize(&a, &b, Frame::IDENTITY));
    for d in [2., 3., 1.5] {
        b.position = d * Vec3::X;
        pulley.update(0., &a, &b, false).unwrap();
        assert!((pulley.shafts_distance() - d).abs() < 1e-12);
        assert!(pulley.link().constraint_violation()[0].abs() < 1e-12);
    }
}

#[test]
fn clearance_rebound_only_for_a_closing_pin_at_the_wall() {
    let hole = LockBodyState::at_rest(Frame::IDENTITY);
    for (x, speed, expected) in [
        (0.1, 1., -0.9),
        (0.0999, 1., -0.9),
        (0.1, -1., 0.),
        (0.1, 0.01, 0.),
        (0.05, 1., 50.),
    ] {
        let mut pin = LockBodyState::at_rest(Frame::new(x * Vec3::X, Quat::IDENTITY));
        pin.velocity = speed * Vec3::X;
        let mut c = LinkLockClearance::new();
        assert!(c.link_mut().initialize_frames(
            &pin,
            &hole,
            true,
            Frame::IDENTITY,
            Frame::IDENTITY
        ));
        c.update(0., &pin, &hole).unwrap();
        for clamp in [true, false] {
            let rhs = c.int_load_constraint_c(1000., clamp, 0.6);
            assert!((rhs[3] - expected).abs() < 1e-12);
        }
        assert!(c.set_restitution(0.));
        assert!((c.int_load_constraint_c(1000., false, 0.)[3] - 1000. * (0.1 - x)).abs() < 1e-12);
    }
}

/// A flywheel on a brake of 4 N·m with a sticking coefficient of 1.5: it slows by 4 N·m, holds against a drive of 5 N·m
/// and turns again under 7 N·m, against the friction. The compiled brake never holds.
#[test]
fn a_brake_with_a_sticking_coefficient_holds() {
    for mode in [BrakeMode::Rotation, BrakeMode::TranslateX] {
        for sign in [1., -1.] {
            let truss = LockBodyState::at_rest(Frame::IDENTITY);
            let (dt, inertia) = (0.01, 2.);
            let mut b = LinkLockBrake::new();
            assert!(b.set_brake_torque(4.) && b.set_sticking_coeff(1.5));
            b.set_brake_mode(mode);
            let wheel = |x: f64, w: f64| {
                let mut s = LockBodyState::at_rest(Frame::IDENTITY);
                if mode == BrakeMode::Rotation {
                    s.rotation = Quat::from_axis_angle(Vec3::Z, x);
                    s.angular_velocity = Vec3::Z * w;
                } else {
                    s.position = Vec3::X * x;
                    s.velocity = Vec3::X * w;
                }
                s
            };
            assert!(b.link_mut().initialize(&truss, &truss, Frame::IDENTITY));
            let (mut x, mut w) = (0.2, sign * 0.5);
            let dof = if mode == BrakeMode::Rotation { 5 } else { 0 };
            let mut stuck_at = None;
            for step in 0..200 {
                let drive = sign
                    * if step < 100 {
                        0.
                    } else if step < 150 {
                        5.
                    } else {
                        7.
                    };
                let state = wheel(x, w);
                b.update(f64::from(step) * dt, &state, &truss).unwrap();
                let friction = b.link().int_load_residual_f(1., &state, &truss)[0][dof];
                let mut accel = (drive + friction) / inertia;
                if b.is_stuck() {
                    assert_eq!((friction, b.link().num_constraints()), (0., 1));
                    // The row stops the wheel: its multiplier takes the momentum and the drive.
                    let jac = b.link().cqw1()[0][dof];
                    let lambda = -(drive + inertia * w / dt) / jac;
                    assert!(b.link_mut().int_state_scatter_reactions(&[lambda]));
                    accel = -w / dt;
                    stuck_at.get_or_insert(step);
                    assert!(b.link().constraint_violation()[0].abs() < 1e-3);
                } else {
                    assert!((friction + sign * 4.).abs() < 1e-13, "{step} {friction}");
                    assert_eq!(b.last_direction(), u8::from(sign > 0.));
                }
                w += accel * dt;
                x += w * dt;
                assert_eq!(b.is_stuck(), (stuck_at.is_some() && step < 151), "{step}");
            }
            // 0.5 rad/s at 2 rad/s² takes 25 steps.
            assert!(
                stuck_at.is_some_and(|s| (25..=27).contains(&s)),
                "{stuck_at:?}"
            );
            assert!(w * sign > 0.4 && b.must_stick());
        }
    }
    // A brake that starts in its first direction, against Z it is 1, has no change of direction to remember.
    let truss = LockBodyState::at_rest(Frame::IDENTITY);
    let mut b = LinkLockBrake::new();
    assert!(b.set_brake_torque(4.) && b.set_sticking_coeff(1.5));
    assert!(b.link_mut().initialize(&truss, &truss, Frame::IDENTITY));
    let mut state = truss;
    for w in [-1., -2.] {
        state.angular_velocity = Vec3::Z * w;
        b.update(0., &state, &truss).unwrap();
        assert_eq!((b.last_direction(), b.must_stick()), (0, false));
    }
    // Without sticking, or compiled, the friction turns with the speed. At rest there is none; the compiled brake pushes.
    for (ratio, compiled, at_rest) in [(1., false, 0.), (1.5, true, 4.), (1., true, 4.)] {
        let truss = LockBodyState::at_rest(Frame::IDENTITY);
        let mut b = LinkLockBrake::new();
        b.link_mut().set_compiled_quirks(compiled);
        assert!(b.set_brake_torque(4.) && b.set_sticking_coeff(ratio));
        assert!(b.link_mut().initialize(&truss, &truss, Frame::IDENTITY));
        for (w, torque) in [(1., -4.), (-1., 4.), (0., at_rest), (2., -4.)] {
            let mut state = truss;
            state.angular_velocity = Vec3::Z * w;
            b.update(0., &state, &truss).unwrap();
            assert_eq!(b.link().lock_state().c_torque.z, torque);
            assert!(!b.is_stuck());
            assert_eq!(b.must_stick(), compiled && ratio > 1.);
        }
    }
}

#[test]
fn archives_and_internal_states_restore_the_laws() {
    for (c, (input, rows)) in cases().iter().enumerate() {
        for compiled in [true, false] {
            let start = bodies(&rows[0]);
            let mut law = make(input, &start, compiled);
            for row in &rows[..10] {
                step(&mut law, row);
            }
            let bytes = law.write_archive();
            let mut restored = law.read_archive(&bytes).unwrap();
            assert_eq!(restored.write_archive(), bytes, "case {c}");
            // A new joint with the same settings goes on from the internal state.
            let mut internal = make(input, &start, compiled);
            let loaded = match (&law, &mut internal) {
                (Pulley(a), Pulley(b)) => b.load_internal_state(&a.save_internal_state()),
                (Gear(a), Gear(b)) => b.load_internal_state(&a.save_internal_state()),
                _ => false,
            };
            assert_eq!(loaded, input[0] < 2.);
            for row in &rows[10..] {
                let want = step(&mut law, row);
                assert_eq!(step(&mut restored, row), want, "case {c}");
                if loaded {
                    assert_eq!(step(&mut internal, row), want, "case {c}");
                }
            }
            for i in (0..bytes.len()).step_by(7) {
                let mut bad = bytes.clone();
                bad[i] ^= 1;
                assert!(law.read_archive(&bad).is_none(), "byte {i}");
            }
            assert!(law
                .read_archive(&LinkLock::lock_lock().write_archive())
                .is_none());
        }
    }
}

#[test]
fn rejected_input_leaves_the_law_unchanged() {
    let bad_frame = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(2., 0., 0., 0.),
    };
    for c in [1, 5, 8, 10] {
        let (input, rows) = &cases()[c];
        let mut law = make(input, &bodies(&rows[0]), true);
        for row in &rows[..5] {
            step(&mut law, row);
        }
        let before = law.clone();
        for x in [f64::NAN, f64::INFINITY] {
            let refused = match &mut law {
                Pulley(p) => vec![
                    p.set_radius1(x),
                    p.set_radius1(0.),
                    p.set_radius2(x),
                    p.set_radius2(-1.),
                    p.set_phase(x),
                    p.set_frame_shaft(0, bad_frame),
                    p.set_frame_shaft(2, Frame::IDENTITY),
                    p.load_internal_state(&[x; 32]),
                    p.load_internal_state(&[0.; 32]),
                    p.load_internal_state(&[1.; 33]),
                ],
                Gear(g) => {
                    let s = g.spec();
                    vec![
                        g.set_spec(GearSpec { ratio: x, ..s }),
                        g.set_spec(GearSpec { ratio: 0., ..s }),
                        g.set_spec(GearSpec {
                            pressure_angle: x,
                            ..s
                        }),
                        g.set_spec(GearSpec {
                            helix_angle: x,
                            ..s
                        }),
                        g.set_spec(GearSpec { phase: x, ..s }),
                        g.set_transmission_ratio_teeth(1., 0.),
                        g.set_teeth_compliant(false, x, 1.),
                        g.set_teeth_stiffness(-1.),
                        g.set_teeth_stiffness_tangential(x),
                        g.set_teeth_damping(x),
                        g.set_frame_shaft(1, bad_frame),
                        g.load_internal_state(&[x; 33]),
                        g.load_internal_state(&[0.; 33]),
                        g.load_internal_state(&[]),
                    ]
                }
                Clearance(l) => vec![
                    l.set_clearance(x),
                    l.set_clearance(0.),
                    l.set_friction(-0.1),
                    l.set_restitution(x),
                    l.set_diameter(x),
                ],
                Brake(b) => vec![b.set_brake_torque(x), b.set_sticking_coeff(x)],
            };
            assert!(!refused.contains(&true), "case {c}: {refused:?}");
            let mut pair = bodies(&rows[6]);
            assert!(law.update(x, &pair, true).is_none());
            pair[0].velocity.x = x;
            assert!(law.update(0., &pair, true).is_none());
        }
        assert_eq!(law, before);
        // No open belt, and no contact point, between shafts at one place.
        if c < 8 {
            let same = [LockBodyState::at_rest(Frame::IDENTITY); 2];
            let mut at_origin = law.clone();
            match &mut at_origin {
                Pulley(p) => {
                    assert!(p.set_frame_shaft(0, Frame::IDENTITY));
                    assert!(p.set_frame_shaft(1, Frame::IDENTITY));
                }
                Gear(g) => {
                    assert!(g.set_frame_shaft(0, Frame::IDENTITY));
                    assert!(g.set_frame_shaft(1, Frame::IDENTITY));
                }
                _ => unreachable!(),
            }
            let before = at_origin.clone();
            assert!(at_origin.update(0., &same, true).is_none());
            assert_eq!(at_origin, before);
        }
    }
    // An internal gear of ratio one has no radius.
    let far = LockBodyState::at_rest(Frame::new(
        Vec3::X,
        Quat::from_axis_angle(Vec3::Z, FRAC_PI_2),
    ));
    let near = LockBodyState::at_rest(Frame::IDENTITY);
    let mut g = LinkLockGear::new();
    assert!(g.set_spec(GearSpec {
        epicyclic: true,
        ..GearSpec::default()
    }));
    assert!(g.link_mut().initialize(&near, &far, Frame::IDENTITY));
    assert!(g.update(0., &near, &far, true).is_none());
}
