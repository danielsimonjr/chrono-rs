//! ChLinkLock, ChLinkMarkers and ChLinkLockLock replayed against the compiled C++ classes
//! (src/tests/rust/link-lock.sh): `ChLinkLock::Update` of every lock type on two moving bodies, the motion
//! functions, the force and limit terms of each degree of freedom, `Lock`, `SetDisabled` and `ChangeType`.
//! Tolerance: 1e-11 absolute. Every value is a closed-form product of a few rotations and speeds of order one.
use chrono_rs::{
    joints::{LinkLock, LockBodyState, LockForceDof, LockLimitDof, LockType, RotRepresentation},
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    rotation::quat_from_angle_axis,
};

const TOL: f64 = 1e-11;

fn quat(angle: f64, axis: Vec3) -> Quat {
    quat_from_angle_axis(angle, axis.normalized()).unwrap()
}

fn bodies(rest: bool) -> [LockBodyState; 2] {
    if rest {
        let b = LockBodyState::at_rest(Frame::new(Vec3::new(0.5, 0., 0.), Quat::IDENTITY));
        return [b, b];
    }
    [
        LockBodyState {
            position: Vec3::new(0.3, -0.2, 0.5),
            rotation: quat(0.7, Vec3::new(1., 2., 3.)),
            velocity: Vec3::new(0.4, -0.1, 0.25),
            angular_velocity: Vec3::new(0.3, -0.5, 0.8),
            acceleration: Vec3::new(0.2, 0.1, -0.3),
            angular_acceleration: Vec3::new(-0.4, 0.6, 0.2),
        },
        LockBodyState {
            position: Vec3::new(1.1, 0.4, -0.3),
            rotation: quat(1.1, Vec3::new(-2., 1., 0.5)),
            velocity: Vec3::new(-0.2, 0.3, 0.1),
            angular_velocity: Vec3::new(-0.6, 0.2, 0.4),
            acceleration: Vec3::new(0.05, -0.2, 0.15),
            angular_acceleration: Vec3::new(0.3, -0.1, 0.5),
        },
    ]
}

/// The type of C++ `make(type)` in the generator.
fn link_of(code: usize) -> LinkLock {
    use LockType::*;
    match code {
        0 => LinkLock::lock_lock(),
        _ => LinkLock::with_type(
            [
                Lock,
                Spherical,
                PointPlane,
                PointLine,
                Cylindrical,
                Prismatic,
                PlanePlane,
                Oldham,
                Revolute,
                Free,
                Align,
                Parallel,
                Perpend,
                RevolutePrismatic,
            ][code],
        ),
    }
}

/// `place_limits` of the generator: the eight limits around the present relative coordinates. Side 0 is below the lower
/// bound, 1 in the lower cushion, 2 in the upper cushion and 3 above the upper bound.
fn place_limits(link: &mut LinkLock, side: usize) {
    use LockLimitDof::*;
    let low = [0.05, -0.04, -0.3, -0.35][side];
    let high = [0.35, 0.3, 0.04, -0.05][side];
    let s = link.lock_state().clone();
    let (p, r, q) = (s.rel_m.pos, s.rel_rotaxis, s.rel_m.rot);
    let at = [p.x, p.y, p.z, r.x, r.y, r.z, s.dist];
    for (i, dof) in [X, Y, Z, Rx, Ry, Rz, D].into_iter().enumerate() {
        let n = i as f64;
        let l = link.limit_mut(dof);
        l.set_active(true);
        l.set_penalty([0, 4, 6].contains(&i));
        assert!(l.set_max(at[i] + high) && l.set_min(at[i] + low));
        assert!(l.set_max_cushion(0.1) && l.set_min_cushion(0.1));
        assert!(l.set_spring_coefficient_max(1000. + 100. * n));
        assert!(l.set_spring_coefficient_min(900. + 100. * n));
        assert!(l.set_damping_coefficient_max(if i == 5 { 500. } else { 5. + n }));
        assert!(l.set_damping_coefficient_min(if i == 5 { 500. } else { 4. + n }));
    }
    let ramp = |intercept, slope| Modulation::Ramp { intercept, slope };
    assert!(link.limit_x().set_spring_modulation_max(ramp(0.5, 1.)));
    assert!(link.limit_x().set_spring_modulation_min(ramp(0.4, 1.)));
    assert!(link.limit_y().set_damper_modulation_max(ramp(0.3, 1.)));
    assert!(link.limit_y().set_damper_modulation_min(ramp(0.2, 1.)));
    // The zenith and polar angles of the X axis of marker 1.
    let arm = q.rotate(Vec3::X);
    let polar = (arm.y / arm.y.hypot(arm.z)).acos();
    let rp = link.limit_rp();
    rp.set_active(true);
    assert!(rp.set_max(3.) && rp.set_max_cushion(0.1) && rp.set_damping_coefficient_max(7.));
    let bound = arm.x.acos() + [0.5, 0.05, 0.04, -0.05][side] - 0.1 * polar;
    assert!(rp.set_polar_angle_modulation_max(ramp(bound, 0.1)));
}

/// The joint of case `c` of the generator, updated at its time. Cases 27 to 33 take the compiled quirks.
fn case(c: usize) -> (LinkLock, [LockBodyState; 2]) {
    let rest = c == 21 || c == 35;
    let [mut b1, mut b2] = bodies(rest);
    if c == 34 {
        for b in [&mut b1, &mut b2] {
            b.position = Vec3::new(0.5, 0., 0.);
            b.rotation = Quat::IDENTITY;
        }
    }
    let code = match c {
        0..=13 => c,
        16 | 18 | 19 | 20 => 8,
        22 | 34 | 35 => 1,
        23..=26 => 2,
        29 => 9,
        _ => 0,
    };
    let mut link = link_of(code);
    let (mut f1, mut f2) = (
        Frame::new(Vec3::new(0.7, 0.1, 0.2), quat(0.4, Vec3::new(0., 0.6, 0.8))),
        Frame::new(
            Vec3::new(0.75, 0.05, 0.1),
            quat(-0.3, Vec3::new(0.8, 0., 0.6)),
        ),
    );
    if rest || c == 34 {
        f1 = Frame::new(Vec3::new(0.5, 0., 0.), Quat::IDENTITY);
        f2 = f1;
    }
    assert!(link.initialize_frames(&b1, &b2, false, f1, f2));
    if c == 14 || c == 17 {
        assert!(link.set_motion_x(Modulation::Ramp {
            intercept: 0.1,
            slope: 0.5
        }));
        let sine = |amplitude, frequency_hz, phase| Modulation::Sine {
            amplitude,
            frequency_hz,
            phase,
            shift: 0.,
        };
        assert!(link.set_motion_y(sine(0.2, 1.5, 0.3)));
        assert!(link.set_motion_z(Modulation::SineStep {
            start: 0.1,
            end: 0.6,
            from: -0.05,
            to: 0.15
        }));
        assert!(link.set_motion_ang1(sine(0.6, 0.8, 0.2)));
        assert!(link.set_motion_axis(Vec3::new(0.48, 0.6, 0.64)));
    }
    if c == 15 {
        let set = |f: &mut chrono_rs::links::LinkForce, k: f64, r: f64, a: f64| {
            f.set_active(true);
            assert!(f.set_spring_coefficient(k));
            assert!(f.set_damping_coefficient(r));
            assert!(f.set_actuator_force_torque(a));
        };
        set(link.force_x(), 100., 3., 0.5);
        set(link.force_y(), 200., 4., -0.25);
        set(link.force_z(), 300., 5., 0.75);
        set(link.force_rx(), 10., 0.3, 0.05);
        set(link.force_ry(), 20., 0.4, -0.02);
        set(link.force_rz(), 30., 0.5, 0.01);
        set(link.force_d(), 50., 2., 0.1);
        set(link.force_rp(), 15., 0.6, 0.03);
        assert!(link.set_rest_length(0.2));
    }
    if c == 16 || c == 17 {
        let z = link.limit_z();
        z.set_active(true);
        assert!(z.set_min(-0.4) && z.set_max(-0.05) && z.set_max_cushion(0.1));
        let x = link.limit_x();
        x.set_active(true);
        assert!(
            x.set_min(-0.3) && x.set_max(0.6) && x.set_min_cushion(0.2) && x.set_max_cushion(0.5)
        );
        let rz = link.limit_rz();
        rz.set_active(true);
        assert!(rz.set_min(-0.2) && rz.set_max(0.3));
        rz.set_upper_constraint_active(false);
        let ry = link.limit_ry();
        ry.set_active(true);
        assert!(ry.set_min(-1.5) && ry.set_max(1.0) && ry.set_min_cushion(0.4));
        let d = link.limit_d();
        d.set_active(true);
        d.set_penalty(true);
        assert!(d.set_min(0.1) && d.set_max(0.12) && d.set_max_cushion(0.05));
        let rp = link.limit_rp();
        rp.set_active(true);
        assert!(rp.set_max_cushion(0.3));
        assert!(rp.set_polar_angle_modulation_max(Modulation::Constant(0.4)));
    }
    if c == 17 {
        for dof in [
            LockLimitDof::Z,
            LockLimitDof::X,
            LockLimitDof::Rz,
            LockLimitDof::Ry,
        ] {
            link.limit_mut(dof).set_active(false);
        }
        link.update(0.1, &b1, &b2).unwrap();
        link.limit_z().set_active(true);
    }
    if c == 18 || c == 22 {
        assert!(link.lock(true, &b1, &b2));
        // Locked at this pose, evaluated after body 2 moved: the markers no longer coincide.
        b2.position += Vec3::new(0.05, -0.02, 0.03);
        b2.rotation = quat(0.1, Vec3::Z) * b2.rotation;
    }
    if c == 19 {
        link.set_disabled(true);
    }
    if c == 20 {
        link.limit_x().set_active(true);
        link.change_type(LockType::Prismatic);
    }
    link.set_compiled_quirks((27..=33).contains(&c));
    if (30..=33).contains(&c) {
        use RotRepresentation::*;
        let rep = [
            EulerAnglesZxz,
            CardanAnglesZxy,
            CardanAnglesZyx,
            CardanAnglesXyz,
        ][c - 30];
        impose_angle_set(&mut link, rep);
    }
    if c == 27 || c == 28 {
        link.build_link_mask([true; 7]);
    }
    if (23..=29).contains(&c) && c != 27 {
        link.update(0.37, &b1, &b2).unwrap();
        place_limits(&mut link, if c <= 26 { c - 23 } else { 1 });
    }
    if c == 34 || c == 35 {
        for dof in [LockForceDof::D, LockForceDof::Rp] {
            let f = link.force_mut(dof);
            f.set_active(true);
            assert!(f.set_spring_coefficient(50.) && f.set_damping_coefficient(2.));
            assert!(f.set_actuator_force_torque(0.1));
        }
        for dof in [LockLimitDof::D, LockLimitDof::Rp] {
            let l = link.limit_mut(dof);
            l.set_active(true);
            assert!(l.set_max(0.05) && l.set_min(-0.1) && l.set_max_cushion(0.08));
        }
        let rp = link.limit_rp();
        assert!(rp.set_polar_angle_modulation_max(Modulation::Constant(0.05)));
    }
    link.update(0.37, &b1, &b2).unwrap();
    (link, [b1, b2])
}

/// The three angle functions of cases 30 to 33.
fn impose_angle_set(link: &mut LinkLock, rep: RotRepresentation) {
    assert!(link.set_rotation_representation(rep, false));
    assert!(link.set_motion_ang1(Modulation::Sine {
        amplitude: 0.6,
        frequency_hz: 0.8,
        phase: 0.2,
        shift: 0.
    }));
    assert!(link.set_motion_ang2(Modulation::Ramp {
        intercept: 0.1,
        slope: 0.5
    }));
    assert!(link.set_motion_ang3(Modulation::SineStep {
        start: 0.1,
        end: 0.6,
        from: -0.05,
        to: 0.15
    }));
}

fn multipliers(m: usize) -> Vec<f64> {
    (0..m)
        .map(|j| {
            let j = j as f64;
            0.3 + 0.7 * j - 0.15 * j * j
        })
        .collect()
}

fn coords(c: &chrono_rs::joints::LockCoords) -> [f64; 7] {
    [
        c.pos.x, c.pos.y, c.pos.z, c.rot.w, c.rot.x, c.rot.y, c.rot.z,
    ]
}

fn v3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The values of one generator row, in the order of the generator, without the kind and case columns.
fn replay_rows(c: usize, historical: bool) -> Vec<(u32, Vec<f64>)> {
    let (mut link, [b1, b2]) = case(c);
    // The imposed angle derivatives in cases 30 to 33 still use the original finite differences.
    link.set_compiled_quirks(historical || (30..=33).contains(&c));
    let mut rows = Vec::new();
    let s = link.lock_state().clone();
    let mut r0 = vec![
        link.num_constraints() as f64,
        link.num_constraints_bilateral() as f64,
        link.num_constraints_unilateral() as f64,
    ];
    r0.extend(coords(&s.rel_m));
    r0.extend(coords(&s.rel_m_dt));
    r0.extend(coords(&s.rel_m_dtdt));
    r0.push(s.rel_angle);
    for v in [s.rel_axis, s.rel_rotaxis, s.rel_wvel, s.rel_wacc] {
        r0.extend(v3(v));
    }
    r0.extend([s.dist, s.dist_dt]);
    r0.extend(v3(s.c_force));
    r0.extend(v3(s.c_torque));
    let m2 = link.marker_frames()[1];
    r0.extend(v3(m2.position));
    r0.extend([m2.rotation.w, m2.rotation.x, m2.rotation.y, m2.rotation.z]);
    rows.push((0, r0));
    for k in 0..link.num_constraints_bilateral() {
        let mut r = vec![
            k as f64,
            link.constraint_violation()[k],
            link.constraint_violation_dt()[k],
            link.constraint_violation_dt2()[k],
            link.ct()[k],
            link.qc()[k],
        ];
        r.extend(link.cq1()[k]);
        r.extend(link.cq2()[k]);
        r.extend(link.cqw1()[k]);
        r.extend(link.cqw2()[k]);
        rows.push((1, r));
    }
    let m = link.num_constraints();
    let l = multipliers(m);
    let q1 = link.int_load_constraint_c(2., false, 0.);
    let q2 = link.int_load_constraint_c(30., true, 0.1);
    let q3 = link.int_load_constraint_ct(3.);
    for j in 0..m {
        rows.push((
            2,
            vec![
                j as f64,
                l[j],
                q1[j],
                q2[j],
                q3.get(j).copied().unwrap_or(0.),
            ],
        ));
    }
    assert!(link.int_state_scatter_reactions(&l));
    let count = if link.compiled_quirks() {
        link.num_constraints_bilateral()
    } else {
        link.num_constraints()
    };
    assert_eq!(link.int_state_gather_reactions(), l[..count]);
    let (force, torque) = link.reaction2();
    let mut r3 = [v3(force), v3(torque)].concat();
    r3.extend(
        link.int_load_residual_cql(&l, 0.5, &b1, &b2)
            .unwrap()
            .concat(),
    );
    r3.extend(link.int_load_residual_f(1.5, &b1, &b2).concat());
    rows.push((3, r3));
    if link.motion().is_some() {
        rows.push((
            4,
            [coords(&s.rel_c), coords(&s.rel_c_dt), coords(&s.rel_c_dtdt)].concat(),
        ));
    }
    rows
}

#[test]
fn update_matches_the_compiled_lock_joints() {
    let table: Vec<Vec<f64>> = include_str!("link-lock.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut worst = 0f64;
    let mut at = 0;
    for c in 0..=35 {
        for (kind, values) in replay_rows(c, false) {
            let row = &table[at];
            assert_eq!((row[0] as u32, row[1] as usize), (kind, c), "row {at}");
            assert_eq!(row.len() - 2, values.len(), "row {at} kind {kind} case {c}");
            for (i, (a, e)) in values.iter().zip(&row[2..]).enumerate() {
                worst = worst.max((a - e).abs());
                assert!(
                    (a - e).abs() <= TOL,
                    "case {c} kind {kind} column {i}: {a} vs {e}"
                );
            }
            at += 1;
        }
    }
    // The rows of Lock() of each subclass follow: see the next test.
    assert!(table[at..].iter().all(|row| row[0] == 5.));
    if std::env::var_os("REPORT_ERRORS").is_some() {
        eprintln!("link-lock native worst error {worst:e} over {at} rows");
    }
}

#[test]
fn historical_lock_reactions_and_free_limit_rows() {
    let mut cases = Vec::new();
    for line in include_str!("link-lock-archive.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let c = row[1] as usize;
        assert_eq!(row[0], 3.);
        cases.push(c);
        let (_, values) = replay_rows(c, true)
            .into_iter()
            .find(|(kind, _)| *kind == 3)
            .unwrap();
        assert_eq!(values.len(), row.len() - 2);
        for (i, (a, e)) in values.iter().zip(&row[2..]).enumerate() {
            assert!(
                (a - e).abs() <= TOL,
                "historical case {c} column {i}: {a} vs {e}"
            );
        }
    }
    assert_eq!(cases, [16, 17, 23, 24, 25, 26, 27, 28, 29]);
}

#[test]
fn free_linear_stops_report_the_solver_moment() {
    let [mut a, b] = [Frame::IDENTITY; 2].map(LockBodyState::at_rest);
    for (axis, dof) in [LockLimitDof::X, LockLimitDof::Y, LockLimitDof::Z]
        .into_iter()
        .enumerate()
    {
        for upper in [false, true] {
            a.position = Vec3::ZERO;
            let mut link = LinkLock::with_type(LockType::Free);
            assert!(link.initialize(&a, &b, Frame::IDENTITY));
            let stop = link.limit_mut(dof);
            stop.set_active(true);
            assert!(stop.set_min(-0.125) && stop.set_max(0.125));
            let mut p = [0.25, 0.375, 0.5];
            p[axis] = if upper { 0.125 } else { -0.125 };
            a.position = Vec3::new(p[0], p[1], p[2]);
            link.update(0., &a, &b).unwrap();
            let l = if upper { [0., 8.] } else { [8., 0.] };
            assert!(link.int_state_scatter_reactions(&l));
            let (force, torque) = link.reaction2();
            let expected = [Vec3::X, Vec3::Y, Vec3::Z][axis] * if upper { 8. } else { -8. };
            assert_eq!(force, expected);
            assert_eq!(torque, a.position.cross(expected));
            let residual = link.int_load_residual_cql(&l, 1., &a, &b).unwrap();
            assert_eq!(residual[1][..3], v3(force));
            assert_eq!(residual[1][3..], v3(torque));
            assert_eq!(residual[0][3..], [0.; 3]);
            assert_eq!(link.int_state_gather_reactions(), l);
        }
    }
}

#[test]
fn lock_matches_every_compiled_subclass() {
    // Lock(false) and Lock(true) of the 13 subclasses: the active rows, and marker 2 at the pose of marker 1.
    let rows: Vec<Vec<f64>> = include_str!("link-lock.csv")
        .lines()
        .filter(|l| l.starts_with("5,"))
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 26);
    let [b1, b2] = bodies(false);
    let (f1, f2) = (
        Frame::new(Vec3::new(0.7, 0.1, 0.2), quat(0.4, Vec3::new(0., 0.6, 0.8))),
        Frame::new(
            Vec3::new(0.75, 0.05, 0.1),
            quat(-0.3, Vec3::new(0.8, 0., 0.6)),
        ),
    );
    for (n, row) in rows.iter().enumerate() {
        assert_eq!((row[1] as usize, row[2] as usize), (1 + n / 2, n % 2));
        let mut link = link_of(row[1] as usize);
        assert!(link.initialize_frames(&b1, &b2, false, f1, f2));
        assert!(link.lock(row[2] == 1., &b1, &b2));
        for i in 0..7 {
            let active = link.mask().row(i).unwrap().is_active();
            assert_eq!(f64::from(active), row[3 + i], "type {} row {i}", row[1]);
        }
        let m2 = link.marker_frames()[1];
        let got = [
            m2.position.x,
            m2.position.y,
            m2.position.z,
            m2.rotation.w,
            m2.rotation.x,
            m2.rotation.y,
            m2.rotation.z,
        ];
        for (a, e) in got.iter().zip(&row[10..]) {
            assert!((a - e).abs() <= TOL, "type {}: {a} vs {e}", row[1]);
        }
    }
}

#[test]
fn compiled_quirks_drop_the_limits_of_a_free_joint() {
    // ChLinkLock::LoadConstraintJacobians returns at once when the mask has no active row (ChLinkLock.cpp:1584), so
    // the limits of a FREE joint have zero Jacobians and no effect. The documented limit pushes the bodies apart: the
    // rows equal those of the same limits on a joint with locked rows.
    let (compiled, [b1, b2]) = case(29);
    let mut link = compiled.clone();
    link.set_compiled_quirks(false);
    assert!(compiled.compiled_quirks() && !link.compiled_quirks());
    let l = multipliers(12);
    let zero = compiled.int_load_residual_cql(&l, 1., &b1, &b2).unwrap();
    assert_eq!(zero, [[0.; 6]; 2]);
    let rows = link.limit_jacobians(&b1, &b2);
    // The lower row of X pushes body 1 along the X axis of marker 2, in world axes.
    let m2 = b2.rotation * link.marker_frames()[1].rotation;
    let x = m2.rotate(Vec3::X);
    for (a, e) in rows[0][0].iter().zip(v3(x)) {
        assert!((a - e).abs() < 1e-14);
    }
    let mut other = link.clone();
    other.build_link_mask([true, false, false, false, false, false, false]);
    other.update(0.37, &b1, &b2).unwrap();
    assert_eq!(rows, other.limit_jacobians(&b1, &b2));
    assert!(link.int_load_residual_cql(&l, 1., &b1, &b2).unwrap()[0][0] != 0.);
}

#[test]
fn compiled_quirks_misread_the_multipliers_after_a_locked_e0_row() {
    // ChLinkLock::IntStateScatterReactions does not step over the multiplier of E0 (ChLinkLock.cpp:854): the torque
    // takes the rows E0, E1 and E2 in place of E1, E2 and E3, and each limit reads the multiplier before its own. The
    // documented reaction is Cqw2^T times the multipliers of every rotation row, then the limits.
    let (compiled, _) = case(28);
    let mut link = compiled.clone();
    link.set_compiled_quirks(false);
    let one = |link: &LinkLock, k: usize| {
        let mut link = link.clone();
        let mut l = vec![0.; 19];
        l[k] = 1.;
        assert!(link.int_state_scatter_reactions(&l));
        link.reaction2()
    };
    // Rows 7 and 8 are the lower and upper rows of the limit on X.
    let arm = link.lock_state().rel_m.pos;
    assert_eq!(one(&link, 7), (-Vec3::X, arm.cross(-Vec3::X)));
    assert_eq!(one(&link, 8), (Vec3::X, arm.cross(Vec3::X)));
    assert_eq!(one(&compiled, 7), (Vec3::new(1., 0., 0.), Vec3::ZERO));
    assert_eq!(one(&link, 18), (Vec3::ZERO, Vec3::new(0., 0., 0.5)));
    assert_eq!(one(&compiled, 18), (Vec3::ZERO, Vec3::ZERO));
    // The rotation rows E0 to E3 turn body 2 by their own Jacobian rows (Cqw2^T times the multipliers). As compiled,
    // the last of them is taken for the lower row of the limit on X.
    for k in 3..7 {
        let row = link.cqw2()[k];
        let expected = link.marker_frames()[1]
            .rotation
            .conjugate()
            .rotate(Vec3::new(row[3], row[4], row[5]));
        assert!(expected.norm() > 0.1, "row {k}");
        assert!((one(&link, k).1 - expected).norm() < 1e-15, "row {k}");
    }
    assert_eq!(one(&compiled, 6), (Vec3::new(-1., 0., 0.), Vec3::ZERO));
}

#[test]
fn rejected_input_leaves_the_joint_unchanged() {
    let [b1, b2] = bodies(false);
    let mut link = LinkLock::lock_lock();
    let frame = Frame::new(Vec3::new(0.7, 0.1, 0.2), Quat::IDENTITY);
    assert!(link.initialize(&b1, &b2, frame));
    link.update(0.2, &b1, &b2).unwrap();
    let before = link.clone();
    let mut bad = b1;
    bad.rotation = Quat::new(2., 0., 0., 0.);
    assert!(link.update(0.3, &bad, &b2).is_none());
    assert!(link.update(f64::NAN, &b1, &b2).is_none());
    assert!(!link.initialize(&bad, &b2, frame));
    assert!(!link.set_motion_axis(Vec3::new(1., 1., 0.)));
    assert!(!link.set_motion_x(Modulation::Constant(f64::INFINITY)));
    assert!(!link.set_rest_length(f64::NAN));
    assert!(!link.int_state_scatter_reactions(&[1.; 3]));
    assert!(link.int_load_residual_cql(&[1.; 2], 1., &b1, &b2).is_none());
    // Every C++ call of SetRotationRepresentation throws (ChLinkLock.cpp:2068).
    assert!(!link.set_rotation_representation(RotRepresentation::CardanAnglesXyz, true));
    assert!(!link.set_rotation_representation(RotRepresentation::Rodrigues, false));
    assert_eq!(link, before);
    // A base ChLinkLock has no motion functions; Lock() is a member of the subclasses only.
    let mut revolute = LinkLock::with_type(LockType::Revolute);
    assert!(!revolute.set_motion_x(Modulation::Constant(1.)));
    assert!(!LinkLock::with_type(LockType::Lock).lock(true, &b1, &b2));
    assert_eq!(revolute.force(LockForceDof::X), None);
    assert!(revolute.force_x().force_torque(1., 0., 0.) == Some(0.));
    assert!(revolute.force(LockForceDof::X).is_some());
}

#[test]
fn documented_rotation_representations_impose_angle_sets() {
    // The documented SetRotationRepresentation: the three motion angles form a Cardan XYZ angle set. A body 1 turned
    // by the rotation of that angle set (`quat_from_angles`, the C++ QuatFromAngleSet) has zero violation; a change of
    // the first angle by 0.1 leaves the e1 row at sin(0.05) in magnitude.
    use chrono_rs::rotation::{quat_from_angles, AngleSequence};
    let angles = Vec3::new(0.3, -0.2, 0.15);
    let q = quat_from_angles(AngleSequence::CardanXyz, angles).unwrap();
    let b1 = LockBodyState::at_rest(Frame::new(Vec3::ZERO, q));
    let b2 = LockBodyState::at_rest(Frame::IDENTITY);
    let mut link = LinkLock::lock_lock();
    assert!(link.initialize_frames(&b1, &b2, true, Frame::IDENTITY, Frame::IDENTITY));
    assert!(link.set_rotation_representation(RotRepresentation::CardanAnglesXyz, false));
    assert_eq!(
        link.motion_representation(),
        Some(RotRepresentation::CardanAnglesXyz)
    );
    assert!(link.set_motion_ang1(Modulation::Constant(angles.x)));
    assert!(link.set_motion_ang2(Modulation::Constant(angles.y)));
    assert!(link.set_motion_ang3(Modulation::Constant(angles.z)));
    link.update(0.5, &b1, &b2).unwrap();
    for v in link.constraint_violation() {
        assert!(v.abs() < 1e-15, "{v}");
    }
    // The angle-axis representation ignores angles 2 and 3: the joint then holds the first angle about Z only.
    assert!(link.set_rotation_representation(RotRepresentation::AngleAxis, false));
    let qz = quat(0.3, Vec3::Z);
    let b1 = LockBodyState::at_rest(Frame::new(Vec3::ZERO, qz));
    link.update(0.5, &b1, &b2).unwrap();
    for v in link.constraint_violation() {
        assert!(v.abs() < 1e-15, "{v}");
    }
}

#[test]
fn write_archive_and_read_archive_restore_every_setting() {
    // ArchiveOut and ArchiveIn of the joint of case 17 (motion functions and limits) and of case 15 (forces): the
    // restored joint evaluates the same values. SupportsCheckpoint is false while a limit is active.
    for c in 0..=35 {
        let (link, [b1, b2]) = case(c);
        let limited = [16, 17, 23, 24, 25, 26, 28, 29, 34, 35].contains(&c);
        assert_eq!(link.supports_checkpoint(), !limited, "case {c}");
        let bytes = link.write_archive();
        let mut back = LinkLock::read_archive(&bytes).unwrap();
        assert_eq!(back.marker_frames(), link.marker_frames());
        assert_eq!(back.motion(), link.motion());
        assert_eq!(back.mask(), link.mask());
        assert_eq!(back.is_disabled(), link.is_disabled());
        let mut again = link.clone();
        again.update(0.37, &b1, &b2).unwrap();
        back.update(0.37, &b1, &b2).unwrap();
        assert_eq!(back, again, "case {c}");
        // A damaged record is rejected.
        let mut bad = bytes.clone();
        bad[20] ^= 1;
        assert!(LinkLock::read_archive(&bad).is_none());
        assert!(LinkLock::read_archive(&bytes[..bytes.len() - 1]).is_none());
    }
}

#[test]
fn accessors_follow_the_type_and_the_mask() {
    // BuildLinkType masks and the Lock masks of the subclasses, the enum values of ChLinkLock::Type.
    assert_eq!(
        LockType::Revolute.lock_mask(),
        [true, true, true, false, true, true, false]
    );
    assert_eq!(LockType::Clearance.lock_mask(), [false; 7]);
    assert_eq!(
        LockType::Perpend.locked_mask(false),
        Some([false, false, false, false, true, false, true])
    );
    assert_eq!(LockType::Lock.locked_mask(true), None);
    assert_eq!(LockType::from_code(15), Some(LockType::RevolutePrismatic));
    assert_eq!(LockType::RevolutePrismatic.code(), 15);
    assert_eq!(LockType::from_code(16), None);
    let (mut link, [b1, b2]) = case(8);
    assert!(link.is_active() && !link.is_broken());
    // GetReact holds the multipliers of the active rows after a scatter.
    let l = multipliers(link.num_constraints());
    assert!(link.int_state_scatter_reactions(&l));
    assert_eq!(link.react(), &l[..5]);
    // A broken joint has no active row; repaired, its rows come back.
    link.set_broken(true);
    assert!(link.is_broken() && !link.is_active());
    assert_eq!(link.num_constraints(), 0);
    link.set_broken(false);
    assert_eq!(link.num_constraints(), 5);
    // BuildLink(mask) and RebuildLink: a new mask; RebuildLink moves marker 2 onto marker 1.
    link.build_link_mask([true, false, false, false, false, false, false]);
    assert_eq!(link.num_constraints_bilateral(), 1);
    assert!(link.rebuild_link([true; 7], &b1, &b2));
    assert_eq!(link.num_constraints_bilateral(), 7);
    link.update(0.37, &b1, &b2).unwrap();
    assert!(link
        .constraint_violation()
        .iter()
        .take(3)
        .all(|c| c.abs() < 1e-15));
    // The rest length of the distance force, and UpdateTime alone.
    assert_eq!(link.rest_length(), 0.);
    assert!(link.set_rest_length(0.25));
    assert_eq!(link.rest_length(), 0.25);
    assert_eq!(link.update_time(1.5), Some(()));
    assert_eq!(link.lock_state().time, 1.5);
    // LimitY and LimitRx add their unilateral rows; the Jacobian of an upper row is the negated lower one.
    let (mut link, [b1, b2]) = case(8);
    link.limit_y().set_active(true);
    link.limit_y().set_lower_constraint_active(true);
    link.limit_y().set_upper_constraint_active(true);
    link.limit_rx().set_active(true);
    link.limit_rx().set_upper_constraint_active(true);
    assert_eq!(link.num_constraints_unilateral(), 3);
    link.update(0.37, &b1, &b2).unwrap();
    let rows = link.limit_jacobians(&b1, &b2);
    assert_eq!(rows.len(), 3);
    for (a, b) in rows[0][0].iter().zip(&rows[1][0]) {
        assert_eq!(*a, -b);
    }
    assert_eq!(
        link.limit(LockLimitDof::Y).map(|l| l.is_active()),
        Some(true)
    );
}

#[test]
fn the_polar_limit_holds_at_every_turn_about_the_x_axis() {
    // At a turn about X only, the X axes of the markers agree and the zenith angle is zero. The square sum of the
    // quaternion can exceed one in the last digit; the arc cosine of ChVector3::VangleYZplaneNorm is then not a
    // number, which GetPolarForce answers with zero force. The limit of 0.4 rad is not reached.
    let b2 = LockBodyState::at_rest(Frame::IDENTITY);
    for i in 0..2000 {
        let q = quat(0.0031 * f64::from(i), Vec3::X);
        let b1 = LockBodyState::at_rest(Frame::new(Vec3::ZERO, q));
        let mut link = LinkLock::with_type(LockType::Spherical);
        assert!(link.initialize_frames(&b1, &b2, true, Frame::IDENTITY, Frame::IDENTITY));
        let rp = link.limit_rp();
        rp.set_active(true);
        assert!(rp.set_polar_angle_modulation_max(Modulation::Constant(0.4)));
        assert!(link.update(0., &b1, &b2).is_some(), "turn {i}");
        assert_eq!(link.lock_state().c_torque, Vec3::ZERO);
    }
}

#[test]
fn update_rejects_every_result_that_is_not_finite() {
    // The square of the distance overflows while the forces, the known terms and the Jacobians stay finite.
    let [b1, b2] = bodies(false);
    let mut link = LinkLock::with_type(LockType::Free);
    let frame = Frame::new(Vec3::new(0.7, 0.1, 0.2), Quat::IDENTITY);
    assert!(link.initialize(&b1, &b2, frame));
    link.update(0.2, &b1, &b2).unwrap();
    let before = link.clone();
    for scale in [1e155, 1e200, 1e307, 1.7e308] {
        let mut far = b1;
        far.position = Vec3::new(scale, -scale, scale);
        if link.update(0.3, &far, &b2).is_some() {
            let s = link.lock_state();
            assert!(s.dist.is_finite() && s.dist_dt.is_finite(), "{scale:e}");
            assert!(coords(&s.rel_c).iter().all(|v| v.is_finite()));
            assert!(s.cq2_temp.iter().flatten().all(|v| v.is_finite()));
            link = before.clone();
        }
        assert_eq!(link, before);
        let mut fast = b1;
        fast.angular_velocity = Vec3::new(scale, 0., -scale);
        assert!(link.update(0.3, &fast, &b2).is_none(), "{scale:e}");
        assert_eq!(link, before);
    }
    // Only the rate of the distance overflows: the speed along the line of the markers is sqrt(3) times 1.7e308.
    let rest = LockBodyState::at_rest(Frame::IDENTITY);
    let mut moving = LockBodyState::at_rest(Frame::new(Vec3::new(1., 1., 1.), Quat::IDENTITY));
    let mut link = LinkLock::with_type(LockType::Free);
    assert!(link.initialize_frames(&moving, &rest, true, Frame::IDENTITY, Frame::IDENTITY));
    moving.velocity = Vec3::new(1.7e308, 1.7e308, 1.7e308);
    let before = link.clone();
    assert!(link.update(0.3, &moving, &rest).is_none());
    assert_eq!(link, before);
}

#[test]
fn scatter_rejects_a_reaction_that_is_not_finite() {
    let (mut link, _) = case(16);
    let before = link.clone();
    let l = vec![1.7e308; link.num_constraints()];
    assert!(!link.int_state_scatter_reactions(&l));
    assert_eq!(link, before);
}

fn bits(v: impl IntoIterator<Item = f64>) -> Vec<u64> {
    v.into_iter().map(f64::to_bits).collect()
}

#[test]
fn read_archive_restarts_a_limited_joint_with_motion_functions_bit_for_bit() {
    // Case 17: the active limit on Z holds the imposed coordinates of t = 0.1. ChLinkLockLock::UpdateTime reads them
    // back at every later update, so a restored joint needs them, and it needs the multipliers of the last scatter.
    let (mut link, [b1, b2]) = case(17);
    assert!(link.int_state_scatter_reactions(&multipliers(link.num_constraints())));
    let mut back = LinkLock::read_archive(&link.write_archive()).unwrap();
    assert_eq!(back.react(), link.react());
    assert_eq!(
        back.int_state_gather_reactions(),
        multipliers(link.num_constraints())
    );
    assert_eq!(back.reaction2(), link.reaction2());
    for time in [0.37, 0.9] {
        link.update(time, &b1, &b2).unwrap();
        back.update(time, &b1, &b2).unwrap();
        assert_eq!(back, link);
        let (s, t) = (back.lock_state(), link.lock_state());
        assert_eq!(bits(coords(&s.rel_c)), bits(coords(&t.rel_c)));
        assert_eq!(bits(s.qc.clone()), bits(t.qc.clone()));
    }
    // Without the limit both joints follow the functions again.
    link.limit_z().set_active(false);
    back.limit_z().set_active(false);
    link.update(1.1, &b1, &b2).unwrap();
    back.update(1.1, &b1, &b2).unwrap();
    assert_eq!(back, link);
}

#[test]
fn a_joint_that_was_not_initialized_is_restored_without_active_rows() {
    let link = LinkLock::with_type(LockType::Revolute);
    assert_eq!(link.num_constraints(), 0);
    let back = LinkLock::read_archive(&link.write_archive()).unwrap();
    assert_eq!(back, link);
}

#[test]
fn motion_functions_need_an_increasing_sine_step() {
    // ChFunctionSineStep between equal or reversed times has no value: the setters of the force terms refuse it, and
    // so do the motion functions.
    let mut link = LinkLock::lock_lock();
    let before = link.clone();
    for (start, end) in [
        (1., 1.),
        (2., 1.),
        (1., f64::INFINITY),
        (f64::NEG_INFINITY, 1.),
    ] {
        let step = Modulation::SineStep {
            start,
            end,
            from: 0.,
            to: 1.,
        };
        assert!(!link.set_motion_x(step), "{start} {end}");
        assert!(!link.set_motion_ang3(step), "{start} {end}");
        assert_eq!(link, before);
    }
    assert!(LinkLock::read_archive(&link.write_archive()).is_some());
}

#[test]
fn angle_sets_impose_their_time_derivatives() {
    // The imposed rotation of an angle set and its derivatives against central differences of the rotation in time.
    // As compiled, QuatDt2FromAngleSet (ChRotation.cpp:304) divides once by its step and takes the second derivatives
    // of the angles as the increment: its result is of the order of the step.
    use RotRepresentation::*;
    for rep in [
        EulerAnglesZxz,
        CardanAnglesZxy,
        CardanAnglesZyx,
        CardanAnglesXyz,
    ] {
        let mut link = LinkLock::lock_lock();
        impose_angle_set(&mut link, rep);
        let mut at = |t: f64| {
            link.update_time(t).unwrap();
            let s = link.lock_state();
            [s.delta_c.rot, s.delta_c_dt.rot, s.delta_c_dtdt.rot]
        };
        for t in [0.2, 0.37, 0.55] {
            let h = 1e-4;
            let (a, b, c) = (at(t - h), at(t), at(t + h));
            let first = (c[0] + a[0] * -1.) * (0.5 / h);
            let second = (c[1] + a[1] * -1.) * (0.5 / h);
            // The differences have an error of h² times the third derivatives, which are below 1e3.
            assert!((b[1] + first * -1.).norm() < 1e-5, "{rep:?} {t}");
            assert!((b[2] + second * -1.).norm() < 1e-4, "{rep:?} {t}");
            assert!(b[2].norm() > 0.5, "{rep:?} {t}");
        }
        link.set_compiled_quirks(true);
        link.update_time(0.37).unwrap();
        assert!(link.lock_state().delta_c_dtdt.rot.norm() < 0.05);
    }
}

#[test]
fn visual_model_frame_follows_marker_2() {
    // ChLinkMarkers::GetVisualModelFrame is the world frame of marker 2.
    let (link, [_, b2]) = case(8);
    let f = link.visual_model_frame(&b2);
    assert!((f.position - Vec3::new(0.75, 0.05, 0.1)).norm() < 1e-14);
    let q = quat(-0.3, Vec3::new(0.8, 0., 0.6));
    assert!((f.rotation.conjugate() * q).vector().norm() < 1e-14);
}
