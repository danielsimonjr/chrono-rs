//! 50 compiled ChSystemMulticoreNSC steps with `cache_step_length`,
//! `use_power_iteration`, `update_rhs` and `compute_N`
//! (src/tests/rust/multicore-settings.sh) replayed continuously by
//! `SystemNsc`, with the step lengths and `lambda_max` that the measures
//! keep between steps.
use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::settings::{SolverSettings, SolverType};
use chrono_rs::multicore_contact::solver::SolverMemory;
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::ContactMaterialNsc;

/// Largest absolute difference of a state value (m, m/s, rad/s, quaternion
/// components) and relative difference of the residual, the step lengths
/// and lambda_max, declared before any comparison. The step follows the compiled operation order, so the
/// replay is expected to agree to the last bits; the bound leaves room for
/// `sin` and `cos` of the rotation increment.
const TOL: f64 = 1e-12;

const STEP: f64 = 0.005;

fn rows() -> Vec<Vec<f64>> {
    include_str!("multicore-settings.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

// ChQuaternion::Cross and QuatFromAngleAxis about a coordinate axis.
fn cross(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w - a.z * b.y + a.y * b.z,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w - a.y * b.x + a.x * b.y,
    )
}

fn about(axis: usize, angle: f64) -> Quat {
    let (s, c) = ((angle / 2.).sin(), (angle / 2.).cos());
    let mut v = [0.; 3];
    v[axis] = s;
    Quat::new(c, v[0], v[1], v[2])
}

// ChQuaternion::Rotate.
fn rotate(q: Quat, a: Vec3) -> Vec3 {
    let (e0e0, e1e1, e2e2, e3e3) = (q.w * q.w, q.x * q.x, q.y * q.y, q.z * q.z);
    let (e0e1, e0e2, e0e3) = (q.w * q.x, q.w * q.y, q.w * q.z);
    let (e1e2, e1e3, e2e3) = (q.x * q.y, q.x * q.z, q.y * q.z);
    Vec3::new(
        ((e0e0 + e1e1) * 2. - 1.) * a.x + ((e1e2 - e0e3) * 2.) * a.y + ((e1e3 + e0e2) * 2.) * a.z,
        ((e1e2 + e0e3) * 2.) * a.x + ((e0e0 + e2e2) * 2. - 1.) * a.y + ((e2e3 - e0e1) * 2.) * a.z,
        ((e1e3 - e0e2) * 2.) * a.x + ((e2e3 + e0e1) * 2.) * a.y + ((e0e0 + e3e3) * 2. - 1.) * a.z,
    )
}

fn material(mu: f32, compliance: f32, roll: f32, spin: f32) -> ContactMaterialNsc {
    let mut m = ContactMaterialNsc::default();
    m.friction.set_friction(mu);
    m.friction.rolling_friction = roll;
    m.friction.spinning_friction = spin;
    m.compliance = compliance;
    m.compliance_t = compliance;
    m.compliance_rolling = compliance;
    m.compliance_spinning = compliance;
    m
}

fn shape(shape: ModelShape, position: Vec3, rotation: Quat) -> ShapeInstance {
    ShapeInstance {
        shape,
        position,
        rotation,
    }
}

fn boxed(size: Vec3) -> ModelShape {
    ModelShape::Box { half: size * 0.5 }
}

#[allow(clippy::too_many_arguments)]
fn body(
    sys: &mut SystemNsc,
    mass: f64,
    moments: Vec3,
    products: Vec3,
    position: Vec3,
    rotation: Quat,
    velocity: Vec3,
    omega: Vec3,
    shapes: &[(ShapeInstance, ContactMaterialNsc)],
) {
    let mut b = RigidBody::new(mass, moments, products, position, rotation).unwrap();
    assert!(b.set_velocity(velocity));
    // SetRot keeps the quaternion derivative: set the spin after it.
    assert!(b.set_angular_velocity_parent(omega));
    sys.add_body(b, shapes).unwrap();
}

fn ground(sys: &mut SystemNsc, mat: ContactMaterialNsc, rotation: Quat) {
    let size = Vec3::new(4., if rotation == Quat::IDENTITY { 4. } else { 2. }, 0.2);
    let mut g = RigidBody::new(
        1.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::ZERO,
        Quat::IDENTITY,
    )
    .unwrap();
    g.set_fixed(true);
    let offset = Vec3::new(0., 0., -0.1);
    sys.add_body(g, &[(shape(boxed(size), offset, rotation), mat)])
        .unwrap();
}

fn build(index: usize, mut sys: SystemNsc) -> SystemNsc {
    sys.collision_mut().set_envelope(0.005).unwrap();
    let mut s = SolverSettings::default();
    let unit = Quat::IDENTITY;
    let zero = Vec3::ZERO;
    if index == 0 {
        s.solver_mode = Mode::Sliding;
        s.max_iteration_normal = 0;
        s.max_iteration_sliding = 60;
        s.max_iteration_spinning = 0;
        s.max_iteration_bilateral = 0;
        let box_mat = material(0.5, 0., 0., 0.);
        let ball_mat = material(0.3, 1e-5, 0., 0.);
        ground(&mut sys, material(0.6, 0., 0., 0.), unit);
        let h = [0.101, 0.303, 0.506];
        let dx = [0., 0.012, -0.009];
        for k in 0..3 {
            let kf = k as f64;
            let cube = (shape(boxed(Vec3::new(0.2, 0.2, 0.2)), zero, unit), box_mat);
            let i = Vec3::new(0.0067, 0.0067, 0.0067);
            let p = Vec3::new(dx[k], 0.004 * kf, h[k]);
            body(
                &mut sys,
                1.0 + 0.2 * kf,
                i,
                zero,
                p,
                about(2, 0.05 * kf),
                zero,
                zero,
                &[cube],
            );
        }
        for k in 0..2 {
            let kf = k as f64;
            let ball = (
                shape(ModelShape::Sphere { radius: 0.1 }, zero, unit),
                ball_mat,
            );
            let i = Vec3::new(0.002, 0.002, 0.002);
            let p = Vec3::new(0.4 + 0.25 * kf, 0.1 * kf, 0.1 + 0.02 * kf);
            body(
                &mut sys,
                0.5,
                i,
                zero,
                p,
                unit,
                Vec3::new(-0.2 * kf, 0., 0.),
                zero,
                &[ball],
            );
        }
    } else {
        s.solver_mode = Mode::Spinning;
        s.max_iteration_normal = 15;
        s.max_iteration_sliding = 25;
        s.max_iteration_spinning = 25;
        s.max_iteration_bilateral = 0;
        s.alpha = 0.;
        s.contact_recovery_speed = 0.3;
        let tilt = about(1, 0.3);
        let ball_mat = material(0.7, 0., 0.02, 0.01);
        ground(&mut sys, material(0.4, 0., 0.03, 0.02), tilt);
        let on = |x: f64, y: f64, h: f64| rotate(tilt, Vec3::new(x, y, h));
        let ball = |r: f64| {
            (
                shape(ModelShape::Sphere { radius: r }, zero, unit),
                ball_mat,
            )
        };
        let i = Vec3::new(0.0032, 0.0032, 0.0032);
        body(
            &mut sys,
            0.8,
            i,
            zero,
            on(0., 0., 0.1005),
            tilt,
            zero,
            zero,
            &[ball(0.1)],
        );
        let cube = (
            shape(boxed(Vec3::new(0.16, 0.12, 0.16)), zero, unit),
            material(0.25, 2e-6, 0., 0.),
        );
        let (i, xy) = (
            Vec3::new(0.004, 0.005, 0.006),
            Vec3::new(0.0004, -0.0002, 0.0003),
        );
        let q = cross(tilt, about(2, 0.2));
        body(
            &mut sys,
            1.5,
            i,
            xy,
            on(0.4, 0.2, 0.0805),
            q,
            zero,
            Vec3::new(0., 0., 1.2),
            &[cube],
        );
        let i = Vec3::new(0.00048, 0.00048, 0.00048);
        let p = on(-0.5, -0.1, 0.0604);
        body(
            &mut sys,
            0.3,
            i,
            zero,
            p,
            unit,
            Vec3::new(0.3, 0., 0.),
            Vec3::new(0., 2., 0.),
            &[ball(0.06)],
        );
    }
    sys.set_solver_settings(s);
    sys
}

fn state(sys: &SystemNsc) -> Vec<f64> {
    sys.bodies()
        .iter()
        .flat_map(|b| {
            let (p, q, v, w) = (
                b.position(),
                b.rotation(),
                b.velocity(),
                b.angular_velocity_local(),
            );
            [
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
            ]
        })
        .collect()
}

// Four spheres that slide and roll apart on a floor, one contact each.
fn spheres(mut sys: SystemNsc) -> SystemNsc {
    sys.collision_mut().set_envelope(0.005).unwrap();
    let unit = Quat::IDENTITY;
    ground(&mut sys, material(0.5, 0., 0., 0.), unit);
    for k in 0..4 {
        let kf = k as f64;
        let ball = (
            shape(ModelShape::Sphere { radius: 0.1 }, Vec3::ZERO, unit),
            material(0.3, 1e-5, 0., 0.),
        );
        body(
            &mut sys,
            0.5 + 0.1 * kf,
            Vec3::new(0.002, 0.002, 0.002),
            Vec3::ZERO,
            Vec3::new(-0.75 + 0.5 * kf, 0.05 * kf, 0.0996 + 0.0001 * kf),
            unit,
            Vec3::new(0.3 - 0.2 * kf, 0.1 * kf, 0.),
            Vec3::new(2.0 * kf, -1.0, 0.5 * kf),
            &[ball],
        );
    }
    sys
}

/// Scene `index` of the generator on `sys`, ready to step.
fn scene_on(index: usize, sys: SystemNsc) -> SystemNsc {
    let mut sys = match index {
        0 | 1 | 6 => build(0, sys),
        2 | 3 | 8 => build(1, sys),
        _ => spheres(sys),
    };
    match index {
        3 | 4 => assert!(sys.change_solver_type(SolverType::Bb)),
        6 | 7 => assert!(sys.change_solver_type(SolverType::Spgqp)),
        8 => assert!(sys.change_solver_type(SolverType::GaussSeidel)),
        _ => {}
    }
    let mut s = *sys.solver_settings();
    match index {
        0 | 1 | 6 => {
            s.solver_mode = Mode::Sliding;
            s.max_iteration_normal = 10;
            s.max_iteration_sliding = 40;
            s.max_iteration_spinning = 0;
            s.cache_step_length = index != 1;
            s.update_rhs = index == 1;
        }
        2 | 3 | 8 => {
            s.compute_n = index != 3;
            s.cache_step_length = index == 3;
        }
        _ => {
            s.solver_mode = Mode::Sliding;
            s.max_iteration_normal = 10;
            s.max_iteration_sliding = 30;
            s.max_iteration_spinning = 0;
            s.max_iteration_bilateral = 0;
            s.use_power_iteration = true;
            s.max_power_iteration = 20;
            s.power_iter_tolerance = 1e-6;
        }
    }
    sys.set_solver_settings(s);
    sys
}

fn scene(index: usize) -> SystemNsc {
    scene_on(index, SystemNsc::new())
}

fn measures(m: &SolverMemory) -> [f64; 5] {
    let [n, s, p] = m.step_lengths;
    [n, s, p, 1., m.lambda_max]
}

fn close(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1.)
}

#[test]
fn stateful_settings_follow_the_compiled_system() {
    let rows = rows();
    assert_eq!(rows.len(), 9 * 51);
    let mut worst: f64 = 0.;
    for index in 0..9 {
        let mut sys = scene(index);
        let first = &rows[51 * index];
        assert_eq!(state(&sys), first[10..], "scene {index} start");
        assert_eq!(measures(sys.solver_memory()), first[5..10]);
        for k in 1..=50 {
            let row = &rows[51 * index + k];
            let out = sys
                .step(STEP)
                .unwrap_or_else(|| panic!("scene {index} step {k} refused"));
            assert_eq!(
                [out.contacts as f64, out.iterations as f64],
                row[2..4],
                "scene {index} step {k}"
            );
            let mut values = vec![out.residual];
            values.extend(measures(sys.solver_memory()));
            values.extend(state(&sys));
            assert_eq!(values.len(), row.len() - 4);
            for (j, (a, b)) in values.iter().zip(&row[4..]).enumerate() {
                let e = close(*a, *b);
                worst = worst.max(e);
                assert!(e < TOL, "scene {index} step {k} value {j}: {a} vs {b}");
            }
        }
    }
    eprintln!("multicore settings: 450 steps, largest error {worst:e}");
}

#[test]
fn every_flag_changes_the_result() {
    // The same scene with the flag cleared, after 50 steps.
    let run = |index: usize, clear: fn(&mut SolverSettings)| {
        let mut on = scene(index);
        let mut off = scene(index);
        let mut s = *off.solver_settings();
        clear(&mut s);
        off.set_solver_settings(s);
        for _ in 0..50 {
            on.step(STEP).unwrap();
            off.step(STEP).unwrap();
        }
        state(&on) != state(&off)
    };
    assert!(run(0, |s| s.cache_step_length = false));
    assert!(run(3, |s| s.cache_step_length = false));
    assert!(run(6, |s| s.cache_step_length = false));
    assert!(run(1, |s| s.update_rhs = false));
    assert!(run(2, |s| s.compute_n = false));
    for index in [4, 5, 7] {
        assert!(run(index, |s| s.use_power_iteration = false));
    }
}

#[test]
fn update_rhs_in_a_normal_layout_keeps_the_right_hand_side() {
    // Build_s returns early for a NORMAL solver_mode: UpdateR rewrites the
    // normal part with the same R_full, and the result is unchanged.
    let normal = |update: bool| {
        let mut sys = scene(1);
        let mut s = *sys.solver_settings();
        s.solver_mode = Mode::Normal;
        s.update_rhs = update;
        sys.set_solver_settings(s);
        for _ in 0..20 {
            sys.step(STEP).unwrap();
        }
        state(&sys)
    };
    assert_eq!(normal(true), normal(false));
}

#[test]
fn the_compiled_update_rhs_is_refused_and_leaves_the_system_unchanged() {
    // The compiled UpdateR dereferences a null pointer.
    let mut sys = scene_on(1, SystemNsc::with_quirks(true));
    let before = (state(&sys), sys.solver_memory().clone(), sys.time());
    assert!(sys.step(STEP).is_none());
    assert_eq!(
        (state(&sys), sys.solver_memory().clone(), sys.time()),
        before
    );
    // Other solvers never call it.
    sys.change_solver_type(SolverType::Bb);
    assert!(sys.step(STEP).is_some());
}

#[test]
fn invalid_power_settings_are_refused_and_leave_the_system_unchanged() {
    let mut sys = scene(5);
    for _ in 0..3 {
        sys.step(STEP).unwrap();
    }
    let good = *sys.solver_settings();
    let before = (state(&sys), sys.solver_memory().clone(), sys.time());
    for bad in [
        |s: &mut SolverSettings| s.max_power_iteration = -1,
        |s: &mut SolverSettings| s.max_power_iteration = 10_001,
        |s: &mut SolverSettings| s.power_iter_tolerance = f64::NAN,
        |s: &mut SolverSettings| s.power_iter_tolerance = f64::INFINITY,
    ] {
        let mut s = good;
        bad(&mut s);
        sys.set_solver_settings(s);
        assert!(sys.step(STEP).is_none());
        assert_eq!(
            (state(&sys), sys.solver_memory().clone(), sys.time()),
            before
        );
    }
    // Without the power iteration they are not read.
    let mut s = good;
    s.use_power_iteration = false;
    s.max_power_iteration = -1;
    sys.set_solver_settings(s);
    assert!(sys.step(STEP).is_some());
}

#[test]
fn a_new_solver_restarts_the_power_vector() {
    let mut sys = scene(5);
    sys.step(STEP).unwrap();
    assert_eq!(sys.solver_memory().power_vector().len(), 12);
    let lambda = sys.solver_memory().lambda_max;
    sys.change_solver_type(SolverType::Apgd);
    assert!(sys.solver_memory().power_vector().is_empty());
    // lambda_max stays in the measures.
    assert_eq!(sys.solver_memory().lambda_max, lambda);
}

#[test]
fn a_settings_change_of_solver_type_restarts_the_power_vector_unless_compiled() {
    // The documented system makes a new solver object when the settings
    // name another solver type, so the next power iteration starts from
    // ones: a change to BB and back to the type of the scene between two
    // steps moves the second step away from the one without the change.
    let run = |quirks: bool, change: bool| {
        let mut sys = scene_on(5, SystemNsc::with_quirks(quirks));
        sys.step(STEP).unwrap();
        let s = *sys.solver_settings();
        if change {
            let other = SolverSettings {
                solver_type: if s.solver_type == SolverType::Bb {
                    SolverType::Apgd
                } else {
                    SolverType::Bb
                },
                ..s
            };
            sys.set_solver_settings(other);
            assert_eq!(sys.solver_memory().power_vector().is_empty(), !quirks);
            sys.set_solver_settings(s);
        }
        // The same type keeps the vector.
        sys.set_solver_settings(s);
        assert_eq!(
            sys.solver_memory().power_vector().is_empty(),
            change && !quirks
        );
        sys.step(STEP).unwrap();
        (state(&sys), sys.solver_memory().clone())
    };
    let (kept, restarted) = (run(false, false), run(false, true));
    assert_ne!(kept, restarted);
    // ChangeSolverType restarts it the same way.
    let mut changed = scene(5);
    changed.step(STEP).unwrap();
    let kind = changed.solver_settings().solver_type;
    changed.change_solver_type(kind);
    changed.step(STEP).unwrap();
    assert_eq!(
        (state(&changed), changed.solver_memory().clone()),
        restarted
    );
    // The compiled system keeps its solver object and the vector.
    assert_eq!(run(true, true), run(true, false));
}

#[test]
fn solver_types_without_a_solver_are_refused_unchanged() {
    // ChangeSolverType (ChIterativeSolverMulticoreNSC.cpp:371-397) deletes
    // the solver, then creates one only for APGD, APGDREF, BB, SPGQP,
    // JACOBI and GAUSS_SEIDEL: for every other SolverType value the step
    // runs the deleted object. The seven values that name no solver here
    // are refused with the system unchanged; CONJUGATE_GRADIENT and
    // MINIMUM_RESIDUAL select ChSolverMulticoreCG and
    // ChSolverMulticoreMinRes, which a C++ caller installs as the solver
    // object itself.
    let unnamed = [
        SolverType::SteepestDescent,
        SolverType::GradientDescent,
        SolverType::ConjugateGradientSquared,
        SolverType::BiconjugateGradient,
        SolverType::BiconjugateGradientStab,
        SolverType::QuasiMinimumResidual,
        SolverType::Pdip,
    ];
    for quirks in [false, true] {
        let mut sys = spheres(SystemNsc::with_quirks(quirks));
        assert!(sys.change_solver_type(SolverType::Bb));
        for kind in unnamed {
            assert!(!kind.has_solver());
            assert!(!sys.change_solver_type(kind));
            assert_eq!(sys.solver_settings().solver_type, SolverType::Bb);
        }
        for kind in [SolverType::ConjugateGradient, SolverType::MinRes] {
            assert!(kind.has_solver());
            assert!(sys.change_solver_type(kind));
        }
        // The field of the settings alone: the step that reads it refuses
        // with the state kept; the compiled step runs its solver object.
        let before = state(&sys);
        let mut s = *sys.solver_settings();
        s.solver_type = SolverType::Pdip;
        sys.set_solver_settings(s);
        assert_eq!(sys.step(0.001).is_none(), !quirks);
        if !quirks {
            assert_eq!(state(&sys), before);
        }
    }
}
