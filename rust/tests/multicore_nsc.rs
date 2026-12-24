//! 50 compiled ChSystemMulticoreNSC steps of a settling stack and a slope
//! (src/tests/rust/multicore-nsc.sh) replayed by `SystemNsc`.
use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::settings::{SolverSettings, SolverType};
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::ContactMaterialNsc;

/// Largest absolute difference of a state value (m, m/s, rad/s, quaternion
/// components) and relative difference of the residual, declared before
/// any comparison. The step follows the compiled operation order, so the
/// replay is expected to agree to the last bits; the bound leaves room for
/// `sin` and `cos` of the rotation increment.
const TOL: f64 = 1e-12;

const STEP: f64 = 0.005;

fn rows() -> Vec<Vec<f64>> {
    include_str!("multicore-nsc.csv")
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

/// The two scenes of the generator, ready to step.
fn scene(index: usize) -> SystemNsc {
    let mut sys = build(index, SystemNsc::new());
    if index == 1 {
        assert!(sys.change_solver_type(SolverType::Bb));
    }
    sys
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

#[test]
fn stack_and_slope_follow_the_compiled_system() {
    let rows = rows();
    assert_eq!(rows.len(), 102);
    let mut worst: f64 = 0.;
    for (index, chunk) in rows.chunks(51).enumerate() {
        let mut sys = scene(index);
        for (k, row) in chunk.iter().enumerate() {
            assert_eq!(row[..2], [index as f64, k as f64]);
            if k > 0 {
                let report = sys.step(STEP).unwrap();
                assert_eq!(report.contacts as f64, row[2], "scene {index} step {k}");
                assert_eq!(report.iterations as f64, row[3], "scene {index} step {k}");
                let rel = (report.residual - row[4]).abs() / row[4].abs().max(1e-300);
                assert!(
                    rel < TOL,
                    "scene {index} step {k}: residual {} vs {}",
                    report.residual,
                    row[4]
                );
            }
            let s = state(&sys);
            assert_eq!(s.len(), row.len() - 5);
            for (j, (a, b)) in s.iter().zip(&row[5..]).enumerate() {
                let e = (a - b).abs();
                worst = worst.max(e);
                assert!(e < TOL, "scene {index} step {k} value {j}: {a} vs {b}");
            }
        }
    }
    eprintln!("multicore NSC: 100 steps, largest error {worst:e}");
}

#[test]
fn the_settings_field_selects_the_solver_unless_compiled() {
    // Settings that name BB without ChangeSolverType: the documented system
    // steps with BB (the reference), the compiled one keeps the APGD object
    // of the constructor and steps as a documented system with APGD.
    let with = |quirks: bool, kind: SolverType| {
        let mut sys = build(1, SystemNsc::with_quirks(quirks));
        let mut s = *sys.solver_settings();
        s.solver_type = kind;
        sys.set_solver_settings(s);
        sys
    };
    let reference = rows();
    let (mut documented, mut compiled, mut apgd) = (
        with(false, SolverType::Bb),
        with(true, SolverType::Bb),
        with(false, SolverType::Apgd),
    );
    for k in 1..=5 {
        let d = documented.step(STEP).unwrap();
        assert_eq!(d.residual, reference[51 + k][4]);
        assert_eq!(state(&documented), reference[51 + k][5..]);
        assert_eq!(compiled.step(STEP).unwrap(), apgd.step(STEP).unwrap());
        assert_eq!(state(&compiled), state(&apgd));
    }
    assert_ne!(state(&compiled), state(&documented));
    // ChangeSolverType makes both agree.
    let mut changed = with(true, SolverType::Apgd);
    assert!(changed.change_solver_type(SolverType::Bb));
    assert_eq!(changed.solver_settings().solver_type, SolverType::Bb);
    changed.step(STEP).unwrap();
    assert_eq!(state(&changed), reference[52][5..]);
}

#[test]
fn rejected_steps_and_inputs_leave_the_system_unchanged() {
    let mut sys = scene(0);
    sys.step(STEP).unwrap();
    let before = state(&sys);
    let time = sys.time();
    for dt in [0., -STEP, f64::NAN, f64::INFINITY] {
        assert!(sys.step(dt).is_none());
    }
    // Refused solver settings: the solve fails after the collision.
    let mut s = *sys.solver_settings();
    s.use_power_iteration = true;
    s.power_iter_tolerance = f64::NAN;
    let good = *sys.solver_settings();
    sys.set_solver_settings(s);
    assert!(sys.step(STEP).is_none());
    sys.set_solver_settings(good);
    assert_eq!(state(&sys), before);
    assert_eq!(sys.time(), time);
    // Invalid bodies and materials are refused before anything is added.
    let q = Quat::IDENTITY;
    for (mass, moments) in [
        (0., Vec3::new(1., 1., 1.)),
        (f64::NAN, Vec3::new(1., 1., 1.)),
        (1., Vec3::ZERO),
    ] {
        assert!(RigidBody::new(mass, moments, Vec3::ZERO, Vec3::ZERO, q).is_none());
    }
    assert!(RigidBody::new(
        1.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::ZERO,
        Quat::new(2., 0., 0., 0.)
    )
    .is_none());
    let count = sys.bodies().len();
    let body = RigidBody::new(1., Vec3::new(1., 1., 1.), Vec3::ZERO, Vec3::ZERO, q).unwrap();
    let mut bad = material(0.5, 0., 0., 0.);
    bad.compliance = -1.;
    let ball = shape(ModelShape::Sphere { radius: 0.1 }, Vec3::ZERO, q);
    assert!(sys.add_body(body.clone(), &[(ball.clone(), bad)]).is_none());
    let flat = shape(ModelShape::Sphere { radius: -0.1 }, Vec3::ZERO, q);
    assert!(sys
        .add_body(body.clone(), &[(flat, material(0.5, 0., 0., 0.))])
        .is_none());
    assert_eq!(sys.bodies().len(), count);
    let mut b = body;
    assert!(!b.set_velocity(Vec3::new(f64::NAN, 0., 0.)));
    assert!(!b.set_angular_velocity_parent(Vec3::new(0., f64::INFINITY, 0.)));
    assert_eq!(b.velocity(), Vec3::ZERO);
    assert_eq!(b.angular_velocity_local(), Vec3::ZERO);
    assert!(!sys.set_gravity(Vec3::new(0., 0., f64::NAN)));
    sys.step(STEP).unwrap();
}

#[test]
fn stages_without_iterations_are_skipped_and_the_residual_is_kept() {
    // The slope with no spinning iterations: the spinning stage does not
    // run, so the residual is the one of the sliding stage, not the 10e30
    // with which a solve of zero iterations would start.
    let mut sys = scene(1);
    let mut s = *sys.solver_settings();
    s.max_iteration_spinning = 0;
    sys.set_solver_settings(s);
    let report = sys.step(STEP).unwrap();
    assert_eq!(report.iterations, 15 + 25);
    assert!(report.residual < 1., "{}", report.residual);
    // A sphere above a floor: no contact, no solve, residual 0; in contact a
    // residual; without collision it keeps the residual of its last solve.
    let mut sys = SystemNsc::new();
    sys.collision_mut().set_envelope(0.005).unwrap();
    // Tilted gravity drags the sphere along the floor against friction.
    assert!(sys.set_gravity(Vec3::new(6., 0., -9.81)));
    ground(&mut sys, material(0.5, 0., 0., 0.), Quat::IDENTITY);
    let ball = (
        shape(
            ModelShape::Sphere { radius: 0.1 },
            Vec3::ZERO,
            Quat::IDENTITY,
        ),
        material(0.5, 0., 0., 0.),
    );
    let p = Vec3::new(0., 0., 0.12);
    body(
        &mut sys,
        1.,
        Vec3::new(0.004, 0.004, 0.004),
        Vec3::ZERO,
        p,
        Quat::IDENTITY,
        Vec3::ZERO,
        Vec3::ZERO,
        &[ball],
    );
    let first = sys.step(STEP).unwrap();
    assert_eq!(
        (first.contacts, first.iterations, first.residual),
        (0, 0, 0.)
    );
    let mut last = first;
    for _ in 0..40 {
        last = sys.step(STEP).unwrap();
    }
    assert!(
        last.contacts > 0 && last.iterations > 0 && last.residual > 0.,
        "{last:?}"
    );
    assert!(sys.contact_forces().unwrap()[8] > 0.);
    // Without collision the ball has no contact and nothing is solved.
    sys.body_mut(1).unwrap().enable_collision(false);
    let away = sys.step(STEP).unwrap();
    assert_eq!(
        (away.contacts, away.iterations, away.residual),
        (0, 0, last.residual)
    );
    assert_eq!(sys.contact_forces().unwrap(), vec![0.; 12]);
}

/// Rows of multicore-contacts.csv for one scene and step: the contact rows
/// and the body rows.
fn contact_rows(scene: usize, step: usize) -> (Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let rows: Vec<Vec<f64>> = include_str!("multicore-contacts.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == scene as f64 && r[1] == step as f64)
        .collect();
    rows.into_iter().partition(|r| r[2] == 0.)
}

#[test]
fn reported_contacts_and_body_forces_follow_the_compiled_container() {
    // ReportAllContacts and GetContactableForce / GetContactableTorque of
    // ChContactContainerMulticore every 10 steps of both scenes.
    let mut worst: f64 = 0.;
    let mut seen = 0;
    for index in 0..2 {
        let mut sys = scene(index);
        assert_eq!(sys.report_contacts().unwrap(), []);
        for k in 1..=50 {
            sys.step(STEP).unwrap();
            if k % 10 != 0 {
                continue;
            }
            let (contacts, bodies) = contact_rows(index, k);
            let report = sys.report_contacts().unwrap();
            assert_eq!(report.len(), contacts.len(), "scene {index} step {k}");
            assert!(!report.is_empty());
            for (c, row) in report.iter().zip(&contacts) {
                assert_eq!([c.bodies[0] as f64, c.bodies[1] as f64], row[4..6]);
                let values: Vec<f64> = [c.point_a, c.point_b]
                    .iter()
                    .flat_map(|v| [v.x, v.y, v.z])
                    .chain(c.plane.iter().flatten().copied())
                    .chain([c.distance, c.effective_radius])
                    .chain([c.force, c.torque].iter().flat_map(|v| [v.x, v.y, v.z]))
                    .collect();
                for (j, (a, b)) in values.iter().zip(&row[6..]).enumerate() {
                    let e = (a - b).abs() / b.abs().max(1.);
                    worst = worst.max(e);
                    assert!(e < TOL, "scene {index} step {k} value {j}: {a} vs {b}");
                }
                seen += 1;
            }
            let forces = sys.contact_forces().unwrap();
            assert_eq!(bodies.len() * 6, forces.len());
            for row in &bodies {
                let b = row[3] as usize;
                for (a, e) in forces[6 * b..6 * b + 6].iter().zip(&row[4..]) {
                    assert!(
                        (a - e).abs() <= TOL * e.abs().max(1.),
                        "body {b}: {a} vs {e}"
                    );
                }
            }
        }
    }
    assert_eq!(seen, 110);
    eprintln!("multicore NSC contacts: {seen} reports, largest error {worst:e}");
}

#[test]
fn bodies_outside_the_active_box_stay_asleep() {
    // use_aabb_active: a body whose bounding box (shape plus envelope)
    // misses the active box is inactive and keeps its pose; touching the
    // box face counts as overlap (GetOverlappingAABB compares with <=).
    let (x_touch, x_left) = (3.0, -3.0);
    let r = 0.1;
    let env = 0.005;
    let build = |active: bool| {
        let mut sys = SystemNsc::new();
        sys.collision_mut().set_envelope(env).unwrap();
        let ball = (
            shape(ModelShape::Sphere { radius: r }, Vec3::ZERO, Quat::IDENTITY),
            material(0.5, 0., 0., 0.),
        );
        let i = Vec3::new(0.002, 0.002, 0.002);
        for x in [0., 10., x_touch, x_left] {
            let p = Vec3::new(x, 0., 1.);
            body(
                &mut sys,
                1.,
                i,
                Vec3::ZERO,
                p,
                Quat::IDENTITY,
                Vec3::ZERO,
                Vec3::ZERO,
                std::slice::from_ref(&ball),
            );
        }
        if active {
            // The box ends where the bounding box of the third ball starts
            // and starts where that of the fourth ends.
            let (lo, hi) = (x_left + (r + env), x_touch - (r + env));
            sys.collision_mut()
                .enable_active_box(Vec3::new(lo, -1., 0.), Vec3::new(hi, 1., 2.))
                .unwrap();
        }
        sys.step(STEP).unwrap();
        sys.bodies()
            .iter()
            .map(|b| b.position().z)
            .collect::<Vec<_>>()
    };
    let free = build(false);
    let boxed = build(true);
    assert!(free.iter().all(|&z| z < 1.));
    assert_eq!(boxed[0], free[0]);
    assert_eq!(boxed[1], 1.);
    assert_eq!(boxed[2], free[2]);
    assert_eq!(boxed[3], free[3]);
}

#[test]
fn reported_forces_follow_the_last_stage_that_ran() {
    // ReportAllContacts reads the layout of local_solver_mode, the last
    // stage that ran: a NORMAL step reports normal forces only, and a
    // SPINNING step whose spinning stage has no iterations reports no
    // torque.
    let mut normal = scene(0);
    let mut s = *normal.solver_settings();
    s.solver_mode = Mode::Normal;
    (s.max_iteration_normal, s.max_iteration_sliding) = (30, 0);
    normal.set_solver_settings(s);
    for _ in 0..10 {
        normal.step(STEP).unwrap();
    }
    let report = normal.report_contacts().unwrap();
    assert!(!report.is_empty());
    assert!(report
        .iter()
        .all(|c| c.force.y == 0. && c.force.z == 0. && c.torque == Vec3::ZERO));
    assert!(report.iter().any(|c| c.force.x > 0.));

    // Over 50 steps of the slope: tangential forces without the spinning
    // stage, torques with it.
    let run = |spinning: bool| {
        let mut sys = scene(1);
        let mut s = *sys.solver_settings();
        if !spinning {
            s.max_iteration_spinning = 0;
        }
        sys.set_solver_settings(s);
        let mut reports = Vec::new();
        for _ in 0..50 {
            sys.step(STEP).unwrap();
            reports.extend(sys.report_contacts().unwrap());
        }
        reports
    };
    let sliding = run(false);
    assert!(sliding.iter().all(|c| c.torque == Vec3::ZERO));
    assert!(sliding.iter().any(|c| c.force.y != 0. || c.force.z != 0.));
    assert!(run(true).iter().any(|c| c.torque != Vec3::ZERO));
}

#[test]
fn a_stale_spinning_layout_reports_within_the_impulses_of_the_step() {
    // local_solver_mode stays at the last stage that ran. A SLIDING step
    // whose stages all have zero iterations keeps SPINNING from the step
    // before, but its impulses have the SLIDING layout (3 per contact).
    // ChContactContainerMulticore.cpp:115 then reads past gamma_u; the
    // port reports no torque for a layout that the step did not store.
    let mut sys = scene(1);
    for _ in 0..10 {
        sys.step(STEP).unwrap();
    }
    assert_eq!(sys.solver_settings().local_solver_mode, Mode::Spinning);
    let mut s = *sys.solver_settings();
    s.solver_mode = Mode::Sliding;
    (s.max_iteration_normal, s.max_iteration_sliding) = (0, 0);
    s.max_iteration_spinning = 0;
    sys.set_solver_settings(s);
    sys.step(STEP).unwrap();
    let nc = sys.contacts().len();
    assert!(nc > 0);
    assert_eq!(sys.impulses().len(), 3 * nc);
    let report = sys.report_contacts().unwrap();
    assert_eq!(report.len(), nc);
    assert!(report.iter().all(|c| c.torque == Vec3::ZERO));
}

#[test]
fn a_step_with_contacts_and_no_stage_keeps_the_residual() {
    // PerformStabilization returns at once without bilateral rows, and no
    // stage runs with zero iterations each: measures.solver.residual keeps
    // the value of the last solve, although the step has contacts.
    let mut sys = scene(0);
    let mut last = sys.step(STEP).unwrap();
    for _ in 0..9 {
        last = sys.step(STEP).unwrap();
    }
    assert!(last.contacts > 0 && last.residual > 0., "{last:?}");
    let mut s = *sys.solver_settings();
    (s.max_iteration_normal, s.max_iteration_sliding) = (0, 0);
    (s.max_iteration_spinning, s.max_iteration_bilateral) = (0, 0);
    sys.set_solver_settings(s);
    let idle = sys.step(STEP).unwrap();
    assert!(idle.contacts > 0);
    assert_eq!((idle.iterations, idle.residual), (0, last.residual));
}

#[test]
fn a_mesh_takes_its_material_for_each_face_and_the_contact_limit_is_inclusive() {
    // A mesh stores one collision shape per face, each with the material of
    // the mesh: a floor of two triangles under a sphere of another material.
    let mut sys = SystemNsc::new();
    let mut floor = RigidBody::new(
        1.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::ZERO,
        Quat::IDENTITY,
    )
    .unwrap();
    floor.set_fixed(true);
    let (a, b, c, d) = (
        Vec3::new(-1., -1., 0.),
        Vec3::new(1., -1., 0.),
        Vec3::new(1., 1., 0.),
        Vec3::new(-1., 1., 0.),
    );
    let mesh = ModelShape::TriangleMesh(vec![[a, b, c], [a, c, d]]);
    let grip = material(0.8, 0., 0., 0.);
    let slick = material(0.2, 0., 0., 0.);
    let s = |shape| shape_at(shape, Vec3::ZERO);
    sys.add_body(floor, &[(s(mesh), grip)]).unwrap();
    let ball = RigidBody::new(
        1.,
        Vec3::new(0.004, 0.004, 0.004),
        Vec3::ZERO,
        Vec3::new(0.3, 0.2, 0.099),
        Quat::IDENTITY,
    )
    .unwrap();
    let sphere = ModelShape::Sphere { radius: 0.1 };
    sys.add_body(ball, &[(s(sphere), slick)]).unwrap();
    sys.step(STEP).unwrap();
    assert!(!sys.contacts().is_empty());
    let mu = f64::from(0.2_f32).min(f64::from(0.8_f32));
    for m in sys.contact_materials() {
        assert_eq!(m.friction[0], mu);
    }
    let limit = chrono_rs::multicore_contact::solver::MAX_CONTACTS;
    assert!(sys.set_contact_limit(limit));
    assert!(!sys.set_contact_limit(limit + 1));
}

fn shape_at(model: ModelShape, position: Vec3) -> ShapeInstance {
    shape(model, position, Quat::IDENTITY)
}

#[test]
fn a_moving_body_outside_the_active_box_keeps_its_pose_and_velocity() {
    // AdvanceDynamics scatters and integrates active bodies only: a body
    // outside the active box keeps its pose and its velocity, even when it
    // moves.
    let mut sys = SystemNsc::new();
    let ball = (
        shape(
            ModelShape::Sphere { radius: 0.1 },
            Vec3::ZERO,
            Quat::IDENTITY,
        ),
        material(0.5, 0., 0., 0.),
    );
    let (p, v, w) = (
        Vec3::new(10., 0., 1.),
        Vec3::new(1., -0.5, 0.25),
        Vec3::new(0.3, 0., 2.),
    );
    let i = Vec3::new(0.002, 0.002, 0.002);
    body(
        &mut sys,
        1.,
        i,
        Vec3::ZERO,
        p,
        Quat::IDENTITY,
        v,
        w,
        std::slice::from_ref(&ball),
    );
    sys.collision_mut()
        .enable_active_box(Vec3::new(-1., -1., -1.), Vec3::new(1., 1., 2.))
        .unwrap();
    let before = sys.bodies()[0].clone();
    sys.step(STEP).unwrap();
    assert_eq!(sys.bodies()[0], before);
}
