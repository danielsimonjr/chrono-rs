//! 50 compiled ChSystemMulticoreSMC steps of a settling stack, a slope and
//! two bouncing spheres (src/tests/rust/multicore-smc-step.sh) replayed by
//! `SystemSmc`.
use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::smc::{AdhesionModel, Displacement, ForceModel, MAX_SHEAR};
use chrono_rs::multicore_contact::system::{ContactReport, RigidBody, SystemSmc};
use chrono_rs::physics::contact_material::ContactMaterialSmc;

/// Largest absolute difference of a state value (m, m/s, rad/s, quaternion
/// components), and difference of a contact force or torque relative to the
/// largest force of its row (absolute below 1 N), declared before any
/// comparison. The step follows the compiled operation order, so the replay
/// is expected to agree to the last bits; the bound leaves room for `sin`,
/// `cos`, `sqrt` and `powf` of the force laws.
const TOL: f64 = 1e-12;

const STEP: f64 = 5e-4;
const STEPS: usize = 50;
const SCENES: usize = 3;

fn rows() -> Vec<Vec<f64>> {
    include_str!("multicore-smc-step.csv")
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

/// The `Mat` record of the generator: friction, restitution, Young's
/// modulus, Poisson ratio, rolling and spinning friction, constant, DMT and
/// Perko adhesion, kn, kt, gn, gt.
fn material(p: [f32; 13]) -> ContactMaterialSmc {
    let mut m = ContactMaterialSmc::default();
    m.friction.static_friction = p[0];
    m.friction.sliding_friction = p[0];
    m.friction.restitution = p[1];
    m.young_modulus = p[2];
    m.poisson_ratio = p[3];
    m.friction.rolling_friction = p[4];
    m.friction.spinning_friction = p[5];
    m.constant_adhesion = p[6];
    m.adhesion_mult_dmt = p[7];
    m.adhesion_s_perko = p[8];
    [m.kn, m.kt, m.gn, m.gt] = [p[9], p[10], p[11], p[12]];
    m
}

fn shape(shape: ModelShape, position: Vec3, rotation: Quat) -> ShapeInstance {
    ShapeInstance {
        shape,
        position,
        rotation,
    }
}

fn sphere(radius: f64) -> ShapeInstance {
    shape(ModelShape::Sphere { radius }, Vec3::ZERO, Quat::IDENTITY)
}

fn boxed(size: Vec3) -> ModelShape {
    ModelShape::Box { half: size * 0.5 }
}

#[allow(clippy::too_many_arguments)]
fn body(
    sys: &mut SystemSmc,
    mass: f64,
    moments: Vec3,
    products: Vec3,
    position: Vec3,
    rotation: Quat,
    velocity: Vec3,
    omega: Vec3,
    shapes: &[(ShapeInstance, ContactMaterialSmc)],
) {
    let mut b = RigidBody::new(mass, moments, products, position, rotation).unwrap();
    assert!(b.set_velocity(velocity));
    // SetRot keeps the quaternion derivative: set the spin after it.
    assert!(b.set_angular_velocity_parent(omega));
    sys.add_body(b, shapes).unwrap();
}

fn ground(sys: &mut SystemSmc, mat: ContactMaterialSmc, size: Vec3, rotation: Quat) {
    let mut g = RigidBody::new(
        100.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::ZERO,
        Quat::IDENTITY,
    )
    .unwrap();
    g.set_fixed(true);
    let offset = rotate(rotation, Vec3::new(0., 0., -0.1));
    sys.add_body(g, &[(shape(boxed(size), offset, rotation), mat)])
        .unwrap();
}

/// The three scenes of the generator, ready to step.
fn scene(index: usize) -> SystemSmc {
    scene_with(index, SystemSmc::new())
}

fn scene_with(index: usize, mut sys: SystemSmc) -> SystemSmc {
    // Setup sets the envelope back to zero.
    sys.collision_mut().set_envelope(0.005).unwrap();
    let mut s = *sys.solver_settings();
    let unit = Quat::IDENTITY;
    let zero = Vec3::ZERO;
    let k = [2e5, 2e5, 40., 20.];
    match index {
        0 => {
            s.smc.model = ForceModel::Hertz;
            s.smc.displacement = Displacement::MultiStep;
            s.smc.adhesion = AdhesionModel::Constant;
            let floor = material([
                0.6, 0.3, 1e7, 0.3, 0., 0., 0., 0., 0., k[0], k[1], k[2], k[3],
            ]);
            let cube = material([
                0.5, 0.4, 2e7, 0.25, 0., 0., 0.05, 0., 0., k[0], k[1], k[2], k[3],
            ]);
            let ball = material([
                0.3, 0.5, 5e6, 0.35, 0.02, 0.01, 0., 0., 0., k[0], k[1], k[2], k[3],
            ]);
            ground(&mut sys, floor, Vec3::new(4., 4., 0.2), unit);
            let h = [0.0998, 0.2994, 0.4991];
            let dx = [0., 0.012, -0.009];
            for k in 0..3 {
                let kf = k as f64;
                let p = Vec3::new(dx[k], 0.004 * kf, h[k]);
                let i = Vec3::new(0.0067, 0.0067, 0.0067);
                let shapes = [(shape(boxed(Vec3::new(0.2, 0.2, 0.2)), zero, unit), cube)];
                body(
                    &mut sys,
                    1.0 + 0.2 * kf,
                    i,
                    zero,
                    p,
                    about(2, 0.05 * kf),
                    zero,
                    zero,
                    &shapes,
                );
            }
            for k in 0..2 {
                let kf = k as f64;
                let p = Vec3::new(0.4 + 0.25 * kf, 0.1 * kf, 0.0997 + 0.0001 * kf);
                let i = Vec3::new(0.002, 0.002, 0.002);
                let v = Vec3::new(-0.2 * kf, 0.05, 0.);
                let w = Vec3::new(0., 0., 0.5 * kf);
                body(
                    &mut sys,
                    0.5,
                    i,
                    zero,
                    p,
                    unit,
                    v,
                    w,
                    &[(sphere(0.1), ball)],
                );
            }
        }
        1 => {
            s.smc.model = ForceModel::Hooke;
            s.smc.displacement = Displacement::OneStep;
            s.smc.adhesion = AdhesionModel::Dmt;
            s.smc.use_material_properties = false;
            s.smc.characteristic_velocity = 0.5;
            s.use_full_inertia_tensor = false;
            let tilt = about(1, 0.3);
            let slope = material([
                0.4, 0.3, 1e7, 0.3, 0., 0., 0., 0.2, 0., 1e5, 8e4, 400., 300.,
            ]);
            let ball = material([
                0.7, 0.3, 1e7, 0.3, 0., 0., 0., 0.1, 0., 2e5, 1e5, 600., 200.,
            ]);
            let cube = material([
                0.25, 0.3, 1e7, 0.3, 0., 0., 0., 0., 0., 1.5e5, 1.2e5, 500., 250.,
            ]);
            ground(&mut sys, slope, Vec3::new(4., 2., 0.2), tilt);
            let on = |x: f64, y: f64, h: f64| rotate(tilt, Vec3::new(x, y, h));
            let i = Vec3::new(0.0032, 0.0032, 0.0032);
            body(
                &mut sys,
                0.8,
                i,
                zero,
                on(0., 0., 0.09995),
                tilt,
                zero,
                zero,
                &[(sphere(0.1), ball)],
            );
            let (i, xy) = (
                Vec3::new(0.004, 0.005, 0.006),
                Vec3::new(0.0004, -0.0002, 0.0003),
            );
            let q = cross(tilt, about(2, 0.2));
            let shapes = [(shape(boxed(Vec3::new(0.16, 0.12, 0.16)), zero, unit), cube)];
            let w = Vec3::new(0., 0., 1.2);
            body(
                &mut sys,
                1.5,
                i,
                xy,
                on(0.4, 0.2, 0.07995),
                q,
                zero,
                w,
                &shapes,
            );
            let i = Vec3::new(0.00048, 0.00048, 0.00048);
            let (v, w) = (Vec3::new(0.3, 0., 0.), Vec3::new(0., 2., 0.));
            body(
                &mut sys,
                0.3,
                i,
                zero,
                on(-0.5, -0.1, 0.05995),
                unit,
                v,
                w,
                &[(sphere(0.06), ball)],
            );
        }
        3 => {
            // The rolling box: bodies added by `rolling_box`.
            s.smc.model = ForceModel::Hertz;
            s.smc.displacement = Displacement::MultiStep;
            s.smc.adhesion = AdhesionModel::Constant;
        }
        _ => {
            s.smc.model = ForceModel::Flores;
            s.smc.displacement = Displacement::MultiStep;
            s.smc.adhesion = AdhesionModel::Perko;
            let floor = material([
                0.5, 0.6, 2e6, 0.3, 0., 0., 0., 0., 0.5, k[0], k[1], k[2], k[3],
            ]);
            let ball = material([
                0.4, 0.7, 1e6, 0.3, 0.01, 0., 0., 0., 0.2, k[0], k[1], k[2], k[3],
            ]);
            ground(&mut sys, floor, Vec3::new(2., 2., 0.2), unit);
            let i = Vec3::new(1e-4, 1e-4, 1e-4);
            let (v, w) = (Vec3::new(0.2, 0., -1.), Vec3::new(0., 3., 0.));
            body(
                &mut sys,
                0.1,
                i,
                zero,
                Vec3::new(0., 0., 0.0502),
                unit,
                v,
                w,
                &[(sphere(0.05), ball)],
            );
            let i = Vec3::new(1.2e-4, 1.2e-4, 1.2e-4);
            let (v, w) = (Vec3::new(0., -0.1, -1.4), Vec3::new(1., 0., 0.));
            let p = Vec3::new(0.3, 0.1, 0.0506);
            body(
                &mut sys,
                0.12,
                i,
                zero,
                p,
                about(0, 0.4),
                v,
                w,
                &[(sphere(0.05), ball)],
            );
        }
    }
    assert!(sys.set_solver_settings(s));
    sys
}

fn state(sys: &SystemSmc) -> Vec<f64> {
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

/// Compare one step with its row; returns the largest state and force
/// errors.
fn compare(sys: &SystemSmc, row: &[f64], what: &str) -> (f64, f64) {
    let s = state(sys);
    let nb = sys.bodies().len();
    assert_eq!(row.len(), 4 + 19 * nb, "{what}");
    let mut worst = (0f64, 0f64);
    for (j, (a, b)) in s.iter().zip(&row[4..]).enumerate() {
        let e = (a - b).abs();
        worst.0 = worst.0.max(e);
        assert!(e < TOL, "{what} value {j}: {a} vs {b}");
    }
    let forces = sys.contact_forces();
    let expected = &row[4 + 13 * nb..];
    let scale = expected.iter().fold(1f64, |m, x| m.max(x.abs()));
    for (j, (a, b)) in forces.iter().zip(expected).enumerate() {
        let e = (a - b).abs() / scale;
        worst.1 = worst.1.max(e);
        assert!(e < TOL, "{what} force {j}: {a} vs {b}");
    }
    worst
}

#[test]
fn stack_slope_and_bounce_follow_the_compiled_system() {
    let rows = rows();
    assert_eq!(rows.len(), SCENES * (STEPS + 1));
    let mut worst = (0f64, 0f64);
    let mut freed = false;
    for (index, chunk) in rows.chunks(STEPS + 1).enumerate() {
        let mut sys = scene(index);
        for (k, row) in chunk.iter().enumerate() {
            assert_eq!(row[..2], [index as f64, k as f64]);
            if k > 0 {
                let report = sys.step(STEP).unwrap();
                assert_eq!(report.contacts as f64, row[2], "scene {index} step {k}");
                assert_eq!(report.overflows as f64, row[3], "scene {index} step {k}");
                assert_eq!(sys.contacts().len(), report.contacts);
                assert_eq!(sys.contact_materials().len(), report.contacts);
            }
            let (s, f) = compare(&sys, row, &format!("scene {index} step {k}"));
            worst = (worst.0.max(s), worst.1.max(f));
            // The bounce frees every history slot once its contacts end.
            if index == 2 && k > 0 && row[2] == 0. && chunk[k - 1][2] > 0. {
                assert!(sys.history().iter().all(|h| h.neighbor == [-1; 3]));
                freed = true;
            }
        }
        // MultiStep keeps the slots of the touching stack; OneStep and the
        // bounce, airborne at the end, leave every slot free.
        let used = sys.history().iter().filter(|h| h.neighbor[0] != -1).count();
        assert_eq!(sys.history().len(), MAX_SHEAR * sys.bodies().len());
        assert_eq!(used > 0, index == 0, "scene {index}: {used} slots in use");
    }
    assert!(freed);
    eprintln!(
        "multicore SMC step: 150 steps, largest state error {:e}, force error {:e}",
        worst.0, worst.1
    );
}

#[test]
fn rejected_steps_and_settings_leave_the_system_unchanged() {
    let mut sys = scene(0);
    sys.step(STEP).unwrap();
    let (before, time, history) = (state(&sys), sys.time(), sys.history().to_vec());
    let forces = sys.contact_forces();
    for dt in [0., -STEP, f64::NAN, f64::INFINITY] {
        assert!(sys.step(dt).is_none());
    }
    // Too many contacts: the 16 contacts of the stack against a limit of 15.
    assert!(sys.set_contact_limit(15));
    assert!(sys.step(STEP).is_none());
    assert!(!sys.set_contact_limit(1 << 20));
    assert!(sys.set_contact_limit(16));
    // Settings that the force kernel refuses are refused at once.
    let good = *sys.solver_settings();
    let mut bad = good;
    bad.smc.model = ForceModel::Flores;
    bad.smc.characteristic_velocity = 0.;
    assert!(!sys.set_solver_settings(bad));
    bad = good;
    bad.smc.min_slip_velocity = -1.;
    assert!(!sys.set_solver_settings(bad));
    bad.smc.min_slip_velocity = f64::NAN;
    assert!(!sys.set_solver_settings(bad));
    assert_eq!(*sys.solver_settings(), good);
    assert!(!sys.set_gravity(Vec3::new(0., f64::NAN, 0.)));
    assert_eq!(state(&sys), before);
    assert_eq!(sys.time(), time);
    assert_eq!(sys.history(), history);
    assert_eq!(sys.contact_forces(), forces);
    // An invalid material adds nothing.
    let count = sys.bodies().len();
    let b = RigidBody::new(
        1.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::ZERO,
        Quat::IDENTITY,
    )
    .unwrap();
    let m = ContactMaterialSmc {
        poisson_ratio: 0.7,
        ..Default::default()
    };
    assert!(sys.add_body(b, &[(sphere(0.1), m)]).is_none());
    assert_eq!(sys.bodies().len(), count);
    // The replay goes on as compiled.
    sys.step(STEP).unwrap();
    assert_eq!(state(&sys), rows()[2][4..4 + 13 * count]);
}

#[test]
fn free_bodies_follow_semi_implicit_euler_and_the_gyroscopic_torque() {
    let unit = Quat::new(1., 0., 0., 0.);
    let mut sys = SystemSmc::new();
    // Free fall: v1 = -0.0981, z1 = 1 - 0.000981, v2 = -0.1962, z2 = z1 - 0.001962.
    let mut b = RigidBody::new(
        2.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::new(0., 0., 1.),
        unit,
    )
    .unwrap();
    sys.add_body(b.clone(), &[]).unwrap();
    // A spin of 2 rad/s about the parent Z axis turns 0.5 rad per 0.25 s step.
    b = RigidBody::new(
        1.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::new(5., 0., 0.),
        unit,
    )
    .unwrap();
    assert!(b.set_angular_velocity_parent(Vec3::new(0., 0., 2.)));
    sys.add_body(b, &[]).unwrap();
    // Anisotropic inertia: w x Jw = (1, 1, 1) x (1, 2, 3) = (1, -2, 1).
    b = RigidBody::new(
        1.,
        Vec3::new(1., 2., 3.),
        Vec3::ZERO,
        Vec3::new(-5., 0., 0.),
        unit,
    )
    .unwrap();
    assert!(b.set_angular_velocity_local(Vec3::new(1., 1., 1.)));
    sys.add_body(b, &[]).unwrap();
    sys.step(0.01).unwrap();
    let w = sys.bodies()[2].angular_velocity_local();
    let want = Vec3::new(1. - 0.01, 1. + 0.01, 1. - 0.01 / 3.);
    assert!((w - want).norm() < 1e-13, "{w:?}");
    sys.step(0.01).unwrap();
    let f = &sys.bodies()[0];
    assert!((f.velocity().z + 0.1962).abs() < 1e-15);
    assert!((f.position().z - (1. - 0.000981 - 0.001962)).abs() < 1e-15);
    assert!((sys.time() - 0.02).abs() < 1e-17);
    let mut sys = SystemSmc::new();
    assert!(sys.set_gravity(Vec3::ZERO));
    let mut b = RigidBody::new(1., Vec3::new(1., 1., 1.), Vec3::ZERO, Vec3::ZERO, unit).unwrap();
    assert!(b.set_angular_velocity_parent(Vec3::new(0., 0., 2.)));
    sys.add_body(b, &[]).unwrap();
    sys.step(0.25).unwrap();
    let q = sys.bodies()[0].rotation();
    assert!((q.w - 0.25f64.cos()).abs() < 1e-15 && (q.z - 0.25f64.sin()).abs() < 1e-15);
    let w = sys.bodies()[0].angular_velocity_parent();
    assert!((w.z - 2.).abs() < 1e-14 && w.x.abs() < 1e-15 && w.y.abs() < 1e-15);
}

#[test]
fn poses_time_families_and_one_body_load() {
    let unit = Quat::new(1., 0., 0., 0.);
    let mut b = RigidBody::new(1., Vec3::new(1., 1., 1.), Vec3::ZERO, Vec3::ZERO, unit).unwrap();
    // SetPos and SetRot refuse non-finite values and norms outside 0.5 to 1.5.
    assert!(!b.set_position(Vec3::new(f64::NAN, 0., 0.)));
    assert!(!b.set_rotation(Quat::new(1.6, 0., 0., 0.)));
    assert!(!b.set_rotation(Quat::new(0.4, 0., 0., 0.)));
    assert!(!b.set_rotation(Quat::new(f64::INFINITY, 0., 0., 0.)));
    assert_eq!((b.position(), b.rotation()), (Vec3::ZERO, unit));
    assert!(b.set_position(Vec3::new(0., 0., 0.18)));
    let near = Quat::new(0.999999, 0., 0., 0.001);
    assert!(b.set_rotation(near));
    assert_eq!(
        (b.position(), b.rotation()),
        (Vec3::new(0., 0., 0.18), near)
    );
    let mut sys = SystemSmc::new();
    assert!(!sys.set_time(f64::NAN));
    assert!(sys.set_time(3.));
    assert_eq!(sys.time(), 3.);
    // Two spheres overlapping by 2 cm: family 2 that does not collide with
    // family 2 gives no contact; the default family does.
    let m = ContactMaterialSmc::default();
    let ball = |x: f64| {
        RigidBody::new(
            1.,
            Vec3::new(1., 1., 1.),
            Vec3::ZERO,
            Vec3::new(x, 0., 0.),
            unit,
        )
        .unwrap()
    };
    for (family, mask, contacts) in [(2i16, 0x7fff & !2i16, 0usize), (1, 0x7fff, 1)] {
        let mut sys = SystemSmc::new();
        assert!(sys.set_gravity(Vec3::ZERO));
        for x in [0., 0.18] {
            sys.add_body_in_family(ball(x), family, mask, &[(sphere(0.1), m)])
                .unwrap();
        }
        assert_eq!(sys.step(1e-4).unwrap().contacts, contacts);
        let all = sys.contact_forces();
        for i in 0..2 {
            let (f, t) = sys.contact_load(i);
            assert_eq!(
                [f.x, f.y, f.z, t.x, t.y, t.z].as_slice(),
                &all[6 * i..6 * i + 6]
            );
        }
        assert_eq!(sys.contact_load(2), (Vec3::ZERO, Vec3::ZERO));
        assert_eq!(sys.contact_load(usize::MAX), (Vec3::ZERO, Vec3::ZERO));
        if contacts == 1 {
            assert!(sys.contact_load(1).0.x > 0.);
        }
    }
}

#[test]
fn history_follows_the_displacement_model_and_new_bodies() {
    // OneStep discards the history; MultiStep then starts from free slots:
    // every contact opens a slot with zero duration.
    let mut sys = scene(0);
    for _ in 0..5 {
        sys.step(STEP).unwrap();
    }
    assert!(sys.history().iter().any(|h| h.neighbor[0] != -1));
    let mut s = *sys.solver_settings();
    s.smc.displacement = Displacement::OneStep;
    assert!(sys.set_solver_settings(s));
    sys.step(STEP).unwrap();
    assert!(sys.history().iter().all(|h| *h == Default::default()));
    s.smc.displacement = Displacement::MultiStep;
    assert!(sys.set_solver_settings(s));
    sys.step(STEP).unwrap();
    // The slots of the spheres (bodies 4 and 5), one point per contact.
    let spheres = &sys.history()[4 * MAX_SHEAR..];
    let used: Vec<_> = spheres.iter().filter(|h| h.neighbor[0] != -1).collect();
    assert!(!used.is_empty() && used.iter().all(|h| h.duration == 0.));
    sys.step(STEP).unwrap();
    let spheres = &sys.history()[4 * MAX_SHEAR..];
    let used: Vec<_> = spheres.iter().filter(|h| h.neighbor[0] != -1).collect();
    assert!(!used.is_empty() && used.iter().all(|h| h.duration == STEP));
    // A body added after a step: no force until the next step, and its own
    // MAX_SHEAR slots from then on.
    let b = RigidBody::new(
        0.5,
        Vec3::new(0.002, 0.002, 0.002),
        Vec3::ZERO,
        Vec3::new(1.5, 0., 0.0998),
        Quat::IDENTITY,
    )
    .unwrap();
    let ball = material([0.3, 0.5, 5e6, 0.35, 0., 0., 0., 0., 0., 2e5, 2e5, 40., 20.]);
    let n = sys.add_body(b, &[(sphere(0.1), ball)]).unwrap();
    assert_eq!(sys.contact_forces()[6 * n..], [0.; 6]);
    sys.step(STEP).unwrap();
    assert_eq!(sys.history().len(), MAX_SHEAR * (n + 1));
    let f = sys.contact_forces();
    // The floor pushes the new ball, 0.2 mm deep, up.
    assert!(f[6 * n + 2] > 0., "{:?}", &f[6 * n..]);
    assert!(sys.history()[MAX_SHEAR * n..]
        .iter()
        .any(|h| h.neighbor[0] == 0));
}

#[test]
fn contact_points_of_one_shape_pair_share_a_history_slot() {
    // ChIterativeSolverMulticoreSMC.cpp:206 keys the history on the body
    // and shape pair: the four corners of the lowest box on the floor share
    // one slot, which the first corner opens and the other three extend by
    // a step each, all in the first step of the contact.
    let mut sys = scene(0);
    sys.step(STEP).unwrap();
    let corners = sys.contacts().iter().filter(|c| c.bodies == (0, 1)).count();
    assert_eq!(corners, 4);
    let slots: Vec<_> = sys.history()[MAX_SHEAR..2 * MAX_SHEAR]
        .iter()
        .filter(|h| h.neighbor[0] != -1)
        .collect();
    assert_eq!(slots.len(), 1);
    assert_eq!(slots[0].neighbor, [0, 1, 0]);
    // The documented duration advances once per pair and step: the slot
    // opens with zero duration.
    assert_eq!(slots[0].duration, 0.);
    sys.step(STEP).unwrap();
    assert_eq!(sys.history()[MAX_SHEAR].duration, STEP);
    // The compiled kernel extends it for each of the other three corners.
    let mut sys = scene_with(0, SystemSmc::with_quirks(true));
    sys.step(STEP).unwrap();
    assert_eq!(sys.history()[MAX_SHEAR].duration, 3. * STEP);
    sys.step(STEP).unwrap();
    assert_eq!(sys.history()[MAX_SHEAR].duration, 7. * STEP);
}

/// The box of src/tests/rust/multicore-smc-roll.sh on four corners, with
/// rolling and spinning friction.
fn rolling_box(sys: SystemSmc) -> SystemSmc {
    let mut sys = scene_with(3, sys);
    let floor = material([0.6, 0.3, 1e7, 0.3, 0.2, 0.1, 0., 0., 0., 2e5, 2e5, 40., 20.]);
    let cube = material([
        0.5, 0.4, 2e7, 0.25, 0.2, 0.1, 0., 0., 0., 2e5, 2e5, 40., 20.,
    ]);
    ground(&mut sys, floor, Vec3::new(4., 4., 0.2), Quat::IDENTITY);
    let shapes = [(
        shape(boxed(Vec3::new(0.2, 0.2, 0.2)), Vec3::ZERO, Quat::IDENTITY),
        cube,
    )];
    body(
        &mut sys,
        1.,
        Vec3::new(0.0067, 0.0067, 0.0067),
        Vec3::ZERO,
        Vec3::new(0., 0., 0.0998),
        Quat::IDENTITY,
        Vec3::new(0.05, 0., 0.),
        Vec3::new(0.3, 0.2, 0.8),
        &shapes,
    );
    sys
}

#[test]
fn rolling_friction_of_a_box_on_four_corners_follows_the_compiled_duration() {
    let rows: Vec<Vec<f64>> = include_str!("multicore-smc-roll.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 81);
    let mut compiled = rolling_box(SystemSmc::with_quirks(true));
    let mut documented = rolling_box(SystemSmc::new());
    let mut worst = (0f64, 0f64);
    let mut first_difference = None;
    for (k, row) in rows.iter().enumerate() {
        assert_eq!(row[..2], [0., k as f64]);
        if k > 0 {
            let report = compiled.step(STEP).unwrap();
            assert_eq!(
                (report.contacts as f64, report.overflows as f64),
                (row[2], row[3]),
                "step {k}"
            );
            documented.step(STEP).unwrap();
            // One shared slot: 4k - 1 steps compiled, k - 1 documented.
            let kf = k as f64;
            let slot = |sys: &SystemSmc| sys.history()[MAX_SHEAR].duration;
            assert!((slot(&compiled) - (4. * kf - 1.) * STEP).abs() < 1e-15);
            assert!((slot(&documented) - (kf - 1.) * STEP).abs() < 1e-15);
        }
        let (s, f) = compare(&compiled, row, &format!("step {k}"));
        worst = (worst.0.max(s), worst.1.max(f));
        if first_difference.is_none() && state(&documented) != state(&compiled) {
            first_difference = Some(k);
        }
    }
    // Rolling and spinning friction start once the duration passes the
    // collision time: four times later in the documented order, so the two
    // agree over the first steps and then part.
    let k = first_difference.expect("the documented duration changes the motion");
    assert!(k > 1 && k < 80, "first difference at step {k}");
    eprintln!(
        "multicore SMC roll: 80 steps, largest state error {:e}, force error {:e}; documented order parts at step {k}",
        worst.0, worst.1
    );
}

#[test]
fn a_twenty_first_shape_pair_overflows_the_history() {
    // 21 small spheres of one body rest on the floor: each pair takes one of
    // the MAX_SHEAR = 20 slots of the body, the last one finds none.
    let mut sys = SystemSmc::new();
    let mut s = *sys.solver_settings();
    s.smc.displacement = Displacement::MultiStep;
    assert!(sys.set_solver_settings(s));
    let m = material([0.5, 0.4, 1e7, 0.3, 0., 0., 0., 0., 0., 2e5, 2e5, 40., 20.]);
    ground(&mut sys, m, Vec3::new(4., 4., 0.2), Quat::IDENTITY);
    let shapes: Vec<_> = (0..21)
        .map(|k| {
            let p = Vec3::new(0.05 * k as f64 - 0.5, 0., 0.);
            (
                shape(ModelShape::Sphere { radius: 0.02 }, p, Quat::IDENTITY),
                m,
            )
        })
        .collect();
    let i = Vec3::new(0.01, 0.01, 0.01);
    let p = Vec3::new(0., 0., 0.0199);
    body(
        &mut sys,
        1.,
        i,
        Vec3::ZERO,
        p,
        Quat::IDENTITY,
        Vec3::ZERO,
        Vec3::ZERO,
        &shapes,
    );
    let report = sys.step(STEP).unwrap();
    assert_eq!((report.contacts, report.overflows), (21, 1));
    assert_eq!(sys.total_overflows(), 1);
    assert!(sys.history()[MAX_SHEAR..]
        .iter()
        .all(|h| h.neighbor[0] == 0));
    sys.step(STEP).unwrap();
    assert_eq!(sys.total_overflows(), 2);
}

fn contact_rows(scene: usize, step: usize) -> (Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let rows: Vec<Vec<f64>> = include_str!("multicore-contacts.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == scene as f64 && r[1] == step as f64)
        .collect();
    rows.into_iter().partition(|r| r[2] == 0.)
}

fn report_values(c: &ContactReport) -> Vec<f64> {
    [c.point_a, c.point_b]
        .iter()
        .flat_map(|v| [v.x, v.y, v.z])
        .chain(c.plane.iter().flatten().copied())
        .chain([c.distance, c.effective_radius])
        .chain([c.force, c.torque].iter().flat_map(|v| [v.x, v.y, v.z]))
        .collect()
}

#[test]
fn reported_contacts_and_body_forces_follow_the_compiled_container() {
    // ReportAllContacts and GetContactableForce / GetContactableTorque of
    // ChContactContainerMulticore every 10 steps of the stack and the slope
    // (scenes 2 and 3 of the table), with the compiled frame of the torque.
    let mut worst: f64 = 0.;
    let mut seen = 0;
    for index in 0..2 {
        let mut sys = scene_with(index, SystemSmc::with_quirks(true));
        for k in 1..=STEPS {
            sys.step(STEP).unwrap();
            if k % 10 != 0 {
                continue;
            }
            let (contacts, bodies) = contact_rows(index + 2, k);
            let report = sys.report_contacts().unwrap();
            assert_eq!(report.len(), contacts.len(), "scene {index} step {k}");
            for (c, row) in report.iter().zip(&contacts) {
                assert_eq!([c.bodies[0] as f64, c.bodies[1] as f64], row[4..6]);
                // Forces relative to the largest of the row, 1 N at least.
                let scale = row[23..].iter().fold(1f64, |m, x| m.max(x.abs()));
                for (j, (a, b)) in report_values(c).iter().zip(&row[6..]).enumerate() {
                    let e = (a - b).abs() / if j >= 17 { scale } else { b.abs().max(1.) };
                    worst = worst.max(e);
                    assert!(e < TOL, "scene {index} step {k} value {j}: {a} vs {b}");
                }
                seen += 1;
            }
            let forces = sys.contact_forces();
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
    assert_eq!(seen, 106);
    eprintln!("multicore SMC contacts: {seen} reports, largest error {worst:e}");
}

#[test]
fn the_reported_torque_uses_the_frame_of_the_force() {
    // Two spheres pressed on the floor, without rolling or spinning
    // friction: the kernel's torque on a sphere is the moment of the force
    // about its center, so the torque at the contact point is zero in the
    // frame at the start of the step. The compiled container moves the
    // torque with the frame after the step, off by the motion of the step.
    let build = |quirks: bool| {
        let mut sys = SystemSmc::with_quirks(quirks);
        let m = material([0.5, 0.4, 1e7, 0.3, 0., 0., 0., 0., 0., 2e5, 2e5, 40., 20.]);
        ground(&mut sys, m, Vec3::new(4., 4., 0.2), Quat::IDENTITY);
        let i = Vec3::new(0.002, 0.002, 0.002);
        for k in 0..2 {
            let p = Vec3::new(0.3 * k as f64, 0., 0.0998);
            let (v, w) = (Vec3::new(0.5, 0.2, 0.), Vec3::new(1., -2., 3.));
            body(
                &mut sys,
                0.5,
                i,
                Vec3::ZERO,
                p,
                Quat::IDENTITY,
                v,
                w,
                &[(sphere(0.1), m)],
            );
        }
        sys.step(STEP).unwrap();
        sys.report_contacts().unwrap()
    };
    let (documented, compiled) = (build(false), build(true));
    assert_eq!(documented.len(), 2);
    for (d, c) in documented.iter().zip(&compiled) {
        assert_eq!((d.force, d.point_b), (c.force, c.point_b));
        let f = d.force.dot(d.force).sqrt();
        assert!(
            d.torque.dot(d.torque).sqrt() < 1e-14 * f * 0.1,
            "{:?}",
            d.torque
        );
        assert!(
            c.torque.dot(c.torque).sqrt() > 1e-6 * f * 0.1,
            "{:?}",
            c.torque
        );
        // The floor pushes the sphere (body B) along the normal from A to
        // B, the x axis of the plane.
        assert!(d.force.x > 0.);
    }
}

#[test]
fn a_system_takes_as_many_bodies_as_the_smc_step() {
    // The SMC history holds MAX_SMC_BODIES bodies; the system takes as many
    // and steps them, and refuses one more with nothing added.
    use chrono_rs::multicore_contact::smc::MAX_SMC_BODIES;
    let mut sys = SystemSmc::new();
    let body = |i: usize| {
        RigidBody::new(
            1.,
            Vec3::new(0.1, 0.1, 0.1),
            Vec3::ZERO,
            Vec3::new(i as f64, 0., 0.),
            Quat::IDENTITY,
        )
        .unwrap()
    };
    for i in 0..MAX_SMC_BODIES {
        assert_eq!(sys.add_body(body(i), &[]), Some(i), "body {i}");
    }
    assert_eq!(sys.add_body(body(MAX_SMC_BODIES), &[]), None);
    assert_eq!(sys.bodies().len(), MAX_SMC_BODIES);
    assert!(sys.step(STEP).is_some());
    let v = sys.bodies()[MAX_SMC_BODIES - 1].velocity();
    assert!((v.z + 9.81 * STEP).abs() < 1e-12, "{v:?}");
}
