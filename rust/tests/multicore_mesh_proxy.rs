//! Replay of multicore-mesh-proxy.csv (src/tests/rust/multicore-mesh-proxy.sh):
//! the moving mesh interface of `ChVehicleCosimTerrainNodeGranularOMP`, one
//! proxy body per triangle whose vertices `set_body_triangles` moves before
//! every step, under three falling spheres, in a ChSystemMulticoreNSC with
//! free proxies and a ChSystemMulticoreSMC with fixed proxies.

use chrono_rs::collision::system::{ModelShape, Narrowphase, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::settings::SolverSettings;
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc, SystemSmc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::{ContactMaterialNsc, ContactMaterialSmc};

const TABLE: &str = include_str!("multicore-mesh-proxy.csv");
/// Largest absolute difference of a state value (m, m/s, rad/s, quaternion
/// components), declared before any comparison; the replay follows the
/// compiled operation order and the bound leaves room for `sqrt` and `powf`.
const TOL: f64 = 1e-12;
const STEP: f64 = 1e-3;
const STEPS: usize = 60;
const FACES: [[usize; 3]; 8] = [
    [0, 1, 4],
    [0, 4, 3],
    [1, 2, 5],
    [1, 5, 4],
    [3, 4, 7],
    [3, 7, 6],
    [4, 5, 8],
    [4, 8, 7],
];
/// `SetFamily(1)` and `DisallowCollisionsWith(1)` of the proxies.
const PROXY_FAMILY: (i16, i16) = (1 << 1, 0x7fff & !(1 << 1));

fn vertex(i: usize, t: f64) -> Vec3 {
    Vec3::new(
        -0.2 + 0.2 * (i % 3) as f64,
        -0.2 + 0.2 * (i / 3) as f64,
        (0.1 + 0.05 * i as f64) * t,
    )
}

fn speed(i: usize) -> Vec3 {
    Vec3::new(0., 0., 0.1 + 0.05 * i as f64)
}

/// `UpdateMeshProxy` for face `it` at time `t`: pose and velocity of the
/// proxy and its vertices relative to the centroid.
fn proxy(it: usize, t: f64) -> (Vec3, Vec3, [Vec3; 3]) {
    let [a, b, c] = FACES[it];
    let (pa, pb, pc) = (vertex(a, t), vertex(b, t), vertex(c, t));
    let pos = (pa + pb + pc) * (1. / 3.);
    let vel = (speed(a) + speed(b) + speed(c)) * (1. / 3.);
    (pos, vel, [pa - pos, pb - pos, pc - pos])
}

fn move_body(b: &mut RigidBody, pos: Vec3, vel: Vec3) {
    assert!(b.set_pose(pos, Quat::IDENTITY));
    assert!(b.set_velocity(vel));
    assert!(b.set_angular_velocity_local(Vec3::ZERO));
}

macro_rules! update {
    ($sys:expr, $t:expr) => {
        for it in 0..8 {
            let (pos, vel, tri) = proxy(it, $t);
            move_body($sys.body_mut(it).unwrap(), pos, vel);
            assert!($sys.set_body_triangles(it, &[tri]));
        }
    };
}

fn proxy_body(fixed: bool) -> RigidBody {
    let mass = 2. / 8.;
    let mut b = RigidBody::new(
        mass,
        Vec3::new(0.1, 0.1, 0.1) * (1e-3 * mass),
        Vec3::ZERO,
        Vec3::ZERO,
        Quat::IDENTITY,
    )
    .unwrap();
    b.set_fixed(fixed);
    b.enable_collision(true);
    b
}

fn triangle() -> ShapeInstance {
    let len = 0.1;
    ShapeInstance {
        shape: ModelShape::Triangle([
            Vec3::new(len, 0., 0.),
            Vec3::new(0., len, 0.),
            Vec3::new(0., 0., len),
        ]),
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    }
}

fn ball(k: usize) -> (RigidBody, ShapeInstance) {
    let start = [
        Vec3::new(-0.07, -0.05, 0.051),
        Vec3::new(0.11, 0.02, 0.056),
        Vec3::new(0.01, 0.12, 0.062),
    ];
    let mut b = RigidBody::new(
        0.4,
        Vec3::new(4e-4, 4e-4, 4e-4),
        Vec3::ZERO,
        start[k],
        Quat::IDENTITY,
    )
    .unwrap();
    assert!(b.set_velocity(Vec3::new(0.1 * k as f64, -0.05, -0.3)));
    b.enable_collision(true);
    let s = ShapeInstance {
        shape: ModelShape::Sphere { radius: 0.05 },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    (b, s)
}

fn nsc(mu: f32) -> ContactMaterialNsc {
    let mut m = ContactMaterialNsc::default();
    m.friction.set_friction(mu);
    m
}

fn smc(mu: f32, young: f32) -> ContactMaterialSmc {
    let mut m = ContactMaterialSmc::default();
    m.friction.static_friction = mu;
    m.friction.sliding_friction = mu;
    m.young_modulus = young;
    m
}

fn nsc_scene() -> SystemNsc {
    let mut sys = SystemNsc::new();
    assert!(sys.set_gravity(Vec3::new(0., 0., -9.81)));
    sys.set_solver_settings(SolverSettings {
        solver_mode: Mode::Sliding,
        max_iteration_normal: 0,
        max_iteration_sliding: 50,
        max_iteration_spinning: 0,
        max_iteration_bilateral: 0,
        tolerance: 1e-4,
        ..SolverSettings::default()
    });
    let c = sys.collision_mut();
    c.set_envelope(0.005).unwrap();
    c.set_narrowphase(Narrowphase::Hybrid);
    c.set_grid_resolution([4, 4, 2]).unwrap();
    for it in 0..8 {
        assert_eq!(
            sys.add_body(proxy_body(false), &[(triangle(), nsc(0.6))]),
            Some(it)
        );
        assert!(sys
            .collision_mut()
            .set_family(it, PROXY_FAMILY.0, PROXY_FAMILY.1));
    }
    for k in 0..3 {
        let (b, s) = ball(k);
        sys.add_body(b, &[(s, nsc(0.3))]).unwrap();
    }
    update!(sys, 0.);
    sys
}

fn smc_scene() -> SystemSmc {
    let mut sys = SystemSmc::new();
    assert!(sys.set_gravity(Vec3::new(0., 0., -9.81)));
    let c = sys.collision_mut();
    c.set_envelope(0.005).unwrap();
    c.set_narrowphase(Narrowphase::Hybrid);
    c.set_grid_resolution([4, 4, 2]).unwrap();
    for it in 0..8 {
        assert_eq!(
            sys.add_body(proxy_body(true), &[(triangle(), smc(0.6, 1e7))]),
            Some(it)
        );
        assert!(sys
            .collision_mut()
            .set_family(it, PROXY_FAMILY.0, PROXY_FAMILY.1));
    }
    for k in 0..3 {
        let (b, s) = ball(k);
        sys.add_body(b, &[(s, smc(0.3, 2e7))]).unwrap();
    }
    update!(sys, 0.);
    sys
}

fn state(bodies: &[RigidBody]) -> Vec<f64> {
    bodies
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

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn compare(got: &[f64], row: &[f64], what: &str) -> f64 {
    assert_eq!(got.len(), row.len() - 3, "{what}");
    let mut worst = 0f64;
    for (j, (a, e)) in got.iter().zip(&row[3..]).enumerate() {
        let err = (a - e).abs();
        worst = worst.max(err);
        assert!(err <= TOL, "{what} value {j}: {a} vs {e}");
    }
    worst
}

#[test]
fn moving_mesh_proxies_follow_the_compiled_systems() {
    let rows = rows();
    assert_eq!(rows.len(), 2 * (STEPS + 1));
    let mut worst = 0f64;
    let mut touching = [0usize; 2];
    let mut a = nsc_scene();
    let mut b = smc_scene();
    for k in 0..=STEPS {
        let t = k as f64 * STEP;
        for scene in 0..2 {
            let row = &rows[scene * (STEPS + 1) + k];
            assert_eq!(row[..2], [scene as f64, k as f64]);
            if k > 0 {
                let contacts = if scene == 0 {
                    let n = a.step(STEP).unwrap().contacts;
                    update!(a, t);
                    n
                } else {
                    let n = b.step(STEP).unwrap().contacts;
                    update!(b, t);
                    n
                };
                assert_eq!(contacts as f64, row[2], "scene {scene} step {k}");
                touching[scene] += usize::from(contacts > 0);
            }
            let got = if scene == 0 {
                state(a.bodies())
            } else {
                state(b.bodies())
            };
            worst = worst.max(compare(&got, row, &format!("scene {scene} step {k}")));
        }
    }
    assert!(touching[0] > 50 && touching[1] > 15, "{touching:?}");
    eprintln!("multicore mesh proxy: 120 steps, largest error {worst:e}");
}

#[test]
fn the_mesh_must_move_for_the_replay() {
    // Without the vertex updates the spheres meet the initial triangles of
    // CreateMeshProxy, and the state parts from the compiled one.
    let rows = rows();
    let mut sys = nsc_scene();
    let mut parted = false;
    for (k, row) in rows.iter().enumerate().take(STEPS + 1).skip(1) {
        sys.step(STEP).unwrap();
        let t = k as f64 * STEP;
        for it in 0..8 {
            let (pos, vel, _) = proxy(it, t);
            move_body(sys.body_mut(it).unwrap(), pos, vel);
        }
        parted |= state(sys.bodies()) != row[3..];
    }
    assert!(parted);
}

#[test]
fn invalid_triangles_are_refused_with_the_mesh_unchanged() {
    let mut sys = nsc_scene();
    let before = sys.collision_mut().shapes().to_vec();
    let (_, _, tri) = proxy(0, 0.);
    let degenerate = [tri[0], tri[0], tri[1]];
    let nan = [tri[0], tri[1], Vec3::new(f64::NAN, 0., 0.)];
    assert!(!sys.set_body_triangles(0, &[degenerate]));
    assert!(!sys.set_body_triangles(0, &[nan]));
    // One triangle per proxy; a sphere body has none.
    assert!(!sys.set_body_triangles(0, &[tri, tri]));
    assert!(!sys.set_body_triangles(0, &[]));
    assert!(!sys.set_body_triangles(8, &[tri]));
    assert!(sys.set_body_triangles(8, &[]));
    assert!(!sys.set_body_triangles(99, &[tri]));
    assert!(!sys.collision_mut().set_family(99, 1, 1));
    assert_eq!(sys.collision_mut().shapes(), before);
    // The replay goes on as compiled.
    sys.step(STEP).unwrap();
    update!(sys, STEP);
    compare(&state(sys.bodies()), &rows()[1], "after rejections");
}
