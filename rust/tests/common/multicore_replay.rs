//! Scene parts shared by the ChSystemMulticoreNSC replays of
//! multicore-resistance, multicore-inertia and multicore-assembly: the
//! settings of their generators, bodies built in the operation order of the
//! C++ setters, and the per-contact columns that the generators print.
#![allow(dead_code)]

use chrono_rs::collision::system::{ModelShape, Narrowphase, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::constraints::orthogonalize;
use chrono_rs::multicore_contact::settings::SolverSettings;
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::ContactMaterialNsc;

/// The material of the generators: friction 0.45, rolling 1/32 and the
/// given spinning friction, all single precision as `SetFriction` stores them.
pub fn material(spinning: f32) -> ContactMaterialNsc {
    let mut m = ContactMaterialNsc::default();
    m.friction.set_friction(0.45);
    m.friction.rolling_friction = 1. / 32.;
    m.friction.spinning_friction = spinning;
    m
}

/// A system with the settings of the generators: gravity (0, 0, -10),
/// APGD with 4 normal, 8 sliding and `spinning` spinning iterations,
/// tolerance 0.001, alpha 0, recovery speed 10000, full inertia, the PRIMS
/// narrowphase, envelope 0.01 and 5 × 5 × 5 bins.
pub fn system(mode: Mode, spinning: u32) -> SystemNsc {
    let mut sys = SystemNsc::new();
    assert!(sys.set_gravity(Vec3::new(0., 0., -10.)));
    sys.set_solver_settings(SolverSettings {
        solver_mode: mode,
        max_iteration_normal: 4,
        max_iteration_sliding: 8,
        max_iteration_spinning: spinning,
        tolerance: 0.001,
        alpha: 0.,
        contact_recovery_speed: 10000.,
        use_full_inertia_tensor: true,
        ..SolverSettings::default()
    });
    let c = sys.collision_mut();
    c.set_narrowphase(Narrowphase::Prims);
    c.set_envelope(0.01).unwrap();
    c.set_grid_resolution([5, 5, 5]).unwrap();
    sys
}

/// A body as the generators set it up: `SetMass`, `SetInertiaXX`,
/// `SetInertiaXY`, `SetRot`, `SetPos`, `SetPosDt` and then
/// `SetAngVelParent`.
pub fn body(
    mass: f64,
    moments: Vec3,
    products: Vec3,
    position: Vec3,
    rotation: Quat,
    velocity: Vec3,
    omega: Vec3,
) -> RigidBody {
    let mut b = RigidBody::new(mass, moments, products, position, rotation).unwrap();
    assert!(b.set_velocity(velocity));
    assert!(b.set_angular_velocity_parent(omega));
    b
}

pub fn sphere(radius: f64) -> ShapeInstance {
    ShapeInstance {
        shape: ModelShape::Sphere { radius },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    }
}

pub fn cuboid(half: Vec3) -> ShapeInstance {
    ShapeInstance {
        shape: ModelShape::Box { half },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    }
}

/// `ChQuaternion` of four components, normalized as `Normalize` does it
/// (`Scale(1 / length)`).
pub fn normalized(w: f64, x: f64, y: f64, z: f64) -> Quat {
    let s = 1. / (w * w + x * x + y * y + z * z).sqrt();
    Quat::new(w * s, x * s, y * s, z * s)
}

/// `ChQuaternion::Rotate` (the matrix polynomial of Chrono core).
pub fn rotate(q: Quat, v: Vec3) -> Vec3 {
    let Quat { w, x, y, z } = q;
    let m = [
        [
            2. * (w * w + x * x) - 1.,
            2. * (x * y - w * z),
            2. * (x * z + w * y),
        ],
        [
            2. * (x * y + w * z),
            2. * (w * w + y * y) - 1.,
            2. * (y * z - w * x),
        ],
        [
            2. * (x * z - w * y),
            2. * (y * z + w * x),
            2. * (w * w + z * z) - 1.,
        ],
    ];
    Vec3::new(
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    )
}

/// `GetAngVelParent` of a body, rad/s.
pub fn omega_parent(b: &RigidBody) -> Vec3 {
    rotate(b.rotation(), b.angular_velocity_local())
}

/// The twelve columns of each contact of the last step as the generators
/// print them, with body indices shifted by `offset`: the higher and the
/// lower index, the depth, the normal, the force impulse u γn + v γu + w γv
/// and, when `spinning`, the couple u γs + v γr1 + w γr2 (zero otherwise),
/// each turned from the lower to the higher body.
pub fn contact_columns(sys: &SystemNsc, offset: f64, spinning: bool) -> Vec<f64> {
    let gamma = sys.impulses();
    let n = sys.contacts().len();
    let mut out = Vec::new();
    for (i, c) in sys.contacts().iter().enumerate() {
        let (a, b) = c.bodies;
        let sign = if a < b { 1. } else { -1. };
        let u = c.normal;
        let (v, w) = orthogonalize(u);
        let combine = |g: [f64; 3]| {
            let x = u * g[0] + v * g[1] + w * g[2];
            x * sign
        };
        out.extend([a.max(b) as f64 - offset, a.min(b) as f64 - offset, c.depth]);
        let u_s = u * sign;
        out.extend([u_s.x, u_s.y, u_s.z]);
        let f = combine([gamma[i], gamma[n + 2 * i], gamma[n + 2 * i + 1]]);
        out.extend([f.x, f.y, f.z]);
        let t = if spinning {
            let r = 3 * (n + i);
            combine([gamma[r], gamma[r + 1], gamma[r + 2]])
        } else {
            Vec3::ZERO
        };
        out.extend([t.x, t.y, t.z]);
    }
    out
}

/// Compare `got` with `expected` column by column within `tol`, keeping
/// the largest difference in `worst`.
pub fn compare(got: &[f64], expected: &[f64], tol: f64, what: &str, worst: &mut f64) {
    assert_eq!(got.len(), expected.len(), "{what}: column count");
    for (j, (a, e)) in got.iter().zip(expected).enumerate() {
        let err = (a - e).abs();
        *worst = worst.max(err);
        assert!(err <= tol, "{what} column {j}: {a} vs {e}");
    }
}

pub fn push(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}
