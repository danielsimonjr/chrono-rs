//! One `ChSystemMulticoreNSC` per instance ([`SystemNsc`]). Inputs and
//! outputs pass through DATA.
use super::geometry::DATA;
use crate::collision::system::{ModelShape, ShapeInstance};
use crate::math::{Quat, Vec3};
use crate::multicore_contact::settings::SolverType;
use crate::multicore_contact::system::{RigidBody, SystemNsc};
use crate::multicore_contact::Mode;
use crate::physics::contact_material::ContactMaterialNsc;
use std::cell::RefCell;

/// Values of one body record and of one shape record of
/// [`multicore_nsc_add_body`], the largest shape count of one body and the
/// largest contact count of one step, which keeps the rows of a SPINNING
/// step within the Wasm memory.
const BODY: usize = 22;
const SHAPE: usize = 20;
const MAX_SHAPES: usize = 64;
const WASM_CONTACTS: usize = 8192;

thread_local! {
    static SYSTEM: RefCell<Option<SystemNsc>> = const { RefCell::new(None) };
}

const KINDS: [SolverType; 8] = [
    SolverType::Apgd,
    SolverType::ApgdRef,
    SolverType::Bb,
    SolverType::Spgqp,
    SolverType::Jacobi,
    SolverType::GaussSeidel,
    SolverType::ConjugateGradient,
    SolverType::MinRes,
];

fn code(v: f64, limit: usize) -> Option<usize> {
    (v >= 0. && v < limit as f64 && v.fract() == 0.).then_some(v as usize)
}

/// Replace the system by an empty one (`compiled_quirks` as in
/// [`SystemNsc::with_quirks`]).
#[no_mangle]
pub extern "C" fn multicore_nsc_create(compiled_quirks: bool) {
    let mut sys = SystemNsc::with_quirks(compiled_quirks);
    sys.set_contact_limit(WASM_CONTACTS);
    SYSTEM.set(Some(sys));
}

/// DATA: gravity (3), collision envelope, grid bins per axis (3, of the
/// FIXED_RESOLUTION grid), layout (0 NORMAL, 1 SLIDING,
/// 2 SPINNING), iterations of the normal, sliding and spinning stages,
/// alpha, contact recovery speed, tolerance, full inertia flag (0 or 1) and
/// the `solver_type` of the settings (0 APGD, 1 APGDREF, 2 BB, 3 SPGQP,
/// 4 Jacobi, 5 Gauss-Seidel, 6 CG, 7 MINRES). False, with nothing changed,
/// without a system or for an invalid value.
#[no_mangle]
pub extern "C" fn multicore_nsc_configure() -> bool {
    let Some(()) = DATA.with_borrow(|data| {
        let &[gx, gy, gz, envelope, bx, by, bz, layout, normal, sliding, spinning, alpha, recovery, tolerance, full, kind] = &data[..]
        else {
            return None;
        };
        let bin = |v: f64| code(v, 1 << 16).map(|n| n as u32);
        let bins = [bin(bx)?, bin(by)?, bin(bz)?];
        let mode = [Mode::Normal, Mode::Sliding, Mode::Spinning][code(layout, 3)?];
        let count = |v: f64| code(v, crate::multicore_contact::solver::MAX_ITERATIONS + 1).map(|n| n as u32);
        let full = [false, true][code(full, 2)?];
        let kind = KINDS[code(kind, 8)?];
        if !(alpha.is_finite() && alpha >= 0. && recovery.is_finite() && tolerance.is_finite() && tolerance >= 0.) {
            return None;
        }
        let (normal, sliding, spinning) = (count(normal)?, count(sliding)?, count(spinning)?);
        SYSTEM.with_borrow_mut(|slot| {
            let sys = slot.as_mut()?;
            let mut collision = sys.collision_mut().clone();
            collision.set_envelope(envelope)?;
            collision.set_grid_resolution(bins)?;
            let g = Vec3::new(gx, gy, gz);
            if !g.is_finite() {
                return None;
            }
            let mut s = *sys.solver_settings();
            s.solver_mode = mode;
            s.max_iteration_normal = normal;
            s.max_iteration_sliding = sliding;
            s.max_iteration_spinning = spinning;
            s.alpha = alpha;
            s.contact_recovery_speed = recovery;
            s.tolerance = tolerance;
            s.use_full_inertia_tensor = full;
            s.solver_type = kind;
            *sys.collision_mut() = collision;
            sys.set_gravity(g);
            sys.set_solver_settings(s);
            Some(())
        })
    }) else {
        return false;
    };
    true
}

/// `ChangeSolverType` with the codes of [`multicore_nsc_configure`].
#[no_mangle]
pub extern "C" fn multicore_nsc_change_solver(kind: u32) -> bool {
    let Some(&kind) = KINDS.get(kind as usize) else {
        return false;
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .map(|sys| sys.change_solver_type(kind))
            .is_some()
    })
}

/// Add one body. DATA holds the body: mass, moments (3) and products
/// (xy, xz, yz) of inertia, position (3), rotation wxyz (4), velocity (3),
/// angular velocity in the world frame (3), fixed and collide flags (0 or
/// 1); then `shapes` records of 20 values: type (0 sphere: radius; 1
/// ellipsoid: semi-axes; 2 box: half-lengths; 3 rounded box: half-lengths,
/// sweep; 4 cylinder: radius, height; 5 rounded cylinder: radius, height,
/// sweep; 6 capsule: radius, height; 14 cone: radius, height), four size
/// values (unused ones zero), position (3) and rotation wxyz (4) in the
/// body frame, and the material: friction, cohesion, compliance, tangential
/// compliance, rolling and spinning friction, rolling and spinning
/// compliance. Returns the body index, or -1 with nothing added.
#[no_mangle]
pub extern "C" fn multicore_nsc_add_body(shapes: usize) -> i32 {
    if shapes > MAX_SHAPES {
        return -1;
    }
    let added = DATA.with_borrow(|data| {
        if data.len() != BODY + SHAPE * shapes {
            return None;
        }
        let (b, rest) = data.split_at(BODY);
        let v3 = |s: &[f64]| Vec3::new(s[0], s[1], s[2]);
        let q4 = |s: &[f64]| Quat::new(s[0], s[1], s[2], s[3]);
        let mut body = RigidBody::new(b[0], v3(&b[1..]), v3(&b[4..]), v3(&b[7..]), q4(&b[10..]))?;
        if !body.set_velocity(v3(&b[14..])) || !body.set_angular_velocity_parent(v3(&b[17..])) {
            return None;
        }
        body.set_fixed([false, true][code(b[20], 2)?]);
        body.enable_collision([false, true][code(b[21], 2)?]);
        let mut list = Vec::with_capacity(shapes);
        for r in rest.as_chunks::<SHAPE>().0 {
            let p = &r[1..5];
            let shape = match code(r[0], 15)? {
                0 => ModelShape::Sphere { radius: p[0] },
                1 => ModelShape::Ellipsoid { semi_axes: v3(p) },
                2 => ModelShape::Box { half: v3(p) },
                3 => ModelShape::RoundedBox {
                    half: v3(p),
                    sweep: p[3],
                },
                4 => ModelShape::Cylinder {
                    radius: p[0],
                    height: p[1],
                },
                5 => ModelShape::RoundedCylinder {
                    radius: p[0],
                    height: p[1],
                    sweep: p[2],
                },
                6 => ModelShape::Capsule {
                    radius: p[0],
                    height: p[1],
                },
                14 => ModelShape::Cone {
                    radius: p[0],
                    height: p[1],
                },
                _ => return None,
            };
            let m = &r[12..20];
            if !m
                .iter()
                .all(|x| x.is_finite() && *x >= 0. && *x <= f64::from(f32::MAX))
            {
                return None;
            }
            let mut material = ContactMaterialNsc::default();
            material.friction.set_friction(m[0] as f32);
            material.cohesion = m[1] as f32;
            material.compliance = m[2] as f32;
            material.compliance_t = m[3] as f32;
            material.friction.rolling_friction = m[4] as f32;
            material.friction.spinning_friction = m[5] as f32;
            material.compliance_rolling = m[6] as f32;
            material.compliance_spinning = m[7] as f32;
            let instance = ShapeInstance {
                shape,
                position: v3(&r[5..]),
                rotation: q4(&r[8..]),
            };
            list.push((instance, material));
        }
        SYSTEM.with_borrow_mut(|slot| slot.as_mut()?.add_body(body, &list))
    });
    added.map_or(-1, |i| i as i32)
}

/// `DoStepDynamics(dt)`. On success DATA receives the contact count, the
/// iterations, the residual and the time, then 13 values per body: position,
/// rotation wxyz, velocity and angular velocity in the body frame; the
/// function returns the DATA length. It returns -1 and leaves the system
/// and DATA as they were on any error.
#[no_mangle]
pub extern "C" fn multicore_nsc_step(dt: f64) -> i32 {
    SYSTEM
        .with_borrow_mut(|slot| {
            let sys = slot.as_mut()?;
            let size = 4 + 13 * sys.bodies().len();
            let mut out = Vec::new();
            out.try_reserve_exact(size).ok()?;
            let report = sys.step(dt)?;
            out.extend([
                report.contacts as f64,
                report.iterations as f64,
                report.residual,
                sys.time(),
            ]);
            for b in sys.bodies() {
                let (p, q, v, w) = (
                    b.position(),
                    b.rotation(),
                    b.velocity(),
                    b.angular_velocity_local(),
                );
                out.extend([
                    p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
                ]);
            }
            DATA.set(out);
            Some(size as i32)
        })
        .unwrap_or(-1)
}

/// `CalculateContactForces` of the last step: DATA receives six values per
/// body (force in the world frame, torque in the body frame); returns the
/// DATA length, or -1 without a system or bodies.
#[no_mangle]
pub extern "C" fn multicore_nsc_forces() -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let forces = slot.as_ref()?.contact_forces()?;
            if forces.is_empty() {
                return None;
            }
            let n = forces.len() as i32;
            DATA.set(forces);
            Some(n)
        })
        .unwrap_or(-1)
}
