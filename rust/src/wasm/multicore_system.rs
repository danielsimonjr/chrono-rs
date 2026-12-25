//! One `ChSystemMulticoreNSC` ([`SystemNsc`]) and one
//! `ChSystemMulticoreSMC` ([`SystemSmc`]) per instance. Inputs and outputs
//! pass through DATA.
use super::geometry::DATA;
use crate::collision::system::{ModelShape, Narrowphase, ShapeInstance};
use crate::math::{Quat, Vec3};
use crate::multicore_contact::constraints::{BilateralRow, MAX_BILATERALS};
use crate::multicore_contact::links::{LinkLock, LockKind};
use crate::multicore_contact::particles::{
    ElasticSettings, FluidSettings, ParticleContainer, ParticleSettings, MAX_PARTICLES,
};
use crate::multicore_contact::settings::SolverType;
use crate::multicore_contact::shafts::{MotorVariable, Shaft, ShaftLink, ShaftSet};
use crate::multicore_contact::smc::{AdhesionModel, Displacement, ForceModel};
use crate::multicore_contact::system::{
    ContactReport, RigidBody, SmcReport, StepReport, SystemNsc, SystemSmc,
};
use crate::multicore_contact::Mode;
use crate::physics::contact_material::{ContactMaterialNsc, ContactMaterialSmc};
use std::cell::RefCell;

/// Values of one body record and of one shape record of
/// [`multicore_nsc_add_body`], the largest shape count of one body and the
/// largest contact count of one step, which keeps the rows of a SPINNING
/// step within the Wasm memory.
const BODY: usize = 22;
const SHAPE: usize = 20;
/// Values of one shape record of [`multicore_smc_system_add_body`]: the 12 values
/// of the geometry and 13 of the material.
const SMC_SHAPE: usize = 25;
const GEOMETRY: usize = 12;
/// Material values of an NSC shape record.
const NSC_MATERIAL: usize = SHAPE - GEOMETRY;
/// Values of one row of [`multicore_nsc_bilaterals`].
const BILATERAL: usize = 15;
const MAX_SHAPES: usize = 64;
const WASM_CONTACTS: usize = 8192;

thread_local! {
    pub(super) static SYSTEM: RefCell<Option<SystemNsc>> = const { RefCell::new(None) };
    pub(super) static SMC: RefCell<Option<SystemSmc>> = const { RefCell::new(None) };
}

/// The solver codes of the exports: the iterations, then the values that
/// name no solver ([`SolverType::has_solver`]), which a system refuses.
pub(super) const KINDS: [SolverType; 15] = [
    SolverType::Apgd,
    SolverType::ApgdRef,
    SolverType::Bb,
    SolverType::Spgqp,
    SolverType::Jacobi,
    SolverType::GaussSeidel,
    SolverType::ConjugateGradient,
    SolverType::MinRes,
    SolverType::SteepestDescent,
    SolverType::GradientDescent,
    SolverType::ConjugateGradientSquared,
    SolverType::BiconjugateGradient,
    SolverType::BiconjugateGradientStab,
    SolverType::QuasiMinimumResidual,
    SolverType::Pdip,
];

pub(super) fn code(v: f64, limit: usize) -> Option<usize> {
    (v >= 0. && v < limit as f64 && v.fract() == 0.).then_some(v as usize)
}

/// Replace the system by an empty one (`compiled_quirks` as in
/// [`SystemNsc::with_quirks`]). A timed step under way ends.
#[no_mangle]
pub extern "C" fn multicore_nsc_create(compiled_quirks: bool) {
    let mut sys = SystemNsc::with_quirks(compiled_quirks);
    sys.set_contact_limit(WASM_CONTACTS);
    super::multicore_run::drop_timed(false);
    SYSTEM.set(Some(sys));
}

/// DATA: gravity (3), collision envelope, grid bins per axis (3, of the
/// FIXED_RESOLUTION grid), layout (0 NORMAL, 1 SLIDING,
/// 2 SPINNING), iterations of the normal, sliding and spinning stages,
/// alpha, contact recovery speed, tolerance, full inertia flag (0 or 1),
/// the `solver_type` of the settings (0 APGD, 1 APGDREF, 2 BB, 3 SPGQP,
/// 4 Jacobi, 5 Gauss-Seidel, 6 CG, 7 MINRES), the iterations of the
/// bilateral stabilization, then `cache_step_length`,
/// `use_power_iteration` (0 or 1 each), `max_power_iteration` (0 to
/// 10000), `power_iter_tolerance` (finite), `update_rhs` and `compute_N`
/// (0 or 1 each), the narrowphase (0 MPR, 1 PRIMS, 2 hybrid),
/// `bilateral_clamp_speed` (nonnegative, m/s) and `clamp_bilaterals` (0 or
/// 1). False, with nothing changed, without a system or for an invalid
/// value.
#[no_mangle]
pub extern "C" fn multicore_nsc_configure() -> bool {
    let Some(()) = DATA.with_borrow(|data| {
        let &[gx, gy, gz, envelope, bx, by, bz, layout, normal, sliding, spinning, alpha, recovery, tolerance, full, kind, bilateral, cache, power, power_count, power_tolerance, update, stored, narrow, clamp_speed, clamp] =
            &data[..]
        else {
            return None;
        };
        let narrow = [Narrowphase::Mpr, Narrowphase::Prims, Narrowphase::Hybrid][code(narrow, 3)?];
        let clamp = [false, true][code(clamp, 2)?];
        if !(clamp_speed >= 0. && clamp_speed.is_finite()) {
            return None;
        }
        let bin = |v: f64| code(v, 1 << 16).map(|n| n as u32);
        let bins = [bin(bx)?, bin(by)?, bin(bz)?];
        let mode = [Mode::Normal, Mode::Sliding, Mode::Spinning][code(layout, 3)?];
        let count = |v: f64| code(v, crate::multicore_contact::solver::MAX_ITERATIONS + 1).map(|n| n as u32);
        let flag = |v: f64| code(v, 2).map(|n| n == 1);
        let full = flag(full)?;
        let (cache, power, update, stored) = (flag(cache)?, flag(power)?, flag(update)?, flag(stored)?);
        let power_count = count(power_count)? as i32;
        if !power_tolerance.is_finite() {
            return None;
        }
        let kind = KINDS[code(kind, KINDS.len())?];
        if !(alpha.is_finite() && alpha >= 0. && recovery.is_finite() && tolerance.is_finite() && tolerance >= 0.) {
            return None;
        }
        let (normal, sliding, spinning) = (count(normal)?, count(sliding)?, count(spinning)?);
        let bilateral = count(bilateral)?;
        SYSTEM.with_borrow_mut(|slot| {
            let sys = slot.as_mut()?;
            let mut collision = sys.collision_mut().clone();
            collision.set_envelope(envelope)?;
            collision.set_grid_resolution(bins)?;
            collision.set_narrowphase(narrow);
            let g = Vec3::new(gx, gy, gz);
            if !g.is_finite() {
                return None;
            }
            let mut s = *sys.solver_settings();
            s.solver_mode = mode;
            s.max_iteration_normal = normal;
            s.max_iteration_sliding = sliding;
            s.max_iteration_spinning = spinning;
            s.max_iteration_bilateral = bilateral;
            s.alpha = alpha;
            s.contact_recovery_speed = recovery;
            s.tolerance = tolerance;
            s.use_full_inertia_tensor = full;
            s.solver_type = kind;
            s.cache_step_length = cache;
            s.use_power_iteration = power;
            s.max_power_iteration = power_count;
            s.power_iter_tolerance = power_tolerance;
            s.update_rhs = update;
            s.compute_n = stored;
            s.bilateral_clamp_speed = clamp_speed;
            s.clamp_bilaterals = clamp;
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

/// The measures kept between steps: DATA receives the
/// `normal_apgd_step_length`, `sliding_apgd_step_length`,
/// `spinning_apgd_step_length` and `bilateral_apgd_step_length` (always 1)
/// and `lambda_max`; returns 5, or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_nsc_measures() -> i32 {
    SYSTEM.with_borrow(|slot| {
        let Some(sys) = slot.as_ref() else {
            return -1;
        };
        let m = sys.solver_memory();
        let [n, s, p] = m.step_lengths;
        DATA.set(vec![n, s, p, 1., m.lambda_max]);
        5
    })
}

/// `ChangeSolverType` with the codes of [`multicore_nsc_configure`]. False,
/// with the system unchanged, as [`SystemNsc::change_solver_type`] refuses.
#[no_mangle]
pub extern "C" fn multicore_nsc_change_solver(kind: u32) -> bool {
    let Some(&kind) = KINDS.get(kind as usize) else {
        return false;
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sys| sys.change_solver_type(kind))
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
        let body = body(b)?;
        let mut list = Vec::with_capacity(shapes);
        for r in rest.as_chunks::<SHAPE>().0 {
            list.push((shape(r)?, nsc_material(&r[GEOMETRY..])?));
        }
        SYSTEM.with_borrow_mut(|slot| slot.as_mut()?.add_body(body, &list))
    });
    added.map_or(-1, |i| i as i32)
}

// The NSC material of a shape record: friction, cohesion, compliance,
// tangential compliance, rolling and spinning friction, rolling and
// spinning compliance.
pub(super) fn nsc_material(m: &[f64]) -> Option<ContactMaterialNsc> {
    if m.len() != NSC_MATERIAL || !m.iter().all(|&x| material_value(x)) {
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
    Some(material)
}

// The SMC material of a shape record (see multicore_smc_system_add_body).
pub(super) fn smc_material(m: &[f64]) -> Option<ContactMaterialSmc> {
    if m.len() != SMC_SHAPE - GEOMETRY || !m.iter().all(|&x| material_value(x)) {
        return None;
    }
    let f = |x: f64| x as f32;
    let mut material = ContactMaterialSmc::default();
    material.friction.set_friction(f(m[0]));
    material.friction.restitution = f(m[1]);
    material.young_modulus = f(m[2]);
    material.poisson_ratio = f(m[3]);
    material.friction.rolling_friction = f(m[4]);
    material.friction.spinning_friction = f(m[5]);
    material.constant_adhesion = f(m[6]);
    material.adhesion_mult_dmt = f(m[7]);
    material.adhesion_s_perko = f(m[8]);
    [material.kn, material.kt, material.gn, material.gt] = [f(m[9]), f(m[10]), f(m[11]), f(m[12])];
    Some(material)
}

/// Triangles of a mesh body: at most this many per body.
const MAX_MESH_TRIANGLES: usize = 4096;

// The triangles of 9 values each (three vertices in the body frame).
fn triangles(d: &[f64]) -> Vec<[Vec3; 3]> {
    d.as_chunks::<9>()
        .0
        .iter()
        .map(|t| [v3(&t[0..]), v3(&t[3..]), v3(&t[6..])])
        .collect()
}

// The body, material and triangles of a mesh body record.
fn mesh_body<M>(
    count: usize,
    material_len: usize,
    material: impl Fn(&[f64]) -> Option<M>,
) -> Option<(RigidBody, Vec<(ShapeInstance, M)>)> {
    if count == 0 || count > MAX_MESH_TRIANGLES {
        return None;
    }
    DATA.with_borrow(|d| {
        if d.len() != BODY + material_len + 9 * count {
            return None;
        }
        let body = body(&d[..BODY])?;
        let m = material(&d[BODY..BODY + material_len])?;
        let shape = ShapeInstance {
            shape: ModelShape::TriangleMesh(triangles(&d[BODY + material_len..])),
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        Some((body, vec![(shape, m)]))
    })
}

/// Add one body with a triangle mesh (`ChCollisionShapeTriangleMesh`, one
/// triangle shape per face, as the proxies of
/// `ChVehicleCosimTerrainNodeGranularOMP::CreateMeshProxy`): DATA holds the
/// body record of [`multicore_nsc_add_body`], the 8 material values of its
/// shape records, then 9 values per triangle (three vertices in the body
/// frame). Returns the body index, or -1 with nothing added for no or more
/// than 4096 triangles or a record that `multicore_nsc_add_body` refuses.
#[no_mangle]
pub extern "C" fn multicore_nsc_add_mesh_body(triangles: usize) -> i32 {
    mesh_body(triangles, NSC_MATERIAL, nsc_material)
        .and_then(|(body, list)| {
            SYSTEM.with_borrow_mut(|slot| slot.as_mut()?.add_body(body, &list))
        })
        .map_or(-1, |i| i as i32)
}

/// [`multicore_nsc_add_mesh_body`] for the smooth-contact system, with the
/// 13 material values of [`multicore_smc_system_add_body`].
#[no_mangle]
pub extern "C" fn multicore_smc_system_add_mesh_body(triangles: usize) -> i32 {
    mesh_body(triangles, SMC_SHAPE - GEOMETRY, smc_material)
        .and_then(|(body, list)| SMC.with_borrow_mut(|slot| slot.as_mut()?.add_body(body, &list)))
        .map_or(-1, |i| i as i32)
}

/// `UpdateMeshProxy`: move the `count` triangle shapes of body `index`
/// before the next step, DATA holding 9 values per triangle (three vertices
/// relative to the body frame) in the order the body added them. False,
/// with nothing changed, without the body, for another triangle count than
/// the body has, or for a vertex that is not finite or a degenerate
/// triangle.
#[no_mangle]
pub extern "C" fn multicore_nsc_set_triangles(index: usize, count: usize) -> bool {
    let Some(t) = triangle_data(count) else {
        return false;
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sys| sys.set_body_triangles(index, &t))
    })
}

/// [`multicore_nsc_set_triangles`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_set_triangles(index: usize, count: usize) -> bool {
    let Some(t) = triangle_data(count) else {
        return false;
    };
    SMC.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sys| sys.set_body_triangles(index, &t))
    })
}

fn triangle_data(count: usize) -> Option<Vec<[Vec3; 3]>> {
    if count > MAX_MESH_TRIANGLES {
        return None;
    }
    DATA.with_borrow(|d| (d.len() == 9 * count).then(|| triangles(d)))
}

/// `SetFamily` and `SetFamilyMask` of the collision model of body `index`:
/// the family group bits (family k is bit k) and mask of all its shapes.
/// False, with nothing changed, without the body or for a body without
/// shapes.
#[no_mangle]
pub extern "C" fn multicore_nsc_set_family(index: usize, family: u32, mask: u32) -> bool {
    let (Ok(f), Ok(m)) = (i16::try_from(family), i16::try_from(mask)) else {
        return false;
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sys| sys.collision_mut().set_family(index, f, m))
    })
}

/// [`multicore_nsc_set_family`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_set_family(index: usize, family: u32, mask: u32) -> bool {
    let (Ok(f), Ok(m)) = (i16::try_from(family), i16::try_from(mask)) else {
        return false;
    };
    SMC.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|sys| sys.collision_mut().set_family(index, f, m))
    })
}

fn v3(s: &[f64]) -> Vec3 {
    Vec3::new(s[0], s[1], s[2])
}

fn q4(s: &[f64]) -> Quat {
    Quat::new(s[0], s[1], s[2], s[3])
}

fn material_value(x: f64) -> bool {
    x.is_finite() && x >= 0. && x <= f64::from(f32::MAX)
}

// The body record of the add_body exports.
fn body(b: &[f64]) -> Option<RigidBody> {
    let mut body = RigidBody::new(b[0], v3(&b[1..]), v3(&b[4..]), v3(&b[7..]), q4(&b[10..]))?;
    if !body.set_velocity(v3(&b[14..])) || !body.set_angular_velocity_parent(v3(&b[17..])) {
        return None;
    }
    body.set_fixed([false, true][code(b[20], 2)?]);
    body.enable_collision([false, true][code(b[21], 2)?]);
    Some(body)
}

// The first 12 values of a shape record: type, four sizes, position and
// rotation in the body frame.
fn shape(r: &[f64]) -> Option<ShapeInstance> {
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
    Some(ShapeInstance {
        shape,
        position: v3(&r[5..]),
        rotation: q4(&r[8..]),
    })
}

// The rows of DATA for the bilateral exports.
fn bilateral_rows(count: usize) -> Option<Vec<BilateralRow>> {
    if count > MAX_BILATERALS {
        return None;
    }
    DATA.with_borrow(|data| {
        if data.len() != BILATERAL * count {
            return None;
        }
        let index = |v: f64| code(v, crate::multicore_contact::constraints::MAX_BODIES);
        data.as_chunks::<BILATERAL>()
            .0
            .iter()
            .map(|r| {
                let mut jacobian = [[0.; 6]; 2];
                jacobian[0].copy_from_slice(&r[2..8]);
                jacobian[1].copy_from_slice(&r[8..14]);
                Some(BilateralRow {
                    bodies: [index(r[0])?, index(r[1])?],
                    jacobian,
                    rhs: r[14],
                })
            })
            .collect()
    })
}

/// The link constraints of the next steps ([`SystemNsc::set_bilaterals`]):
/// DATA holds `count` rows of 15 values, the indices of the bodies of
/// `Cq_a` and `Cq_b`, `Cq_a` (6), `Cq_b` (6) and the right-hand side.
/// False, with the rows unchanged, without a system, for more than 16384
/// rows or an invalid row.
#[no_mangle]
pub extern "C" fn multicore_nsc_bilaterals(count: usize) -> bool {
    let Some(rows) = bilateral_rows(count) else {
        return false;
    };
    SYSTEM.with_borrow_mut(|slot| slot.as_mut().is_some_and(|sys| sys.set_bilaterals(&rows)))
}

const LOCKS: [LockKind; 13] = [
    LockKind::Lock,
    LockKind::Spherical,
    LockKind::PointPlane,
    LockKind::PointLine,
    LockKind::Revolute,
    LockKind::Cylindrical,
    LockKind::Prismatic,
    LockKind::Planar,
    LockKind::Oldham,
    LockKind::Align,
    LockKind::Parallel,
    LockKind::Perpend,
    LockKind::RevolutePrismatic,
];

// LinkLock::initialize from DATA: the absolute frames of marker 1 and
// marker 2, position (3) and rotation wxyz (4) each.
fn link(kind: u32, body1: usize, body2: usize, bodies: &[RigidBody]) -> Option<LinkLock> {
    let kind = *LOCKS.get(kind as usize)?;
    DATA.with_borrow(|d| {
        let &[a, b, c, d0, d1, d2, d3, e, f, g, h0, h1, h2, h3] = &d[..] else {
            return None;
        };
        let f1 = (Vec3::new(a, b, c), Quat::new(d0, d1, d2, d3));
        let f2 = (Vec3::new(e, f, g), Quat::new(h0, h1, h2, h3));
        LinkLock::initialize(kind, body1, body2, f1, f2, bodies)
    })
}

/// `AddLink` of a `ChLinkLock` initialized as `Initialize(body1, body2,
/// false, frame1, frame2)`: `kind` 0 lock, 1 spherical, 2 point-plane,
/// 3 point-line, 4 revolute, 5 cylindrical, 6 prismatic, 7 planar,
/// 8 Oldham, 9 align, 10 parallel, 11 perpendicular, 12
/// revolute-prismatic; DATA holds the absolute frames of the two markers,
/// position (3) and rotation wxyz (4) each. Returns the link index, or -1
/// with nothing added.
#[no_mangle]
pub extern "C" fn multicore_nsc_add_link(kind: u32, body1: usize, body2: usize) -> i32 {
    SYSTEM
        .with_borrow_mut(|slot| {
            let sys = slot.as_mut()?;
            let l = link(kind, body1, body2, sys.bodies())?;
            sys.add_link(l)
        })
        .map_or(-1, |i| i as i32)
}

/// [`multicore_nsc_add_link`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_add_link(kind: u32, body1: usize, body2: usize) -> i32 {
    SMC.with_borrow_mut(|slot| {
        let sys = slot.as_mut()?;
        let l = link(kind, body1, body2, sys.bodies())?;
        sys.add_link(l)
    })
    .map_or(-1, |i| i as i32)
}

// A shaft from DATA: inertia (kg m²), angle (rad), speed (rad/s), applied
// load (N m) and the fixed flag (0 or 1).
fn shaft_record() -> Option<Shaft> {
    DATA.with_borrow(|d| {
        let &[inertia, angle, speed, torque, fixed] = &d[..] else {
            return None;
        };
        let fixed = match fixed {
            0. => false,
            1. => true,
            _ => return None,
        };
        Some(Shaft {
            inertia,
            angle,
            speed,
            torque,
            fixed,
        })
    })
}

// A shaft item from DATA by `kind` (see multicore_nsc_add_shaft_link).
fn shaft_link_record(kind: u32) -> Option<ShaftLink> {
    let shaft = |v: f64| code(v, crate::multicore_contact::shafts::MAX_SHAFTS);
    let body = |v: f64| code(v, crate::multicore_contact::constraints::MAX_BODIES);
    DATA.with_borrow(|d| match (kind, &d[..]) {
        (0, &[a, b, ratio]) => ShaftLink::gear(shaft(a)?, shaft(b)?, ratio),
        (1, &[a, b, c, x, y, z, ratio]) => {
            ShaftLink::gearbox(shaft(a)?, shaft(b)?, body(c)?, Vec3::new(x, y, z), ratio)
        }
        (2, &[a, b, c, x1, y1, z1, x2, y2, z2, ratio]) => ShaftLink::gearbox_angled(
            shaft(a)?,
            shaft(b)?,
            body(c)?,
            [Vec3::new(x1, y1, z1), Vec3::new(x2, y2, z2)],
            ratio,
        ),
        (3, &[a, b, c, r1, r2, r3]) => {
            ShaftLink::planetary([shaft(a)?, shaft(b)?, shaft(c)?], [r1, r2, r3])
        }
        (4, &[a, b, c, t0]) => ShaftLink::planetary_ordinary([shaft(a)?, shaft(b)?, shaft(c)?], t0),
        (5, &[a, c, x, y, z]) => ShaftLink::body_rotation(shaft(a)?, body(c)?, Vec3::new(x, y, z)),
        (6, &[a, c, x, y, z, px, py, pz]) => ShaftLink::body_translation(
            shaft(a)?,
            body(c)?,
            Vec3::new(x, y, z),
            Vec3::new(px, py, pz),
        ),
        _ => None,
    })
}

// The state of the shafts: the shaft and motor counts, then the angle,
// speed and acceleration of each shaft, the integrated speed of each motor
// and the reaction of each item.
fn shaft_records(set: &ShaftSet) -> Vec<f64> {
    let (ns, nm) = (set.shafts().len(), set.motors().len());
    let mut out = Vec::with_capacity(2 + 3 * ns + nm + set.links().len());
    out.extend([ns as f64, nm as f64]);
    for (s, a) in set.shafts().iter().zip(set.accelerations()) {
        out.extend([s.angle, s.speed, *a]);
    }
    out.extend(set.motors().iter().map(|m| m.aux));
    out.extend(set.reactions());
    out
}

pub(super) fn put(out: Vec<f64>) -> i32 {
    let n = out.len() as i32;
    DATA.set(out);
    n
}

/// `AddShaft` ([`SystemNsc::add_shaft`]): DATA holds the inertia (kg m²),
/// angle (rad), speed (rad/s), applied load (N m) and fixed flag (0 or 1).
/// Returns the shaft index, or -1 with nothing added (no system, more than
/// 4096 shafts, an invalid value).
#[no_mangle]
pub extern "C" fn multicore_nsc_add_shaft() -> i32 {
    SYSTEM
        .with_borrow_mut(|slot| slot.as_mut()?.add_shaft(shaft_record()?))
        .map_or(-1, |i| i as i32)
}

/// [`multicore_nsc_add_shaft`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_add_shaft() -> i32 {
    SMC.with_borrow_mut(|slot| slot.as_mut()?.add_shaft(shaft_record()?))
        .map_or(-1, |i| i as i32)
}

/// Replace the state of shaft `index` with the record of
/// [`multicore_nsc_add_shaft`] in DATA. False, with nothing changed,
/// without a system, for an index out of range or an invalid value.
#[no_mangle]
pub extern "C" fn multicore_nsc_set_shaft(index: usize) -> bool {
    let Some(shaft) = shaft_record() else {
        return false;
    };
    SYSTEM.with_borrow_mut(|slot| slot.as_mut().is_some_and(|sys| sys.set_shaft(index, shaft)))
}

/// [`multicore_nsc_set_shaft`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_set_shaft(index: usize) -> bool {
    let Some(shaft) = shaft_record() else {
        return false;
    };
    SMC.with_borrow_mut(|slot| slot.as_mut().is_some_and(|sys| sys.set_shaft(index, shaft)))
}

/// `Add` of a shaft item ([`SystemNsc::add_shaft_link`]) of `kind`, DATA
/// holding: 0 `ChShaftsGear` (shafts a, b, ratio); 1 `ChShaftsGearbox`
/// (shafts a, b, body, direction (3) as given to `Initialize`, ratio); 2
/// `ChShaftsGearboxAngled` (shafts a, b, body, two directions (3 each),
/// ratio); 3 `ChShaftsPlanetary` (shafts a, b, c, ratios r1, r2, r3); 4
/// `ChShaftsPlanetary` with the ordinary ratio (shafts a, b, c, t0); 5
/// `ChShaftBodyRotation` (shaft, body, direction (3)); 6
/// `ChShaftBodyTranslation` (shaft, body, direction (3), position (3)).
/// Returns the item index, or -1 with nothing added.
#[no_mangle]
pub extern "C" fn multicore_nsc_add_shaft_link(kind: u32) -> i32 {
    SYSTEM
        .with_borrow_mut(|slot| slot.as_mut()?.add_shaft_link(shaft_link_record(kind)?))
        .map_or(-1, |i| i as i32)
}

/// [`multicore_nsc_add_shaft_link`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_add_shaft_link(kind: u32) -> i32 {
    SMC.with_borrow_mut(|slot| slot.as_mut()?.add_shaft_link(shaft_link_record(kind)?))
        .map_or(-1, |i| i as i32)
}

/// `AddLink` of a motor with one variable ([`SystemNsc::add_motor`]): its
/// speed in the next step and its integrated speed. Returns the motor
/// index, or -1 with nothing added.
#[no_mangle]
pub extern "C" fn multicore_nsc_add_motor(speed: f64, aux: f64) -> i32 {
    SYSTEM
        .with_borrow_mut(|slot| slot.as_mut()?.add_motor(MotorVariable { speed, aux }))
        .map_or(-1, |i| i as i32)
}

/// [`multicore_nsc_add_motor`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_add_motor(speed: f64, aux: f64) -> i32 {
    SMC.with_borrow_mut(|slot| slot.as_mut()?.add_motor(MotorVariable { speed, aux }))
        .map_or(-1, |i| i as i32)
}

/// The speed of motor `index` in the next step. False, with nothing
/// changed, without a system, for an index out of range or a speed that is
/// not finite.
#[no_mangle]
pub extern "C" fn multicore_nsc_set_motor_speed(index: usize, speed: f64) -> bool {
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|s| s.set_motor_speed(index, speed))
    })
}

/// [`multicore_nsc_set_motor_speed`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_set_motor_speed(index: usize, speed: f64) -> bool {
    SMC.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|s| s.set_motor_speed(index, speed))
    })
}

/// The shaft state: DATA receives the shaft count, the motor count, the
/// angle, speed and acceleration of each shaft, the integrated speed of each motor and the reaction torque
/// of each item after the last step; returns the DATA length, or -1
/// without a system.
#[no_mangle]
pub extern "C" fn multicore_nsc_shafts() -> i32 {
    SYSTEM
        .with_borrow(|slot| Some(shaft_records(slot.as_ref()?.shafts())))
        .map_or(-1, put)
}

/// [`multicore_nsc_shafts`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_shafts() -> i32 {
    SMC.with_borrow(|slot| Some(shaft_records(slot.as_ref()?.shafts())))
        .map_or(-1, put)
}

// 15 values per row: the bodies, Cq_a, Cq_b and the right-hand side.
fn row_records(rows: &[BilateralRow]) -> Option<Vec<f64>> {
    let mut out = Vec::new();
    out.try_reserve_exact(15 * rows.len()).ok()?;
    for r in rows {
        out.extend([r.bodies[0] as f64, r.bodies[1] as f64]);
        out.extend(r.jacobian.iter().flatten());
        out.push(r.rhs);
    }
    Some(out)
}

/// The rows that the links and the given bilateral rows put into a step of
/// `dt` from the current state, in descriptor order: DATA receives 15
/// values per row as [`multicore_nsc_bilaterals`] takes them; returns the
/// DATA length, or -1 with DATA unchanged without a system or for an
/// invalid step.
#[no_mangle]
pub extern "C" fn multicore_nsc_bilateral_rows(dt: f64) -> i32 {
    let out = SYSTEM.with_borrow(|slot| row_records(&slot.as_ref()?.bilateral_rows(dt)?));
    out.map_or(-1, |o| {
        let n = o.len() as i32;
        DATA.set(o);
        n
    })
}

/// [`multicore_nsc_bilateral_rows`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_bilateral_rows(dt: f64) -> i32 {
    let out = SMC.with_borrow(|slot| row_records(&slot.as_ref()?.bilateral_rows(dt)?));
    out.map_or(-1, |o| {
        let n = o.len() as i32;
        DATA.set(o);
        n
    })
}

/// The Lagrange multipliers of the bilateral rows of the last step: DATA
/// receives one value per row; returns the DATA length, or -1 without a
/// system.
#[no_mangle]
pub extern "C" fn multicore_nsc_bilateral_impulses() -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let out = slot.as_ref()?.bilateral_impulses().to_vec();
            let n = out.len() as i32;
            DATA.set(out);
            Some(n)
        })
        .unwrap_or(-1)
}

/// Values of the settings record of [`multicore_nsc_set_particles`].
const PARTICLE_SETTINGS: usize = 14;

/// `Add3DOFContainer` with a `ChParticleContainer` of `count` particles
/// ([`SystemNsc::set_particles`]). DATA holds the settings (kernel radius,
/// collision envelope, contact recovery speed, contact cohesion, contact
/// compliance, contact friction, maximum velocity, alpha, family group and
/// mask bits as integers 0 to 32767, mass, friction, cohesion,
/// compliance), then six values per particle: position and velocity.
/// False, with the system unchanged, without a system, for more than
/// [`MAX_PARTICLES`] particles, a DATA length other than 14 + 6 count or
/// an invalid value.
#[no_mangle]
pub extern "C" fn multicore_nsc_set_particles(count: usize) -> bool {
    set_container(count, false)
}

/// `Add3DOFContainer` with a `ChFluidContainer` of `count` particles: DATA
/// holds the record of [`multicore_nsc_set_particles`] (its friction,
/// cohesion and compliance unused) with, after the 14 settings, the 9
/// fluid settings (rest density, viscosity, epsilon, tau, artificial
/// pressure 0 or 1, its k, dq and n, viscous rows 0 or 1), then six values
/// per particle. False, with the system unchanged, as for
/// [`multicore_nsc_set_particles`].
#[no_mangle]
pub extern "C" fn multicore_nsc_set_fluid(count: usize) -> bool {
    set_container(count, true)
}

/// Values of the fluid record of [`multicore_nsc_set_fluid`].
const FLUID_SETTINGS: usize = 9;

fn set_container(count: usize, fluid: bool) -> bool {
    if count > MAX_PARTICLES {
        return false;
    }
    let extra = if fluid { FLUID_SETTINGS } else { 0 };
    let Some(container) = DATA.with_borrow(|d| {
        if d.len() != PARTICLE_SETTINGS + extra + 6 * count {
            return None;
        }
        let flag = |v: f64| match code(v, 2)? {
            0 => Some(false),
            _ => Some(true),
        };
        let bits = |v: f64| code(v, 0x8000).map(|b| b as i16);
        let settings = ParticleSettings {
            kernel_radius: d[0],
            collision_envelope: d[1],
            contact_recovery_speed: d[2],
            contact_cohesion: d[3],
            contact_compliance: d[4],
            contact_mu: d[5],
            max_velocity: d[6],
            alpha: d[7],
            family: (bits(d[8])?, bits(d[9])?),
            mass: d[10],
            mu: d[11],
            cohesion: d[12],
            compliance: d[13],
        };
        let mut c = if fluid {
            let f = &d[PARTICLE_SETTINGS..PARTICLE_SETTINGS + FLUID_SETTINGS];
            let fluid = FluidSettings {
                rho: f[0],
                viscosity: f[1],
                epsilon: f[2],
                tau: f[3],
                artificial_pressure: flag(f[4])?,
                artificial_pressure_k: f[5],
                artificial_pressure_dq: f[6],
                artificial_pressure_n: f[7],
                enable_viscosity: flag(f[8])?,
            };
            ParticleContainer::fluid(settings, fluid)?
        } else {
            ParticleContainer::new(settings)?
        };
        let records = d[PARTICLE_SETTINGS + extra..].as_chunks::<6>().0;
        let pos: Vec<Vec3> = records
            .iter()
            .map(|r| Vec3::new(r[0], r[1], r[2]))
            .collect();
        let vel: Vec<Vec3> = records
            .iter()
            .map(|r| Vec3::new(r[3], r[4], r[5]))
            .collect();
        c.add(&pos, &vel).then_some(c)
    }) else {
        return false;
    };
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .map(|sys| sys.set_particles(container))
            .is_some()
    })
}

/// The particles: DATA receives six values per particle in insertion
/// order (position, velocity); returns the DATA length, or -1 without a
/// system or a particle container.
#[no_mangle]
pub extern "C" fn multicore_nsc_particles() -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let c = slot.as_ref()?.particles()?;
            let mut out = Vec::new();
            out.try_reserve_exact(6 * c.len()).ok()?;
            for (p, v) in c.positions().iter().zip(c.velocities()) {
                out.extend([p.x, p.y, p.z, v.x, v.y, v.z]);
            }
            let n = out.len() as i32;
            DATA.set(out);
            Some(n)
        })
        .unwrap_or(-1)
}

/// Values of the elastoplastic fields of a container record.
const ELASTIC: usize = 9;

fn with_container<T>(f: impl FnOnce(&mut ParticleContainer) -> Option<T>) -> Option<T> {
    SYSTEM.with_borrow_mut(|slot| f(slot.as_mut()?.particles_mut()?))
}

/// The fields of the installed container that no step reads
/// ([`ElasticSettings`], [`ParticleContainer::set_shear_tensor`],
/// [`ParticleContainer::set_shear_trace`]) and `start_row`, which the next
/// step replaces. DATA holds the yield stress, Poisson ratio, Young's
/// modulus, hardening coefficient, the Lamé parameters lambda and mu,
/// theta_s, theta_c and alpha_flip, then `tensors` shear tensors of 9
/// values row by row, then `traces` shear traces; both counts are 0 or, for
/// a fluid, the particle count. False, with nothing changed, without a
/// container, for another count or DATA length or a value that is not
/// finite.
#[no_mangle]
pub extern "C" fn multicore_nsc_set_container(
    tensors: usize,
    traces: usize,
    start_row: u32,
) -> bool {
    if tensors > MAX_PARTICLES || traces > MAX_PARTICLES {
        return false;
    }
    with_container(|c| {
        DATA.with_borrow(|d| {
            if d.len() != ELASTIC + 9 * tensors + traces {
                return None;
            }
            let (e, rest) = d.split_at(ELASTIC);
            let (shear, trace) = rest.split_at(9 * tensors);
            let shear: Vec<[[f64; 3]; 3]> = shear
                .as_chunks::<9>()
                .0
                .iter()
                .map(|m| [[m[0], m[1], m[2]], [m[3], m[4], m[5]], [m[6], m[7], m[8]]])
                .collect();
            let elastic = ElasticSettings {
                yield_stress: e[0],
                nu: e[1],
                youngs_modulus: e[2],
                hardening_coefficient: e[3],
                lame_lambda: e[4],
                lame_mu: e[5],
                theta_s: e[6],
                theta_c: e[7],
                alpha_flip: e[8],
            };
            let mut next = c.clone();
            let ok = next.set_elastic(elastic)
                && next.set_shear_tensor(&shear)
                && next.set_shear_trace(trace);
            ok.then(|| {
                next.set_start_row(start_row);
                *c = next;
            })
        })
    })
    .is_some()
}

/// The record of [`multicore_nsc_set_container`] with the counts of the
/// last step: DATA receives the 9 elastoplastic values, `start_row`, the
/// rigid-particle contacts, the particle pairs and the neighbour entries
/// ([`SystemNsc::container_counts`]), the numbers of shear tensors and of
/// shear traces, then the tensors and the traces; returns the DATA length,
/// or -1 without a container.
#[no_mangle]
pub extern "C" fn multicore_nsc_container() -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let sys = slot.as_ref()?;
            let c = sys.particles()?;
            let counts = sys.container_counts()?;
            let (e, tensors, traces) = (c.elastic(), c.shear_tensor(), c.shear_trace());
            let mut out = Vec::new();
            out.try_reserve_exact(ELASTIC + 6 + 9 * tensors.len() + traces.len())
                .ok()?;
            out.extend([
                e.yield_stress,
                e.nu,
                e.youngs_modulus,
                e.hardening_coefficient,
                e.lame_lambda,
                e.lame_mu,
                e.theta_s,
                e.theta_c,
                e.alpha_flip,
                f64::from(c.start_row()),
                counts.rigid_contacts as f64,
                counts.pairs as f64,
                counts.neighbors as f64,
                tensors.len() as f64,
                traces.len() as f64,
            ]);
            out.extend(tensors.iter().flatten().flatten());
            out.extend(traces);
            Some(put(out))
        })
        .unwrap_or(-1)
}

/// `SetPos` and `SetPosDt` of particle `index` (insertion order) of the
/// installed container: DATA holds the position (m) and the velocity (m/s).
/// False, with nothing changed, without a container, for an index out of
/// range or a value that is not finite.
#[no_mangle]
pub extern "C" fn multicore_nsc_set_particle(index: usize) -> bool {
    with_container(|c| {
        DATA.with_borrow(|d| {
            let &[x, y, z, u, v, w] = &d[..] else {
                return None;
            };
            let velocity = Vec3::new(u, v, w);
            let ok = velocity.is_finite() && c.set_position(index, Vec3::new(x, y, z));
            (ok && c.set_velocity(index, velocity)).then_some(())
        })
    })
    .is_some()
}

/// The empty virtual functions of `Ch3DOFContainer`, by `kind`: 0
/// `ComputeDOF`, 1 `InnerSolve`, 2 `UpdateRhs`. They change nothing.
/// False without a container or for another `kind`.
#[no_mangle]
pub extern "C" fn multicore_nsc_container_hook(kind: u32) -> bool {
    with_container(|c| {
        match kind {
            0 => c.compute_dof(),
            1 => c.inner_solve(),
            2 => c.update_rhs(),
            _ => return None,
        }
        Some(())
    })
    .is_some()
}

/// `GetFluidDensity`: DATA receives the density of every particle of a
/// fluid container after the last step, in the sorted order of the
/// neighbour pass; returns the DATA length, or -1 without a system or a
/// container.
#[no_mangle]
pub extern "C" fn multicore_nsc_density() -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let out = slot.as_ref()?.particles()?.density().to_vec();
            let n = out.len() as i32;
            DATA.set(out);
            Some(n)
        })
        .unwrap_or(-1)
}

/// The forces of the particle container after the last step, by `kind`:
/// 0 `CalculateContactForces` (six values per body, force in the world
/// frame and torque in the body frame, as `GetBodyContactForce` and
/// `GetBodyContactTorque` read them), 1 `GetFluidForce` and 2
/// `GetPressureForce` (three values per sorted particle). DATA receives
/// the values; returns the DATA length, or -1 without a system, without
/// the container that `kind` needs or for another `kind`.
#[no_mangle]
pub extern "C" fn multicore_nsc_particle_forces(kind: u32) -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let sys = slot.as_ref()?;
            let out: Vec<f64> = match kind {
                0 => {
                    let f = sys.particle_contact_forces()?;
                    f[..6 * sys.bodies().len()].to_vec()
                }
                1 | 2 => {
                    let list = if kind == 1 {
                        sys.fluid_forces()?
                    } else {
                        sys.pressure_forces()?
                    };
                    list.iter().flat_map(|v| [v.x, v.y, v.z]).collect()
                }
                _ => return None,
            };
            let n = out.len() as i32;
            DATA.set(out);
            Some(n)
        })
        .unwrap_or(-1)
}

/// The impulses of all rows of the last step (`host_data.gamma`: contact
/// rows in the packed layout, bilateral rows, 3-DOF rows): DATA receives
/// one value per row; returns the DATA length, or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_nsc_impulses() -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let out = slot.as_ref()?.impulses().to_vec();
            let n = out.len() as i32;
            DATA.set(out);
            Some(n)
        })
        .unwrap_or(-1)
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
            let mut out = Vec::new();
            out.try_reserve_exact(4 + 13 * sys.bodies().len()).ok()?;
            let report = sys.step(dt)?;
            nsc_record(sys, &report, &mut out)?;
            Some(put(out))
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

// The record of multicore_nsc_step into an empty `out`; None without memory.
pub(super) fn nsc_record(sys: &SystemNsc, report: &StepReport, out: &mut Vec<f64>) -> Option<()> {
    out.try_reserve_exact(4 + 13 * sys.bodies().len()).ok()?;
    out.extend([
        report.contacts as f64,
        report.iterations as f64,
        report.residual,
        sys.time(),
    ]);
    states(sys.bodies(), out);
    Some(())
}

// The record of multicore_smc_system_step into an empty `out`.
pub(super) fn smc_record(sys: &SystemSmc, report: &SmcReport, out: &mut Vec<f64>) -> Option<()> {
    out.try_reserve_exact(5 + 13 * sys.bodies().len()).ok()?;
    out.extend([
        report.contacts as f64,
        report.overflows as f64,
        report.iterations as f64,
        report.residual,
        sys.time(),
    ]);
    states(sys.bodies(), out);
    Some(())
}

// 13 values per body: position, rotation wxyz, velocity and angular
// velocity in the body frame.
fn states(bodies: &[RigidBody], out: &mut Vec<f64>) {
    for b in bodies {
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
}

/// Replace the smooth-contact system by an empty one
/// ([`SystemSmc::with_quirks`]). A timed step under way ends.
#[no_mangle]
pub extern "C" fn multicore_smc_system_create(compiled_quirks: bool) {
    let mut sys = SystemSmc::with_quirks(compiled_quirks);
    sys.set_contact_limit(WASM_CONTACTS);
    super::multicore_run::drop_timed(true);
    SMC.set(Some(sys));
}

/// DATA: gravity (3), grid bins per axis (3), full inertia flag (0 or 1),
/// force model (0 Hooke, 1 Hertz, 2 plain Coulomb, 3 Flores), adhesion model
/// (0 constant, 1 DMT, 2 Perko), tangential displacement (0 none,
/// 1 OneStep, 2 MultiStep), material properties flag (0 or 1),
/// characteristic speed, minimum slip, roll and spin speeds, the iterations
/// of the bilateral stabilization, the tolerance, `bilateral_clamp_speed`
/// (nonnegative, m/s) and `clamp_bilaterals` (0 or 1). False, with nothing
/// changed, without a system or for an invalid value.
#[no_mangle]
pub extern "C" fn multicore_smc_system_configure() -> bool {
    DATA.with_borrow(|data| {
        let &[gx, gy, gz, bx, by, bz, full, model, adhesion, displacement, properties, characteristic, slip, roll, spin, bilateral, tolerance, clamp_speed, clamp] = &data[..]
        else {
            return None;
        };
        let clamp = [false, true][code(clamp, 2)?];
        if !(clamp_speed >= 0. && clamp_speed.is_finite()) {
            return None;
        }
        let bin = |v: f64| code(v, 1 << 16).map(|n| n as u32);
        let bins = [bin(bx)?, bin(by)?, bin(bz)?];
        let full = [false, true][code(full, 2)?];
        let model = [ForceModel::Hooke, ForceModel::Hertz, ForceModel::PlainCoulomb, ForceModel::Flores][code(model, 4)?];
        let adhesion = [AdhesionModel::Constant, AdhesionModel::Dmt, AdhesionModel::Perko][code(adhesion, 3)?];
        let displacement = [Displacement::None, Displacement::OneStep, Displacement::MultiStep][code(displacement, 3)?];
        let properties = [false, true][code(properties, 2)?];
        let bilateral = code(bilateral, crate::multicore_contact::solver::MAX_ITERATIONS + 1)? as u32;
        let g = Vec3::new(gx, gy, gz);
        if !g.is_finite() || !(tolerance.is_finite() && tolerance >= 0.) {
            return None;
        }
        SMC.with_borrow_mut(|slot| {
            let sys = slot.as_mut()?;
            let mut collision = sys.collision_mut().clone();
            collision.set_grid_resolution(bins)?;
            let mut s = *sys.solver_settings();
            s.use_full_inertia_tensor = full;
            s.smc.model = model;
            s.smc.adhesion = adhesion;
            s.smc.displacement = displacement;
            s.smc.use_material_properties = properties;
            s.smc.characteristic_velocity = characteristic;
            s.smc.min_slip_velocity = slip;
            s.smc.min_roll_velocity = roll;
            s.smc.min_spin_velocity = spin;
            s.max_iteration_bilateral = bilateral;
            s.tolerance = tolerance;
            s.bilateral_clamp_speed = clamp_speed;
            s.clamp_bilaterals = clamp;
            if !sys.set_solver_settings(s) {
                return None;
            }
            *sys.collision_mut() = collision;
            sys.set_gravity(g);
            Some(())
        })
    })
    .is_some()
}

/// Add one body: DATA holds the body record of [`multicore_nsc_add_body`],
/// then `shapes` records of 25 values: the 12 values of the geometry of
/// [`multicore_nsc_add_body`] and the `ChContactMaterialSMC`: friction,
/// restitution, Young's modulus, Poisson ratio, rolling and spinning
/// friction, constant, DMT and Perko adhesion, kn, kt, gn, gt. Returns the
/// body index, or -1 with nothing added.
#[no_mangle]
pub extern "C" fn multicore_smc_system_add_body(shapes: usize) -> i32 {
    if shapes > MAX_SHAPES {
        return -1;
    }
    let added = DATA.with_borrow(|data| {
        if data.len() != BODY + SMC_SHAPE * shapes {
            return None;
        }
        let (b, rest) = data.split_at(BODY);
        let body = body(b)?;
        let mut list = Vec::with_capacity(shapes);
        for r in rest.as_chunks::<SMC_SHAPE>().0 {
            list.push((shape(r)?, smc_material(&r[GEOMETRY..])?));
        }
        SMC.with_borrow_mut(|slot| slot.as_mut()?.add_body(body, &list))
    });
    added.map_or(-1, |i| i as i32)
}

/// `DoStepDynamics(dt)` of the smooth-contact system. On success DATA
/// receives the contact count, the history overflows, the iterations and
/// residual of the stabilization and the time, then 13 values per body as
/// [`multicore_nsc_step`]; the function returns the DATA length. It returns
/// -1 and leaves the system and DATA as they were on any error.
#[no_mangle]
pub extern "C" fn multicore_smc_system_step(dt: f64) -> i32 {
    SMC.with_borrow_mut(|slot| {
        let sys = slot.as_mut()?;
        let mut out = Vec::new();
        out.try_reserve_exact(5 + 13 * sys.bodies().len()).ok()?;
        let report = sys.step(dt)?;
        smc_record(sys, &report, &mut out)?;
        Some(put(out))
    })
    .unwrap_or(-1)
}

/// `GetBodyContactForce` and `GetBodyContactTorque` of the last smooth
/// contact step: DATA receives six values per body; returns the DATA length,
/// or -1 without a system or bodies.
#[no_mangle]
pub extern "C" fn multicore_smc_system_forces() -> i32 {
    SMC.with_borrow(|slot| {
        let forces = slot.as_ref()?.contact_forces();
        if forces.is_empty() {
            return None;
        }
        let n = forces.len() as i32;
        DATA.set(forces);
        Some(n)
    })
    .unwrap_or(-1)
}

/// The link constraints of the smooth-contact system, as
/// [`multicore_nsc_bilaterals`].
#[no_mangle]
pub extern "C" fn multicore_smc_system_bilaterals(count: usize) -> bool {
    let Some(rows) = bilateral_rows(count) else {
        return false;
    };
    SMC.with_borrow_mut(|slot| slot.as_mut().is_some_and(|sys| sys.set_bilaterals(&rows)))
}

/// The Lagrange multipliers of the bilateral rows of the last smooth
/// contact step, as [`multicore_nsc_bilateral_impulses`].
#[no_mangle]
pub extern "C" fn multicore_smc_system_bilateral_impulses() -> i32 {
    SMC.with_borrow(|slot| {
        let out = slot.as_ref()?.bilateral_impulses().to_vec();
        let n = out.len() as i32;
        DATA.set(out);
        Some(n)
    })
    .unwrap_or(-1)
}

/// `SetRotDt` of body `index` of the NSC system: the quaternion derivative
/// (w, x, y, z), 1/s. False, with nothing changed, without the body or for
/// a non-finite value.
#[no_mangle]
pub extern "C" fn multicore_nsc_set_rotation_dt(
    index: usize,
    w: f64,
    x: f64,
    y: f64,
    z: f64,
) -> bool {
    SYSTEM.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|sys| sys.body_mut(index))
            .is_some_and(|b| b.set_rotation_dt(Quat::new(w, x, y, z)))
    })
}

/// `SetRotDt` of body `index` of the smooth-contact system, as
/// [`multicore_nsc_set_rotation_dt`].
#[no_mangle]
pub extern "C" fn multicore_smc_system_set_rotation_dt(
    index: usize,
    w: f64,
    x: f64,
    y: f64,
    z: f64,
) -> bool {
    SMC.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|sys| sys.body_mut(index))
            .is_some_and(|b| b.set_rotation_dt(Quat::new(w, x, y, z)))
    })
}

// A prescribed body state from DATA: position (3), rotation wxyz (4),
// velocity (3) and angular velocity in the world frame (3), applied in the
// order SetPos, SetRot, SetPosDt, SetAngVelParent to a copy of the body.
fn prescribed(body: &RigidBody) -> Option<RigidBody> {
    DATA.with_borrow(|d| {
        let &[px, py, pz, qw, qx, qy, qz, vx, vy, vz, wx, wy, wz] = &d[..] else {
            return None;
        };
        let mut b = body.clone();
        let ok = b.set_pose(Vec3::new(px, py, pz), Quat::new(qw, qx, qy, qz))
            && b.set_velocity(Vec3::new(vx, vy, vz))
            && b.set_angular_velocity_parent(Vec3::new(wx, wy, wz));
        ok.then_some(b)
    })
}

/// A prescribed pose and velocity of body `index` of the NSC system for the
/// next step: DATA holds the position (3), rotation wxyz (4), velocity (3)
/// and angular velocity in the world frame (3), set as `SetPos`, `SetRot`,
/// `SetPosDt` and then `SetAngVelParent`. False, with the body unchanged,
/// without the body, for a non-finite value or a rotation that is not a unit
/// quaternion.
#[no_mangle]
pub extern "C" fn multicore_nsc_set_body(index: usize) -> bool {
    SYSTEM.with_borrow_mut(|slot| {
        let Some(body) = slot.as_mut().and_then(|sys| sys.body_mut(index)) else {
            return false;
        };
        prescribed(body).map(|b| *body = b).is_some()
    })
}

/// [`multicore_nsc_set_body`] for the smooth-contact system.
#[no_mangle]
pub extern "C" fn multicore_smc_system_set_body(index: usize) -> bool {
    SMC.with_borrow_mut(|slot| {
        let Some(body) = slot.as_mut().and_then(|sys| sys.body_mut(index)) else {
            return false;
        };
        prescribed(body).map(|b| *body = b).is_some()
    })
}

// 25 values per contact of the contact exports.
fn contact_records(report: &[ContactReport]) -> Option<Vec<f64>> {
    let mut out = Vec::new();
    out.try_reserve_exact(25 * report.len()).ok()?;
    for c in report {
        out.extend([c.bodies[0] as f64, c.bodies[1] as f64]);
        for v in [c.point_a, c.point_b] {
            out.extend([v.x, v.y, v.z]);
        }
        out.extend(c.plane.iter().flatten());
        out.extend([c.distance, c.effective_radius]);
        for v in [c.force, c.torque] {
            out.extend([v.x, v.y, v.z]);
        }
    }
    Some(out)
}

/// `ReportAllContacts` of the last NSC step: DATA receives 25 values per
/// contact, the two body indices, the points on A and B (3 each), the
/// contact plane row by row (9), the distance, the effective radius, the
/// force and the torque in the contact frame (3 each); returns the DATA
/// length (0 without contacts), or -1 without a system.
#[no_mangle]
pub extern "C" fn multicore_nsc_contacts() -> i32 {
    SYSTEM
        .with_borrow(|slot| {
            let out = contact_records(&slot.as_ref()?.report_contacts()?)?;
            let n = out.len() as i32;
            DATA.set(out);
            Some(n)
        })
        .unwrap_or(-1)
}

/// `ReportAllContacts` of the last smooth-contact step, as
/// [`multicore_nsc_contacts`].
#[no_mangle]
pub extern "C" fn multicore_smc_system_contacts() -> i32 {
    SMC.with_borrow(|slot| {
        let out = contact_records(&slot.as_ref()?.report_contacts()?)?;
        let n = out.len() as i32;
        DATA.set(out);
        Some(n)
    })
    .unwrap_or(-1)
}

/// Every function of ChFluidKernels.h (`multicore_contact::fluid_kernels`)
/// at smoothing length `h`, distance `dist` and displacement (x, y, z):
/// DATA receives 25 values, `N`, `cubic_spline`, `grad_cubic_spline` (3),
/// `poly6`, `grad_poly6` (3), `spiky`, `grad_spiky` (3),
/// `unormalized_spiky`, `unormalized_grad_spiky` (3), `viscosity` (3),
/// `grad2_viscosity` (3), `kernel` and `grad2_poly6`, with `poly6` and
/// `grad_spiky` as compiled when `compiled_quirks` is set. Returns 25, or
/// -1 with DATA unchanged when any function refuses the input.
#[no_mangle]
pub extern "C" fn multicore_fluid_kernels(
    h: f64,
    dist: f64,
    x: f64,
    y: f64,
    z: f64,
    compiled_quirks: bool,
) -> i32 {
    use crate::multicore_contact::fluid_kernels as k;
    let xij = Vec3::new(x, y, z);
    let all = || -> Option<Vec<f64>> {
        let v = |v: Vec3| [v.x, v.y, v.z];
        let mut out = vec![k::mpm_weight(dist, h)?, k::cubic_spline(dist, h)?];
        out.extend(v(k::grad_cubic_spline(xij, h)?));
        out.push(k::poly6(dist, h, compiled_quirks)?);
        out.extend(v(k::grad_poly6(xij, dist, h)?));
        out.push(k::spiky(dist, h)?);
        out.extend(v(k::grad_spiky(xij, dist, h, compiled_quirks)?));
        out.push(k::unormalized_spiky(dist, h)?);
        out.extend(v(k::unormalized_grad_spiky(xij, dist, h)?));
        out.extend(v(k::viscosity(xij, dist, h)?));
        out.extend(v(k::grad2_viscosity(xij, dist, h)?));
        out.push(k::kernel(dist, h)?);
        out.push(k::grad2_poly6(dist, h)?);
        Some(out)
    };
    match all() {
        Some(out) => {
            DATA.set(out);
            25
        }
        None => -1,
    }
}
