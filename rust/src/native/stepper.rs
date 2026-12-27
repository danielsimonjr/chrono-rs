//! `ChSystem::SetSolver`, `SetTimestepper` and `RegisterCustomCollisionCallback` for the native adapters, as the
//! overloads of ChSystem.i give them to C# and Python, and the rod joint, which the implicit types solve.
use super::{with_world, Hit, Joint, Solver, System, Vec3, REGISTRY};
use crate::{
    collision::info::DEFAULT_EFFECTIVE_CURVATURE_RADIUS,
    geometry::Contact,
    joints::Mode,
    physics::ImplicitStepper,
    timestepper::{TimestepperKind, Type},
};

/// `ChSystem::CustomCollisionCallback::OnCustomCollision`: the function gets the world and a list for
/// [chrono_rs_custom_contact], and returns 1, or 0 to fail the step.
pub type CollisionCallback = extern "C" fn(world: u32, contacts: u32) -> i32;

/// Newton iterations that [chrono_rs_implicit_timestepper] takes at most.
pub const MAX_NEWTON_ITERATIONS: usize = 1000;

/// Contacts of one call of a collision callback at most, the limit of [System::set_custom_contacts].
pub const MAX_CALLBACK_CONTACTS: usize = 16_384;

/// Add a rod (`ChLinkDistance`) between local points of two bodies, with their current distance as its length.
/// Returns the joint index or -1.
#[no_mangle]
pub extern "C" fn chrono_rs_rod(
    handle: u32,
    a: u32,
    b: u32,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
) -> i32 {
    let (local_a, local_b) = (Vec3::new(ax, ay, az), Vec3::new(bx, by, bz));
    with_world(handle, |system| {
        let point = |id: u32, local: Vec3| {
            let body = system.body(id as usize)?;
            Some(body.position + body.orientation.rotate(local))
        };
        let length = (point(b, local_b)? - point(a, local_a)?).norm();
        if a == b || !(length.is_finite() && length > 0.) {
            return None;
        }
        let id = i32::try_from(system.joints.len()).ok()?;
        system.joints.push(Joint::DistanceAt {
            a: a as usize,
            b: b as usize,
            local_a,
            local_b,
            length,
            mode: Mode::Rod,
        });
        Some(id)
    })
    .unwrap_or(-1)
}

/// The solver of a `ChSystem::SetSolver` overload: 0 ChSolverPSOR, 1 ChSolverPJacobi, 2 ChSolverBB, 3 ChSolverAPGD,
/// 4 ChSolverSparseLU, 5 ChSolverSparseQR, 6 ChSolverGMRES, 7 ChSolverBiCGSTAB, 8 ChSolverMINRES.
/// 4 and 5 use the direct implicit solve. 6 to 8 require linearized implicit Euler and bilateral rigid rows.
/// Returns 1, or 0 with the solver unchanged.
#[no_mangle]
pub extern "C" fn chrono_rs_solver(handle: u32, solver: u32) -> i32 {
    with_world(handle, |system| {
        system.joint_solver = match solver {
            0 => Solver::ChronoPsor,
            1 => Solver::PJacobi,
            2 => Solver::BarzilaiBorweinContact,
            3 => Solver::Apgd,
            // An implicit type solves directly with each of them; ChronoPsor stands apart by its HHT quirk.
            4 | 5 if system.implicit_stepper().is_some() => Solver::Psor,
            6..=8 if system.timestepper_type() == Type::EulerImplicitLinearized => {
                use crate::linear::IterativeLsMethod;
                Solver::Krylov(match solver {
                    6 => IterativeLsMethod::Gmres,
                    7 => IterativeLsMethod::Bicgstab,
                    _ => IterativeLsMethod::Minres,
                })
            }
            _ => return None,
        };
        Some(1)
    })
    .unwrap_or(0)
}

/// `ChSystem::SetTimestepper` with a new object of the type of this `ChTimestepper::Type` value: 6 EULER_IMPLICIT,
/// 7 EULER_IMPLICIT_LINEARIZED, 8 EULER_IMPLICIT_PROJECTED, 9 TRAPEZOIDAL, 10 TRAPEZOIDAL_LINEARIZED, 11 NEWMARK,
/// 12 HHT, and the explicit types that [System::set_timestepper_type] takes. A type that is not implicit gives a
/// world with a direct solver the PSOR solver. Returns 1, or 0 with the type unchanged.
#[no_mangle]
pub extern "C" fn chrono_rs_timestepper(handle: u32, kind: u32) -> i32 {
    with_world(handle, |system| {
        let direct = system.implicit_stepper().is_some() && system.joint_solver == Solver::Psor;
        system
            .set_timestepper_type(Type::from_id(kind as usize)?)
            .ok()?;
        if direct && system.implicit_stepper().is_none() {
            system.joint_solver = Solver::ChronoPsor;
        }
        Some(1)
    })
    .unwrap_or(0)
}

/// `ChSystem::GetTimestepperType` as its `ChTimestepper::Type` value, or -1 without the world.
#[no_mangle]
pub extern "C" fn chrono_rs_timestepper_type(handle: u32) -> i32 {
    with_world(handle, |system| {
        i32::try_from(system.timestepper_type().id()).ok()
    })
    .unwrap_or(-1)
}

/// [chrono_rs_timestepper] for an implicit type with the settings of the object: `first` is the alpha of HHT or the
/// gamma of Newmark and `second` the beta of Newmark (0 for the others), then SetMaxIters (negative for the default of
/// the type), SetRelTolerance and SetAbsTolerances. Returns 1, or 0 with the world unchanged for a value out of range or
/// a type that is not implicit.
#[no_mangle]
pub extern "C" fn chrono_rs_implicit_timestepper(
    handle: u32,
    kind: u32,
    first: f64,
    second: f64,
    max_iterations: i32,
    relative: f64,
    state: f64,
    multiplier: f64,
) -> i32 {
    let settings = || {
        let kind = Type::from_id(kind as usize)?;
        let stepper = ImplicitStepper::for_type(kind)?;
        let parameters = match stepper.kind {
            TimestepperKind::Newmark { .. } => TimestepperKind::Newmark {
                gamma: first,
                beta: second,
            },
            TimestepperKind::Hht { .. } if second == 0. => TimestepperKind::Hht { alpha: first },
            other
                if first == 0. && second == 0. && !matches!(other, TimestepperKind::Hht { .. }) =>
            {
                other
            }
            _ => return None,
        };
        let mut controls = stepper.controls;
        match usize::try_from(max_iterations) {
            Ok(n) if n > MAX_NEWTON_ITERATIONS => return None,
            Ok(n) => controls.max_iterations = n,
            Err(_) => {}
        }
        controls.relative_tolerance = relative;
        controls.state_tolerance = state;
        controls.multiplier_tolerance = multiplier;
        // The checks of the settings need a system of the type, not this world.
        let mut probe = System::default();
        probe.set_timestepper_type(kind).ok()?;
        probe.set_implicit_stepper(parameters, controls).ok()?;
        Some((kind, parameters, controls))
    };
    let Some((kind, parameters, controls)) = settings() else {
        return 0;
    };
    with_world(handle, |system| {
        system.set_timestepper_type(kind).ok()?;
        system.set_implicit_stepper(parameters, controls).ok()?;
        Some(1)
    })
    .unwrap_or(0)
}

/// `ChSystem::RegisterCustomCollisionCallback`: call `callback` before each step of this world, or none with a null
/// pointer. The function may read the world; a step inside it runs without the function. The world keeps one function:
/// an adapter with several callbacks calls them in order. Returns 1, or 0 for an unknown world.
#[no_mangle]
pub extern "C" fn chrono_rs_collision_callback(
    handle: u32,
    callback: Option<CollisionCallback>,
) -> i32 {
    let Ok(mut registry) = REGISTRY.lock() else {
        return 0;
    };
    if !registry.worlds.contains_key(&handle) {
        return 0;
    }
    match callback {
        Some(f) => registry.callbacks.insert(handle, (f, false)),
        None => registry.callbacks.remove(&handle),
    };
    1
}

/// `ChContactContainer::AddContact` in a collision callback: a contact of bodies `a` and `b` with the signed `distance`
/// (negative for penetration), the unit normal from a to b and the points on a and b, in world axes. The bodies' contact
/// material applies. Returns 1, or 0 for an unknown list or too many contacts; the step refuses an invalid contact.
#[no_mangle]
pub extern "C" fn chrono_rs_custom_contact(
    contacts: u32,
    a: u32,
    b: u32,
    distance: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
) -> i32 {
    let Ok(mut registry) = REGISTRY.lock() else {
        return 0;
    };
    let Some(list) = registry.contacts.get_mut(&contacts) else {
        return 0;
    };
    if list.len() >= MAX_CALLBACK_CONTACTS {
        return 0;
    }
    list.push(Hit {
        a: a as usize,
        b: b as usize,
        contact: Contact {
            normal: Vec3::new(nx, ny, nz),
            point_a: Vec3::new(ax, ay, az),
            point_b: Vec3::new(bx, by, bz),
            depth: distance,
            // The curvature serves the Hertz law, which takes the default of ChCollisionInfo.
            effective_radius: DEFAULT_EFFECTIVE_CURVATURE_RADIUS,
        },
    });
    1
}

/// The contacts that the callback of a world adds, without a lock on the world while it runs. None when it fails.
pub(super) fn callback_contacts(handle: u32) -> Option<Vec<Hit>> {
    let (callback, list) = {
        let mut registry = REGISTRY.lock().ok()?;
        let list = registry.last.checked_add(1)?;
        // A step inside the callback does not call it again.
        let callback = match registry.callbacks.get_mut(&handle) {
            Some((callback, running)) if !*running => {
                *running = true;
                *callback
            }
            _ => return Some(vec![]),
        };
        registry.last = list;
        registry.contacts.insert(list, vec![]);
        (callback, list)
    };
    let accepted = callback(handle, list) == 1;
    let mut registry = REGISTRY.lock().ok()?;
    let hits = registry.contacts.remove(&list)?;
    if let Some((_, running)) = registry.callbacks.get_mut(&handle) {
        *running = false;
    }
    accepted.then_some(hits)
}
