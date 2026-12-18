//! Multibody assembly operations on the instance's rigid-body system.
use super::{geometry::DATA, Joint, Vec3, WORLD};
use crate::physics::Spring;

#[no_mangle]
pub extern "C" fn anchored_joint(
    kind: u32,
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        let bodies = world.bodies();
        let point = Vec3::new(x, y, z);
        let joint = match kind {
            0 => Joint::spherical(a, b, point, bodies),
            1 => Joint::revolute(a, b, point, Vec3::new(u, v, w), bodies),
            2 => Joint::weld(a, b, bodies),
            3 => Joint::prismatic(a, b, point, Vec3::new(u, v, w), bodies),
            4 => Joint::point_line(a, b, point, Vec3::new(u, v, w), bodies),
            5 => Joint::point_plane(a, b, point, Vec3::new(u, v, w), bodies),
            6 => Joint::cylindrical(a, b, point, Vec3::new(u, v, w), bodies),
            7 => Joint::planar(a, b, point, Vec3::new(u, v, w), bodies),
            _ => None,
        };
        let Some(j) = joint else { return false };
        world.joints.push(j);
        true
    })
}

/// Both joint types take three world-space vectors. The final vector
/// is B's bearing axis or the initial center of the ball joint.
#[no_mangle]
pub extern "C" fn compound_joint(
    kind: u32,
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        let point = Vec3::new(x, y, z);
        let axis = Vec3::new(u, v, w);
        let other = Vec3::new(i, j, k);
        let joint = match kind {
            0 => Joint::universal(a, b, point, axis, other, world.bodies()),
            1 => Joint::revolute_spherical(a, b, point, axis, other, world.bodies()),
            _ => None,
        };
        let Some(joint) = joint else { return false };
        world.joints.push(joint);
        true
    })
}

#[no_mangle]
pub extern "C" fn friction(coefficient: f64, speed: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.set_friction(coefficient, speed))
}

#[no_mangle]
pub extern "C" fn spring_at(
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
    rest_length: f64,
    stiffness: f64,
    damping: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        world
            .add_link(Spring {
                a,
                b,
                local_a: Vec3::new(x, y, z),
                local_b: Vec3::new(u, v, w),
                rest_length,
                stiffness,
                damping,
            })
            .is_ok()
    })
}

#[no_mangle]
pub extern "C" fn torsion(
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    k: f64,
    d: f64,
    preload: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        world
            .add_torsion(a, b, Vec3::new(x, y, z), k, d, preload)
            .is_ok()
    })
}

#[no_mangle]
pub extern "C" fn point_load(
    id: usize,
    impulse: bool,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
) -> bool {
    let load = Vec3::new(x, y, z);
    let point = Vec3::new(u, v, w);
    if !load.is_finite() || !point.is_finite() {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        if impulse {
            body.apply_impulse_at(load, point).is_ok()
        } else {
            body.apply_force_at(load, point);
            true
        }
    })
}

#[no_mangle]
pub extern "C" fn body_query(id: usize, kind: u32, x: f64, y: f64, z: f64) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        let v = Vec3::new(x, y, z);
        let result = match kind {
            0 => body.point_to_world(v),
            1 => body.point_to_local(v),
            2 => body.direction_to_world(v),
            3 => body.direction_to_local(v),
            4 => body.velocity_at(v),
            5 => body.linear_momentum(),
            6 => body.angular_momentum(),
            _ => return 0,
        };
        if !result.is_finite() {
            return 0;
        }
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([result.x, result.y, result.z]);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn kinetic_energy(id: usize) -> f64 {
    WORLD.with_borrow(|world| {
        world
            .body(id)
            .map_or(f64::NAN, |body| body.kinetic_energy())
    })
}

#[no_mangle]
pub extern "C" fn mass_properties() -> usize {
    WORLD.with_borrow(|world| {
        let Some(properties) = crate::composite::aggregate(world.bodies()) else {
            return 0;
        };
        let Some((moments, axes)) = properties.principal() else {
            return 0;
        };
        let c = properties.com;
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([properties.mass, c.x, c.y, c.z]);
            out.extend(properties.inertia.into_iter().flatten());
            out.extend([moments.x, moments.y, moments.z]);
            out.extend(axes.into_iter().flatten());
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn drive_add(
    kind: u32,
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
    target: f64,
    limit: f64,
) -> i32 {
    use crate::drive::Drive;
    WORLD.with_borrow_mut(|world| {
        let first = Vec3::new(x, y, z);
        let second = Vec3::new(u, v, w);
        let bodies = world.bodies();
        let cap = (limit != f64::INFINITY).then_some(limit);
        let drive = match kind {
            0 => Drive::rotation(a, b, first, target, cap, bodies),
            1 => Drive::linear(a, b, first, second, target, cap, bodies),
            2 => Drive::gear(a, b, first, second, target, bodies),
            _ => None,
        };
        let Some(drive) = drive else { return -1 };
        let id = world.joints.len();
        world.joints.push(Joint::Drive(drive));
        id as i32
    })
}

#[no_mangle]
pub extern "C" fn motor_speed(id: usize, speed: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        let Some(Joint::Drive(drive)) = world.joints.get_mut(id) else {
            return false;
        };
        drive.set_speed(speed)
    })
}

#[no_mangle]
pub extern "C" fn drive_reaction(id: usize) -> f64 {
    WORLD.with_borrow(|world| world.drive_reaction(id).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn set_nsc(
    enabled: bool,
    friction: f64,
    restitution: f64,
    bounce_threshold: f64,
    recovery: f64,
    max_recovery_speed: f64,
) -> bool {
    let material = enabled.then_some(crate::physics::Nsc {
        friction,
        restitution,
        bounce_threshold,
        recovery,
        max_recovery_speed,
    });
    WORLD.with_borrow_mut(|system| system.set_nsc(material))
}
