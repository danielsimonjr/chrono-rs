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
            _ => None,
        };
        let Some(j) = joint else { return false };
        world.joints.push(j);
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
