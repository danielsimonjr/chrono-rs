//! ChParticleCloud of the world: clouds of sphere particles whose bodies join the bodies of the world. The clouds
//! live with the Wasm instance; a cloud whose bodies are no longer those of the world (a replaced world) refuses
//! every call. Parameters and results pass through the values buffer of `mesh_values` and `output_buffer`.
use std::cell::RefCell;

use super::{geometry::DATA, WORLD};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{Body, CloudRecord, Material, ParticleCloud, SmcMaterial};

/// Largest number of clouds of one instance.
const MAX_CLOUDS: usize = 64;
/// Largest number of bodies (live and parked particles) of all the clouds of one instance, so that repeated calls
/// stay bounded.
const MAX_CLOUD_BODIES: usize = crate::physics::MAX_PARTICLES;

/// Whether cloud `cloud` may hold `count` bodies next to the bodies of the other clouds.
fn room(clouds: &[ParticleCloud], cloud: usize, count: usize) -> bool {
    let others: usize = clouds
        .iter()
        .enumerate()
        .filter(|&(i, _)| i != cloud)
        .map(|(_, c)| c.num_bodies())
        .sum();
    others + count <= MAX_CLOUD_BODIES
}

thread_local! {
    static CLOUDS: RefCell<Vec<ParticleCloud>> = const { RefCell::new(Vec::new()) };
}

fn flag(x: f64) -> Option<bool> {
    match x {
        0. => Some(false),
        1. => Some(true),
        _ => None,
    }
}

fn speed(x: f64) -> Option<f32> {
    let v = x as f32;
    (v.is_finite() && v >= 0. && f64::from(v) == x).then_some(v)
}

/// Create a cloud from the values buffer: radius, envelope, kn, kt, gn, gt, friction, family, mask, mass,
/// inertia xx, yy, zz, products xy, xz, yz, collide, fixed, limit speed, max linear speed, max angular speed (the
/// two speeds must be floats). Returns the cloud index, or -1.
#[no_mangle]
pub extern "C" fn particle_cloud_new() -> i32 {
    let Some(d) = DATA.with_borrow(|d| <[f64; 21]>::try_from(&d[..]).ok()) else {
        return -1;
    };
    let [radius, envelope, kn, kt, gn, gt, friction, family, mask, mass, ixx, iyy, izz, ixy, ixz, iyz, collide, fixed, limit, max_lin, max_ang] =
        d;
    if CLOUDS.with_borrow(Vec::len) >= MAX_CLOUDS
        || !(radius > 0. && radius.is_finite())
        || !(0. ..=1.).contains(&envelope)
        || !(0. ..16.).contains(&family)
        || family.fract() != 0.
        || !(0. ..=65535.).contains(&mask)
        || mask.fract() != 0.
    {
        return -1;
    }
    let Some(mut template) = Body::new(1., Vec3::ZERO).ok() else {
        return -1;
    };
    template.radius = radius;
    template.collision_envelope = envelope;
    template.smc_material = SmcMaterial {
        kn,
        kt,
        gn,
        gt,
        ..SmcMaterial::default()
    };
    template.material = Material {
        friction: Some(friction),
        ..Material::default()
    };
    template.family = family as u8;
    template.mask = mask as u16;
    let (Some(collide), Some(fixed), Some(limit), Some(max_lin), Some(max_ang)) = (
        flag(collide),
        flag(fixed),
        flag(limit),
        speed(max_lin),
        speed(max_ang),
    ) else {
        return -1;
    };
    let Some(cloud) = WORLD.with_borrow_mut(|w| {
        let mut cloud = ParticleCloud::new(&template).ok()?;
        cloud.set_mass(w, mass).ok()?;
        cloud.set_inertia_xx(w, Vec3::new(ixx, iyy, izz)).ok()?;
        cloud.set_inertia_xy(w, Vec3::new(ixy, ixz, iyz)).ok()?;
        cloud.enable_collision(w, collide).ok()?;
        cloud.set_fixed(w, fixed).ok()?;
        cloud.set_limit_speed(w, limit).ok()?;
        cloud.set_max_lin_vel(w, max_lin).ok()?;
        cloud.set_max_ang_vel(w, max_ang).ok()?;
        Some(cloud)
    }) else {
        return -1;
    };
    CLOUDS.with_borrow_mut(|c| {
        c.push(cloud);
        c.len() as i32 - 1
    })
}

pub(super) fn with_cloud<T>(
    cloud: usize,
    f: impl FnOnce(&mut ParticleCloud, &mut crate::physics::System) -> Option<T>,
) -> Option<T> {
    CLOUDS.with_borrow_mut(|c| WORLD.with_borrow_mut(|w| f(c.get_mut(cloud)?, w)))
}

/// ArchiveIn of a cloud, whose particles must fit next to those of the other clouds.
pub(super) fn restore_cloud(cloud: usize, text: &str) -> Option<CloudRecord> {
    let limit = CLOUDS.with_borrow(|c| {
        // The bodies of this cloud, live or parked, are used again.
        let others = c.iter().enumerate().filter(|&(i, _)| i != cloud);
        MAX_CLOUD_BODIES.checked_sub(others.map(|(_, c)| c.num_bodies()).sum())
    })?;
    with_cloud(cloud, |c, w| c.restore_within(w, text, limit))
}

/// The copy constructor and Clone of ChParticleCloud: new bodies at rest at the origin with the settings of the cloud.
/// Returns the index of the copy, or -1.
#[no_mangle]
pub extern "C" fn particle_cloud_copy(cloud: usize) -> i32 {
    let fits = CLOUDS.with_borrow(|c| {
        c.len() < MAX_CLOUDS
            && c.get(cloud)
                .is_some_and(|this| room(c, c.len(), this.num_particles()))
    });
    if !fits {
        return -1;
    }
    let Some(copy) = with_cloud(cloud, |c, w| c.duplicate(w).ok()) else {
        return -1;
    };
    CLOUDS.with_borrow_mut(|c| {
        c.push(copy);
        c.len() as i32 - 1
    })
}

/// ChParticleCloud::AddParticle at the pose x, y, z, qw, qx, qy, qz of the values buffer. Returns the particle
/// index, or -1.
#[no_mangle]
pub extern "C" fn particle_cloud_add(cloud: usize) -> i32 {
    let Some(d) = DATA.with_borrow(|d| <[f64; 7]>::try_from(&d[..]).ok()) else {
        return -1;
    };
    let [x, y, z, qw, qx, qy, qz] = d;
    let q = Quat::new(qw, qx, qy, qz);
    if !q.norm().is_normal() {
        return -1;
    }
    let fits = CLOUDS.with_borrow(|c| {
        c.get(cloud)
            .is_some_and(|this| room(c, cloud, this.num_bodies() + 1))
    });
    if !fits {
        return -1;
    }
    with_cloud(cloud, |c, w| {
        c.add_particle(w, Frame::new(Vec3::new(x, y, z), q)).ok()
    })
    .map_or(-1, |n| n as i32)
}

/// ChParticleCloud::ResizeNparticles. Returns 0, or -1 with no change.
#[no_mangle]
pub extern "C" fn particle_cloud_resize(cloud: usize, count: u32) -> i32 {
    let fits = CLOUDS.with_borrow(|c| {
        c.get(cloud)
            .is_some_and(|this| room(c, cloud, this.num_bodies().max(count as usize)))
    });
    if !fits {
        return -1;
    }
    with_cloud(cloud, |c, w| c.resize(w, count as usize).ok()).map_or(-1, |()| 0)
}

/// ChParticleCloud::SetParticlePositions with the x, y, z triples of the values buffer. Returns 0, or -1.
#[no_mangle]
pub extern "C" fn particle_cloud_positions(cloud: usize) -> i32 {
    let positions = DATA.with_borrow(Clone::clone);
    with_cloud(cloud, |c, w| c.set_particle_positions(w, &positions).ok()).map_or(-1, |()| 0)
}

/// Change one setting of a cloud: 0 SetMass, 1 SetFixed, 2 EnableCollision, 3 SetLimitSpeed, 4 SetMaxLinVel,
/// 5 SetMaxAngVel, 6 SetSleepTime, 7 SetSleepMinLinVel, 8 SetSleepMinAngVel (flags 0 or 1, speeds floats),
/// 9 ForceToRest, 10 ClampSpeed, 11 SetInertiaXX and 12 SetInertiaXY with the three values of the values buffer,
/// 13 UserForce and UserTorque of particle `value` with the six values of the values buffer. Returns 0, or -1 with
/// no change.
#[no_mangle]
pub extern "C" fn particle_cloud_set(cloud: usize, op: u32, value: f64) -> i32 {
    let d = DATA.with_borrow(Clone::clone);
    let three = <[f64; 3]>::try_from(&d[..])
        .ok()
        .map(|[x, y, z]| Vec3::new(x, y, z));
    with_cloud(cloud, |c, w| match op {
        0 => c.set_mass(w, value).ok(),
        1 => c.set_fixed(w, flag(value)?).ok(),
        2 => c.enable_collision(w, flag(value)?).ok(),
        3 => c.set_limit_speed(w, flag(value)?).ok(),
        4 => c.set_max_lin_vel(w, speed(value)?).ok(),
        5 => c.set_max_ang_vel(w, speed(value)?).ok(),
        6 => {
            c.set_sleep_time(speed(value)?);
            Some(())
        }
        7 => {
            c.set_sleep_min_lin_vel(speed(value)?);
            Some(())
        }
        8 => {
            c.set_sleep_min_ang_vel(speed(value)?);
            Some(())
        }
        9 => c.force_to_rest(w).ok(),
        10 => c.clamp_speed(w).ok(),
        11 => c.set_inertia_xx(w, three?).ok(),
        12 => c.set_inertia_xy(w, three?).ok(),
        13 => {
            let [fx, fy, fz, tx, ty, tz] = <[f64; 6]>::try_from(&d[..]).ok()?;
            if !(0. ..=f64::from(u32::MAX)).contains(&value) || value.fract() != 0. {
                return None;
            }
            c.set_user_load(
                w,
                value as usize,
                Vec3::new(fx, fy, fz),
                Vec3::new(tx, ty, tz),
            )
            .ok()
        }
        _ => None,
    })
    .map_or(-1, |()| 0)
}

/// Write the state of a cloud to the values buffer and return its length, or -1: number of particles, coordinates
/// at position and velocity level, active, collision, speed limit, mass, inertia xx (3), xy (3), max linear and
/// angular speeds, sleep time and speeds (3), then for each particle its body index, position, rotation (w, x, y,
/// z), velocity, angular velocity in world axes, user force and user torque.
#[no_mangle]
pub extern "C" fn particle_cloud_state(cloud: usize) -> i32 {
    let Some(out) = with_cloud(cloud, |c, w| {
        let flags = [c.is_active(), c.is_collision_enabled(), c.limit_speed()]
            .map(|b| f64::from(u8::from(b)));
        let mut out = vec![
            c.num_particles() as f64,
            c.num_coords_pos_level() as f64,
            c.num_coords_vel_level() as f64,
        ];
        out.extend(flags);
        out.push(c.mass());
        let (xx, xy) = (c.inertia_xx(), c.inertia_xy());
        out.extend([xx.x, xx.y, xx.z, xy.x, xy.y, xy.z]);
        out.extend(
            [
                c.max_lin_vel(),
                c.max_ang_vel(),
                c.sleep_time(),
                c.sleep_min_lin_vel(),
                c.sleep_min_ang_vel(),
            ]
            .map(f64::from),
        );
        for n in 0..c.num_particles() {
            let f = c.particle_frame(w, n)?;
            let (v, a) = (c.particle_vel(w, n)?, c.particle_angular_velocity(w, n)?);
            let (force, torque) = c.user_load(n)?;
            let q = f.rotation;
            out.push(c.particle(n)? as f64);
            out.extend([f.position.x, f.position.y, f.position.z, q.w, q.x, q.y, q.z]);
            for u in [v, a, force, torque] {
                out.extend([u.x, u.y, u.z]);
            }
        }
        Some(out)
    }) else {
        return -1;
    };
    let n = out.len() as i32;
    DATA.with(|d| d.replace(out));
    n
}
