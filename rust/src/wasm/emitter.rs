//! Particle factory ABI. Each instance owns an 80-number configuration
//! buffer and a separate snapshot with five totals and 18 numbers per body.

use crate::{
    math::{Frame, Quat, Vec3},
    particle::{
        event::Trigger,
        flow::{Flow, Rate},
        random::{Alignment, Position, Velocity},
        shape::{Family, Shape},
        Config, Emitter, FamilyMode, SourceMotion,
    },
};
use std::cell::RefCell;

type Input = [f64; 80];

thread_local! {
    static CONFIG: RefCell<Input> = const { RefCell::new([0.; 80]) };
    static EMITTER: RefCell<Option<Emitter>> = const { RefCell::new(None) };
    static DATA: RefCell<Vec<f64>> = const { RefCell::new(Vec::new()) };
}

#[no_mangle]
pub extern "C" fn emitter_buffer() -> *mut f64 {
    CONFIG.with_borrow_mut(|values| values.as_mut_ptr())
}

fn integer(x: f64) -> Option<u32> {
    if !(0.0..=u32::MAX as f64).contains(&x) || x.fract() != 0.0 {
        return None;
    }
    Some(x as u32)
}

fn flag(x: f64) -> Option<bool> {
    match x {
        0.0 => Some(false),
        1.0 => Some(true),
        _ => None,
    }
}

fn decode(a: &Input, chrono: bool) -> Option<Config> {
    if !a.iter().all(|x| x.is_finite()) {
        return None;
    }
    let vector = |i: usize| Vec3::new(a[i], a[i + 1], a[i + 2]);
    let frame = |i: usize| {
        let q = Quat::new(a[i + 3], a[i + 4], a[i + 5], a[i + 6]);
        let norm = q.norm();
        (norm.is_finite() && norm >= f64::MIN_POSITIVE).then(|| Frame::new(vector(i), q))
    };

    let position = match integer(a[10])? {
        0 => Position::Point,
        1 => Position::Rectangle {
            width: a[11],
            height: a[12],
        },
        2 => Position::Box(vector(11)),
        3 => Position::Disk(a[11]),
        _ => return None,
    };
    let (min, max) = (a[18], a[19]);
    let velocity = match integer(a[14])? {
        0 => Velocity::Constant(vector(15)),
        1 => Velocity::Direction {
            direction: vector(15),
            min,
            max,
        },
        2 => Velocity::Isotropic { min, max },
        _ => return None,
    };
    let alignment = if flag(a[23])? {
        Alignment::Uniform
    } else {
        Alignment::Fixed(Quat::IDENTITY)
    };
    let rate = match integer(a[25])? {
        0 => Rate::Count(a[26]),
        1 => Rate::Mass(a[26]),
        _ => return None,
    };
    let count_limit = if a[27] == -1. {
        None
    } else {
        Some(integer(a[27])?)
    };
    let mass_limit = (a[28] != -1.).then_some(a[28]);
    let flow = if chrono {
        Flow::chrono(rate, count_limit, mass_limit)?
    } else {
        Flow::new(rate, count_limit, mass_limit)?
    };
    let trigger = match integer(a[29])? {
        0 => None,
        1 => Some(Trigger::Rectangle {
            frame: frame(30)?,
            width: a[37],
            height: a[38],
        }),
        kind @ (2 | 3) => Some(Trigger::Box {
            frame: frame(30)?,
            lengths: vector(37),
            outside: kind == 3,
        }),
        _ => return None,
    };
    let n = integer(a[41])?;
    if !(1..=4).contains(&n) {
        return None;
    }
    let mut families = Vec::with_capacity(n as usize);
    for i in (42..74).step_by(8).take(n as usize) {
        let shape = match integer(a[i])? {
            0 => Shape::Sphere(a[i + 1]),
            1 => Shape::Box(vector(i + 1)),
            2 => Shape::Capsule {
                radius: a[i + 1],
                height: a[i + 2],
            },
            3 => Shape::Cylinder {
                radius: a[i + 1],
                height: a[i + 2],
            },
            _ => return None,
        };
        families.push(Family {
            shape,
            density: a[i + 4],
            weight: a[i + 5],
            min_scale: a[i + 6],
            max_scale: a[i + 7],
        });
    }
    Some(Config {
        gravity: vector(0),
        frame: frame(3)?,
        position,
        velocity,
        angular_velocity: Velocity::Constant(vector(20)),
        alignment,
        jitter: flag(a[24])?,
        flow,
        trigger,
        remove: flag(a[40])?,
        families,
        owner_velocity: vector(74),
        owner_angular_velocity: vector(77),
    })
}

/// Invalid configurations leave any running simulation intact.
#[no_mangle]
pub extern "C" fn emitter_init(seed: u32) -> i32 {
    init(seed, false, None)
}

#[no_mangle]
pub extern "C" fn emitter_init_chrono(seed: u32) -> i32 {
    init(seed, true, None)
}

/// Opt-in family balancing, independent of the flow budget mode.
#[no_mangle]
pub extern "C" fn emitter_init_families(seed: u32, chrono: u32, mass: u32) -> i32 {
    if chrono > 1 || mass > 1 {
        return 0;
    }
    let mode = if mass == 1 {
        FamilyMode::Mass
    } else {
        FamilyMode::Count
    };
    init(seed, chrono == 1, Some(mode))
}

fn init(seed: u32, chrono: bool, balance: Option<FamilyMode>) -> i32 {
    let Some(emitter) =
        CONFIG
            .with_borrow(|a| decode(a, chrono))
            .and_then(|config| match balance {
                Some(mode) => Emitter::from_families(config, seed, mode),
                None => Emitter::new(config, seed),
            })
    else {
        return 0;
    };
    EMITTER.with(|state| state.replace(Some(emitter)));
    1
}

/// xyz, wxyz and full box lengths in the first ten entries of emitter_buffer.
#[no_mangle]
pub extern "C" fn emitter_set_box_remover(outside: u32, margin: f64) -> bool {
    if outside > 1 {
        return false;
    }
    let remover = CONFIG.with_borrow(|a| Trigger::Box {
        frame: Frame {
            position: Vec3::new(a[0], a[1], a[2]),
            rotation: Quat::new(a[3], a[4], a[5], a[6]),
        },
        lengths: Vec3::new(a[7], a[8], a[9]),
        outside: outside == 1,
    });
    EMITTER.with_borrow_mut(|state| {
        state
            .as_mut()
            .is_some_and(|e| e.set_box_remover(remover, margin))
    })
}

/// Collision envelope and suggested safe margin in metres of the particles
/// created from now on; false, unchanged, for a negative or non-finite value.
#[no_mangle]
pub extern "C" fn emitter_set_particle_collision(envelope: f64, margin: f64) -> bool {
    EMITTER.with_borrow_mut(|state| {
        state
            .as_mut()
            .is_some_and(|e| e.set_particle_collision(envelope, margin))
    })
}

/// Cumulative kg removed by the box, or NaN if unconfigured.
#[no_mangle]
pub extern "C" fn emitter_removed_mass() -> f64 {
    EMITTER.with_borrow(|state| {
        state
            .as_ref()
            .and_then(Emitter::removals)
            .map_or(f64::NAN, |s| s.mass)
    })
}

#[no_mangle]
pub extern "C" fn emitter_step(dt: f64) -> i32 {
    advance(dt, None)
}

/// Read the first 14 entries of emitter_buffer: xyz, wxyz, world linear
/// and angular velocities, then a 0/1 speed-inheritance flag.
#[no_mangle]
pub extern "C" fn emitter_step_moving(dt: f64) -> i32 {
    let source = CONFIG.with_borrow(|a| {
        let vector = |i: usize| Vec3::new(a[i], a[i + 1], a[i + 2]);
        Some(SourceMotion {
            frame: Frame {
                position: vector(0),
                rotation: Quat::new(a[3], a[4], a[5], a[6]),
            },
            velocity: vector(7),
            angular_velocity: vector(10),
            inherit_speed: flag(a[13])?,
        })
    });
    source.map_or(-1, |owner| advance(dt, Some(owner)))
}

fn advance(dt: f64, owner: Option<SourceMotion>) -> i32 {
    EMITTER
        .with_borrow_mut(|state| {
            let model = state.as_mut()?;
            match owner {
                Some(source) => model.step_moving(dt, source)?,
                None => model.step(dt)?,
            }
            i32::try_from(model.bodies().len()).ok()
        })
        .unwrap_or(-1)
}

fn snapshot(model: &Emitter, data: &mut Vec<f64>) -> Option<*const f64> {
    let size = model.bodies().len().checked_mul(18)?.checked_add(5)?;
    data.clear();
    data.try_reserve(size).ok()?;
    let flow = model.flow();
    let events = model.events();
    data.extend([
        f64::from(flow.count()),
        flow.mass(),
        f64::from(events.count),
        events.mass,
        model.time(),
    ]);
    for body in model.bodies() {
        let (p, v, q, w) = (
            body.position,
            body.velocity,
            body.orientation,
            body.angular_velocity,
        );
        // Preserve the original 18-value stride. Positive radii denote spheres,
        // zero denotes boxes. Negative radii use Z for a cylinder's positive
        // height, or X for a capsule's possibly zero straight length.
        let (radius, size) = if let Some(c) = body.capsule {
            (-c.radius(), Vec3::X * c.height())
        } else if let Some(c) = body.cylinder {
            (-c.radius(), Vec3::Z * c.height())
        } else {
            (body.radius, body.cuboid.map_or(Vec3::ZERO, |b| b.lengths()))
        };
        data.extend([
            body.mass(),
            p.x,
            p.y,
            p.z,
            v.x,
            v.y,
            v.z,
            q.w,
            q.x,
            q.y,
            q.z,
            w.x,
            w.y,
            w.z,
            radius,
            size.x,
            size.y,
            size.z,
        ]);
    }
    Some(data.as_ptr())
}

/// Snapshot memory remains valid until the next emitter snapshot.
#[no_mangle]
pub extern "C" fn emitter_data() -> *const f64 {
    EMITTER
        .with_borrow(|state| {
            let model = state.as_ref()?;
            DATA.with_borrow_mut(|data| snapshot(model, data))
        })
        .unwrap_or(std::ptr::null())
}

/// Configure the free collection box before the first step. A NaN margin
/// keeps the suggested safe margin of [crate::physics::Body::cuboid].
#[no_mangle]
pub extern "C" fn emitter_set_collector() -> bool {
    use crate::physics::{Body, Nsc};
    CONFIG.with_borrow(|a| {
        let vector = |i: usize| Vec3::new(a[i], a[i + 1], a[i + 2]);
        let Ok(mut body) = Body::cuboid(a[0], vector(4), vector(1)) else {
            return false;
        };
        body.orientation = Quat::new(a[7], a[8], a[9], a[10]);
        body.velocity = vector(11);
        body.angular_velocity = vector(14);
        // NaN keeps the safe margin of Body::cuboid, as a native collector.
        if !a[17].is_nan() {
            body.mesh_box_margin = a[17];
        }
        body.collision_envelope = a[23];
        let material = Nsc {
            friction: a[18],
            restitution: a[19],
            bounce_threshold: a[20],
            max_recovery_speed: a[21],
            recovery: a[22],
        };
        EMITTER.with_borrow_mut(|state| {
            state
                .as_mut()
                .is_some_and(|model| model.set_collector(body, material))
        })
    })
}

/// World state, contact wrench, family aggregates and surviving family IDs.
/// Shares storage with emitter_data. Copy either snapshot before reading the other.
#[no_mangle]
pub extern "C" fn emitter_collector_data() -> *const f64 {
    EMITTER
        .with_borrow(|state| {
            let model = state.as_ref()?;
            let (body, load) = model.collector()?;
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.try_reserve(19 + 4 * model.family_stats().len() + model.family_ids().len())
                    .ok()?;
                for v in [
                    body.position,
                    body.velocity,
                    body.angular_velocity,
                    load.force,
                    load.torque,
                ] {
                    data.extend([v.x, v.y, v.z]);
                }
                let q = body.orientation;
                data.extend([q.w, q.x, q.y, q.z]);
                for family in model.family_stats() {
                    data.extend([
                        f64::from(family.emitted.count),
                        family.emitted.mass,
                        f64::from(family.active.count),
                        family.active.mass,
                    ]);
                }
                data.extend(model.family_ids().iter().map(|&i| i as f64));
                Some(data.as_ptr())
            })
        })
        .unwrap_or(std::ptr::null())
}
