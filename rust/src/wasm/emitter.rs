//! Particle factory ABI. Each instance owns an 80-number configuration
//! buffer and a separate snapshot with five totals and 18 numbers per body.

use crate::{
    math::{Frame, Quat, Vec3},
    particle::{
        event::Trigger,
        flow::{Flow, Rate},
        random::{Alignment, Position, Velocity},
        shape::{Family, Shape},
        Config, Emitter, SourceMotion,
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
    init(seed, false)
}

#[no_mangle]
pub extern "C" fn emitter_init_chrono(seed: u32) -> i32 {
    init(seed, true)
}

fn init(seed: u32, chrono: bool) -> i32 {
    let Some(emitter) = CONFIG
        .with_borrow(|a| decode(a, chrono))
        .and_then(|config| Emitter::new(config, seed))
    else {
        return 0;
    };
    EMITTER.with(|state| state.replace(Some(emitter)));
    1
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

/// Snapshot memory remains valid until the next emitter_data call.
#[no_mangle]
pub extern "C" fn emitter_data() -> *const f64 {
    EMITTER
        .with_borrow(|state| {
            let model = state.as_ref()?;
            DATA.with_borrow_mut(|data| snapshot(model, data))
        })
        .unwrap_or(std::ptr::null())
}
