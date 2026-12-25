//! Coupled shaft and rigid-body dynamics for one WebAssembly instance.
use super::{joint_links::frame, shafts::TRAIN, WORLD};
use crate::{
    coupled::{Coupling, Couplings, Guide, Spindle},
    math::Vec3,
};
use std::cell::RefCell;

thread_local! {
    pub(super) static COUPLINGS: RefCell<Couplings> = RefCell::new(Couplings::default());
}

#[no_mangle]
pub extern "C" fn shaft_count() -> usize {
    TRAIN.with_borrow(|train| train.shafts.len())
}

/// The axis and translation anchor are in body-local coordinates.
#[no_mangle]
pub extern "C" fn coupling_add(
    kind: u32,
    shaft: usize,
    body: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
) -> i32 {
    let axis = Vec3::new(x, y, z);
    let link = match kind {
        0 => Coupling::Rotation { shaft, body, axis },
        1 => Coupling::Translation {
            shaft,
            body,
            axis,
            point: Vec3::new(u, v, w),
        },
        _ => return -1,
    };
    add(link)
}

/// Gearbox shaft axes are specified in the housing's local frame.
#[no_mangle]
pub extern "C" fn gearbox_add(
    a: usize,
    b: usize,
    body: usize,
    ratio: f64,
    angled: u32,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
) -> i32 {
    let output_axis = match angled {
        0 => None,
        1 => Some(Vec3::new(u, v, w)),
        _ => return -1,
    };
    add(Coupling::Gearbox {
        a,
        b,
        body,
        ratio,
        axis: Vec3::new(x, y, z),
        output_axis,
    })
}

fn add(link: Coupling) -> i32 {
    WORLD.with_borrow(|world| {
        TRAIN.with_borrow(|train| {
            COUPLINGS.with_borrow_mut(|couplings| {
                couplings
                    .add(link, world, train)
                    .and_then(|id| i32::try_from(id).ok())
                    .unwrap_or(-1)
            })
        })
    })
}

/// ChLinkMotorRotationDriveline (`linear` 0) or ChLinkMotorLinearDriveline (`linear` 1). The frames are world poses (position,
/// then the unit quaternion w, x, y, z) on bodies A and B. `hold` is 0 free, 1 revolute, 2 cylindrical or 3 Oldham for a
/// rotation, and 0 free, 1 prismatic or 2 spherical for a translation. (dx, dy, dz) is the axis of the rotational shaft 2 of the
/// linear motor in frame B. The inertias belong to the two or three new shafts. Returns the first new coupling, or -1. The new
/// joint, shafts and couplings are the last ones of their lists.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn driveline_motor(
    linear: u32,
    a: usize,
    b: usize,
    ax: f64,
    ay: f64,
    az: f64,
    aw: f64,
    aqx: f64,
    aqy: f64,
    aqz: f64,
    bx: f64,
    by: f64,
    bz: f64,
    bw: f64,
    bqx: f64,
    bqy: f64,
    bqz: f64,
    hold: u32,
    dx: f64,
    dy: f64,
    dz: f64,
    i0: f64,
    i1: f64,
    i2: f64,
) -> i32 {
    let frames = [
        frame([ax, ay, az], [aw, aqx, aqy, aqz]),
        frame([bx, by, bz], [bw, bqx, bqy, bqz]),
    ];
    WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| {
                let bodies = [a, b];
                let motor = match (linear, hold) {
                    (0, 0..=3) => {
                        let spindle = Spindle::ALL[hold as usize];
                        let inertia = [i0, i1];
                        couplings
                            .add_rotation_driveline(bodies, frames, spindle, inertia, world, train)
                    }
                    (1, 0..=2) => {
                        let guide = Guide::ALL[hold as usize];
                        let axis = Vec3::new(dx, dy, dz);
                        let inertia = [i0, i1, i2];
                        couplings.add_linear_driveline(
                            bodies, frames, guide, axis, inertia, world, train,
                        )
                    }
                    _ => None,
                };
                motor
                    .and_then(|m| i32::try_from(m.couplings[0]).ok())
                    .unwrap_or(-1)
            })
        })
    })
}

/// GetNumConstraints of a ChLinkMotorRotationDriveline (`linear` 0) or ChLinkMotorLinearDriveline (`linear` 1) with the
/// holding rows `hold` of driveline_motor, or -1 for an unknown code.
#[no_mangle]
pub extern "C" fn driveline_constraints(linear: u32, hold: u32) -> i32 {
    let count = match linear {
        0 => Spindle::ALL
            .get(hold as usize)
            .map(|s| s.driveline_constraints()),
        1 => Guide::ALL
            .get(hold as usize)
            .map(|g| g.driveline_constraints()),
        _ => None,
    };
    count.and_then(|n| i32::try_from(n).ok()).unwrap_or(-1)
}

/// Component `axis` (0 to 2) of GetInnerShaft2RotDirection of the linear driveline motor that holds `coupling`, or NaN.
#[no_mangle]
pub extern "C" fn driveline_direction(coupling: usize, axis: usize) -> f64 {
    COUPLINGS.with_borrow(|couplings| {
        couplings
            .inner_shaft2_rot_direction(coupling)
            .and_then(|d| [d.x, d.y, d.z].get(axis).copied())
            .unwrap_or(f64::NAN)
    })
}

/// Torques on shafts A and B, then the housing's local XYZ torque.
#[no_mangle]
pub extern "C" fn gearbox_read(id: usize, field: usize) -> f64 {
    COUPLINGS.with_borrow(|couplings| {
        let Some((a, b, housing)) = couplings.gearbox_reactions(id) else {
            return f64::NAN;
        };
        [a, b, housing.x, housing.y, housing.z]
            .get(field)
            .copied()
            .unwrap_or(f64::NAN)
    })
}

/// Last solved multiplier, or NaN for an unsolved or invalid coupling.
#[no_mangle]
pub extern "C" fn coupling_read(id: usize) -> f64 {
    COUPLINGS.with_borrow(|couplings| couplings.reactions.get(id).copied().unwrap_or(f64::NAN))
}

/// Advance the world and the shaft train with their couplings by `dt` (s).
#[no_mangle]
pub extern "C" fn shaft_coupled_step(dt: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| couplings.step(world, train, dt).is_ok())
        })
    })
}

#[no_mangle]
pub extern "C" fn shaft_coupled_step_warm(dt: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| couplings.step_warm(world, train, dt).is_ok())
        })
    })
}

#[no_mangle]
pub extern "C" fn gearbox_set_ratio(id: usize, ratio: f64) -> bool {
    WORLD.with_borrow(|w| {
        TRAIN.with_borrow(|t| COUPLINGS.with_borrow_mut(|c| c.set_gearbox_ratio(id, ratio, w, t)))
    })
}

#[no_mangle]
pub extern "C" fn gearbox_set_axis(id: usize, x: f64, y: f64, z: f64, output: u32) -> bool {
    output <= 1
        && WORLD.with_borrow(|w| {
            TRAIN.with_borrow(|t| {
                COUPLINGS.with_borrow_mut(|c| {
                    c.set_gearbox_axis(id, Vec3::new(x, y, z), output == 1, w, t)
                })
            })
        })
}

#[no_mangle]
pub extern "C" fn gearbox_state(id: usize) -> usize {
    let Some(s) = WORLD.with_borrow(|w| {
        TRAIN.with_borrow(|t| COUPLINGS.with_borrow(|c| c.gearbox_state(id, w, t)))
    }) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|data| {
        let out = s.output_axis.unwrap_or(Vec3::ZERO);
        data.clear();
        data.extend([
            s.a as f64,
            s.b as f64,
            s.body as f64,
            s.ratio,
            s.axis.x,
            s.axis.y,
            s.axis.z,
            f64::from(s.output_axis.is_some()),
            out.x,
            out.y,
            out.z,
        ]);
        data.extend(s.speeds);
        data.extend([s.spin.x, s.spin.y, s.spin.z, s.residual]);
        if let Some(p) = s.power {
            data.extend([p.input, p.output, p.housing]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn shaft_body_edit(id: usize, field: u32, x: f64, y: f64, z: f64) -> bool {
    let v = Vec3::new(x, y, z);
    WORLD.with_borrow(|w| {
        TRAIN.with_borrow(|t| {
            COUPLINGS.with_borrow_mut(|c| match field {
                0 => c.set_shaft_direction(id, v, w, t),
                1 => c.set_shaft_point(id, v, w, t),
                _ => false,
            })
        })
    })
}

#[no_mangle]
pub extern "C" fn shaft_body_state(id: usize) -> usize {
    let Some(s) = WORLD.with_borrow(|w| {
        TRAIN.with_borrow(|t| COUPLINGS.with_borrow(|c| c.shaft_body_state(id, w, t)))
    }) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|d| {
        let p = s.point.unwrap_or(Vec3::ZERO);
        d.clear();
        d.extend([
            s.shaft as f64,
            s.body as f64,
            s.axis.x,
            s.axis.y,
            s.axis.z,
            f64::from(s.point.is_some()),
            p.x,
            p.y,
            p.z,
            s.shaft_speed,
            s.body_speed,
            s.residual,
        ]);
        if let Some(r) = s.chrono_reaction {
            d.extend([r.shaft, r.body.x, r.body.y, r.body.z]);
        }
        d.len()
    })
}
