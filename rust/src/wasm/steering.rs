//! Rack-and-pinion, rotary and Pitman arm steering in the rigid-body world.
use super::{
    geometry::{DATA, INPUT},
    wheeled::assemble,
    WORLD,
};
use crate::{
    math::{Frame, Quat, Vec3},
    physics::System,
    steering::{
        set_steering, steering_state, ColumnSpec, PitmanArm, PitmanSpec, Rack, RackSpec, RotaryArm,
        RotarySpec,
    },
};

pub(super) fn rack_ids(rack: Rack) -> [usize; 3] {
    [rack.link, rack.guide, rack.actuator]
}

pub(super) fn pitman_ids(pitman: PitmanArm) -> [usize; 6] {
    [
        pitman.link,
        pitman.arm,
        pitman.hinge,
        pitman.actuator,
        pitman.universal,
        pitman.idler,
    ]
}

pub(super) fn rotary_values(arm: RotaryArm) -> [f64; 6] {
    let p = arm.draglink;
    [
        arm.link as f64,
        arm.hinge as f64,
        arm.actuator as f64,
        p.x,
        p.y,
        p.z,
    ]
}

fn install<const N: usize>(mount: impl FnOnce(&str, &mut System) -> Option<[f64; N]>) -> usize {
    DATA.with_borrow_mut(|data| {
        // Reserve first so a failed allocation cannot leave an unreported assembly.
        data.clear();
        if data.try_reserve_exact(N).is_err() {
            return 0;
        }
        let handles = INPUT.with_borrow(|bytes| {
            let text = std::str::from_utf8(bytes).ok()?;
            WORLD.with_borrow_mut(|world| mount(text, world))
        });
        let Some(handles) = handles else {
            return 0;
        };
        data.extend(handles);
        data.len()
    })
}

/// Install a rack from the UTF-8 JSON input buffer at a chassis-local frame.
/// Return link, guide and actuator IDs in DATA, or a count of zero on failure.
#[no_mangle]
pub extern "C" fn steering_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> usize {
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(|text, world| {
        let rack = RackSpec::from_json(text)?.install(world, chassis, frame)?;
        Some(rack_ids(rack).map(|id| id as f64))
    })
}

/// Install a rotary arm from the UTF-8 JSON input buffer at a chassis-local frame.
/// Return link, hinge and actuator IDs and a body-local drag link point in DATA, or a count of zero on failure.
#[no_mangle]
pub extern "C" fn rotary_arm_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> usize {
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(|text, world| {
        let arm = RotarySpec::from_json(text)?.install(world, chassis, frame)?;
        Some(rotary_values(arm))
    })
}

/// Install a Pitman arm from UTF-8 JSON at a chassis-local frame. Return
/// link, arm, hinge, actuator, universal and idler IDs in DATA, or zero on failure.
#[no_mangle]
pub extern "C" fn pitman_arm_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> usize {
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(|text, world| {
        let pitman = PitmanSpec::from_json(text)?.install(world, chassis, frame)?;
        Some(pitman_ids(pitman).map(|id| id as f64))
    })
}

/// Install a Pitman arm from UTF-8 JSON with a steering column of shafts at a chassis-local frame. Return in DATA the body
/// count, then the link, arm, hinge, universal and idler IDs, the shafts C, C1, A1 and A, the motor, gear and column links,
/// the coupling, and the motor angle at full lock, or zero on failure. A rigid column needs zero stiffness.
#[no_mangle]
pub extern "C" fn pitman_column_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    ratio: f64,
    inertia: f64,
    stiffness: f64,
    rigid: u32,
) -> usize {
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    let stiffness = match rigid {
        0 => Some(stiffness),
        1 if stiffness == 0. => None,
        _ => return 0,
    };
    let column = ColumnSpec {
        ratio,
        inertia,
        stiffness,
    };
    let Some(arm) =
        INPUT.with_borrow(|bytes| PitmanSpec::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    assemble(
        15,
        |world, train, couplings| column.install(&arm, (world, train, couplings), chassis, frame),
        |data, p| {
            let [c, c1, a1, a] = p.shafts;
            data.extend(
                [
                    p.link,
                    p.arm,
                    p.hinge,
                    p.universal,
                    p.idler,
                    c,
                    c1,
                    a1,
                    a,
                    p.motor,
                    p.gear,
                    p.column,
                    p.coupling,
                ]
                .map(|id| id as f64),
            );
            data.push(p.full_lock);
        },
    )
}

#[no_mangle]
pub extern "C" fn steering_set(actuator: usize, input: f64) -> bool {
    WORLD.with_borrow_mut(|world| set_steering(world, actuator, input))
}

/// Report input, target, displacement and velocity in rack or arm coordinates.
#[no_mangle]
pub extern "C" fn steering_read(actuator: usize) -> usize {
    let Some(state) = WORLD.with_borrow(|world| steering_state(world, actuator)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(4).is_err() {
            return 0;
        }
        data.extend([
            state.input,
            state.target,
            state.displacement,
            state.velocity,
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn steering_rack_limit(actuator: usize, enabled: u32, speed: f64) -> bool {
    let limit = match enabled {
        0 if speed == 0. => None,
        1 => Some(speed),
        _ => return false,
    };
    WORLD.with_borrow_mut(|world| crate::steering::set_rack_speed_limit(world, actuator, limit))
}
