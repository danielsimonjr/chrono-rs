//! The lock joints with a law: ChLinkLockPulley, ChLinkLockGear, ChLinkLockClearance, ChLinkLockBrake and ChLinkLockScrew, in the place of
//! the standalone lock joint of `link_lock`, whose other exports work on them too.

use super::{
    geometry::index,
    link_lock::{frame, input, AnyLock, FRAME_VALUES, LOCK},
    links::publish,
};
use crate::{
    joints::{
        BrakeMode, LinkLockBrake, LinkLockClearance, LinkLockGear, LinkLockPulley, LinkLockScrew,
    },
    math::{Frame, Vec3},
};

/// Replace the lock joint by a new one of class 0 (pulley), 1 (gear), 2 (clearance), 3 (brake) or 4 (screw). The body states are
/// kept. False, unchanged, for another value.
#[no_mangle]
pub extern "C" fn link_law_create(class: f64) -> bool {
    let link = match index(class) {
        Some(0) => AnyLock::Pulley(LinkLockPulley::new()),
        Some(1) => AnyLock::Gear(LinkLockGear::new()),
        Some(2) => AnyLock::Clearance(LinkLockClearance::new()),
        Some(3) => AnyLock::Brake(LinkLockBrake::new()),
        Some(4) => AnyLock::Screw(LinkLockScrew::new()),
        _ => return false,
    };
    LOCK.with_borrow_mut(|(l, _)| *l = link);
    true
}

/// One setter; a flag is 0 or 1. False, unchanged, for another field or a value that the setter refuses.
///
/// - Pulley: 0 radius 1, 1 radius 2, 2 phase, 3 enforce phase, 4 reset the rotations.
/// - Gear: 0 ratio, 1 pressure angle, 2 pitch (helix) angle, 3 phase, 4 automatic phase, 5 epicyclic, 6 enforce phase,
///   7 reset the rotations, 8 rigid teeth, 9 teeth stiffness, 10 tangential teeth stiffness, 11 teeth damping.
/// - Clearance: 0 clearance, 1 friction, 2 restitution, 3 diameter.
/// - Screw: 0 thread, 1 transmission ratio.
/// - Brake: 0 torque, 1 sticking coefficient, 2 mode (0 rotation, 1 translation along X).
#[no_mangle]
pub extern "C" fn link_law_set(field: f64, value: f64) -> bool {
    let Some(field) = index(field) else {
        return false;
    };
    let on = value == 1.;
    let flag = on || value == 0.;
    LOCK.with_borrow_mut(|(link, _)| match link {
        AnyLock::Plain(_) => false,
        AnyLock::Pulley(p) => match field {
            0 => p.set_radius1(value),
            1 => p.set_radius2(value),
            2 => p.set_phase(value),
            3 if flag => {
                p.set_enforce_phase(on);
                true
            }
            4 => {
                p.reset_rotations();
                true
            }
            _ => false,
        },
        AnyLock::Gear(g) => {
            let mut s = g.spec();
            match field {
                0 => s.ratio = value,
                1 => s.pressure_angle = value,
                2 => s.helix_angle = value,
                3 => s.phase = value,
                4 if flag => s.automatic_phase = on,
                5 if flag => s.epicyclic = on,
                6 if flag => s.enforce_phase = on,
                7 => {
                    g.reset_rotations();
                    return true;
                }
                8 => {
                    g.set_teeth_rigid();
                    return true;
                }
                9 => return g.set_teeth_stiffness(value),
                10 => return g.set_teeth_stiffness_tangential(value),
                11 => return g.set_teeth_damping(value),
                _ => return false,
            }
            g.set_spec(s)
        }
        AnyLock::Clearance(c) => match field {
            0 => c.set_clearance(value),
            1 => c.set_friction(value),
            2 => c.set_restitution(value),
            3 => c.set_diameter(value),
            _ => false,
        },
        AnyLock::Screw(s) => match field {
            0 => s.set_thread(value),
            1 => s.set_transmission_ratio(value),
            _ => false,
        },
        AnyLock::Brake(b) => match field {
            0 => b.set_brake_torque(value),
            1 => b.set_sticking_coeff(value),
            2 if flag => {
                b.set_brake_mode(if on {
                    BrakeMode::TranslateX
                } else {
                    BrakeMode::Rotation
                });
                true
            }
            _ => false,
        },
    })
}

/// `SetTransmissionRatio(z1, z2)` of a gear. False, unchanged, for another joint or a ratio that is zero or not finite.
#[no_mangle]
pub extern "C" fn link_law_teeth_ratio(z1: f64, z2: f64) -> bool {
    LOCK.with_borrow_mut(|(link, _)| match link {
        AnyLock::Gear(g) => g.set_transmission_ratio_teeth(z1, z2),
        _ => false,
    })
}

/// `SetTeethCompliant(on, stiffness, damping)` of a gear. False, unchanged, for another joint or a value that is negative
/// or not finite.
#[no_mangle]
pub extern "C" fn link_law_teeth_compliant(on: bool, stiffness: f64, damping: f64) -> bool {
    LOCK.with_borrow_mut(|(link, _)| match link {
        AnyLock::Gear(g) => g.set_teeth_compliant(on, stiffness, damping),
        _ => false,
    })
}

/// `SetFrameShaft1` (`which` 0) or `SetFrameShaft2` (1) of a pulley or a gear, from the shared buffer (7 values).
#[no_mangle]
pub extern "C" fn link_law_shaft(which: f64) -> bool {
    let (Some(which), Some(f)) = (index(which), input(FRAME_VALUES).and_then(|v| frame(&v))) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, _)| match link {
        AnyLock::Pulley(p) => p.set_frame_shaft(which, f),
        AnyLock::Gear(g) => g.set_frame_shaft(which, f),
        _ => false,
    })
}

/// `Update(time, flags)` at the stored body states, with or without the flag VISUAL_ASSETS. False, unchanged, for a
/// non-finite time or result, or a pulley or gear without a belt or a contact point.
#[no_mangle]
pub extern "C" fn link_law_update(time: f64, visual_assets: bool) -> bool {
    LOCK.with_borrow_mut(|(link, bodies)| link.update_at(time, bodies, visual_assets).is_some())
}

/// Writes the settings and results of the joint and returns their count, zero for a plain lock joint.
///
/// - Pulley: radius 1 and 2, ratio, phase, enforce phase, rotation 1 and 2, shaft distance, upper belt points on pulley 1
///   and 2, lower ones (3 each), the shafts in their bodies, then in world axes (7 each): 48 values.
/// - Gear: ratio, pressure angle, pitch angle, phase, automatic phase, epicyclic, enforce phase, rotation 1 and 2, radius
///   1 and 2, contact point (3), compliant teeth, stiffness, damping, contact force, the shafts in their bodies, then
///   in world axes: 46 values.
/// - Clearance: clearance, friction, restitution, diameter, eccentricity, angular location, rotation angle, contact
///   point, normal and force (3 each), normal and tangential force, tangential speed: 19 values.
/// - Screw: thread, transmission ratio.
/// - Brake: torque, sticking coefficient, mode, last direction, must stick, stuck: 6 values.
#[no_mangle]
pub extern "C" fn link_law_state() -> usize {
    let vec = |v: &mut Vec<f64>, u: Vec3| v.extend([u.x, u.y, u.z]);
    let frames = |v: &mut Vec<f64>, f: [Frame; 2]| {
        for f in f {
            let (p, q) = (f.position, f.rotation);
            v.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
    };
    LOCK.with_borrow(|(link, [b1, b2])| {
        let mut v = Vec::new();
        match link {
            AnyLock::Plain(_) => return 0,
            AnyLock::Pulley(p) => {
                v.extend([
                    p.radius1(),
                    p.radius2(),
                    p.transmission_ratio(),
                    p.phase(),
                    f64::from(p.enforce_phase()),
                ]);
                v.extend(p.rotations());
                v.push(p.shafts_distance());
                for u in [p.belt_up(), p.belt_bottom()].concat() {
                    vec(&mut v, u);
                }
                frames(&mut v, p.frame_shafts());
                frames(&mut v, p.shafts_abs(b1, b2));
            }
            AnyLock::Gear(g) => {
                let s = g.spec();
                v.extend([s.ratio, s.pressure_angle, s.helix_angle, s.phase]);
                v.extend([s.automatic_phase, s.epicyclic, s.enforce_phase].map(f64::from));
                v.extend(g.rotations());
                v.extend(g.radii());
                vec(&mut v, g.contact_point());
                v.extend([
                    f64::from(g.is_teeth_compliant()),
                    g.teeth_stiffness(),
                    g.teeth_damping(),
                    g.contact_force(),
                ]);
                frames(&mut v, g.frame_shafts());
                frames(&mut v, g.shafts_abs(b1, b2));
            }
            AnyLock::Clearance(c) => {
                v.extend([
                    c.clearance(),
                    c.friction(),
                    c.restitution(),
                    c.diameter(),
                    c.eccentricity(),
                    c.axis_angular_location(),
                    c.rotation_angle(),
                ]);
                for u in [
                    c.contact_pos_abs(),
                    c.contact_normal_abs(),
                    c.contact_force_abs(),
                ] {
                    vec(&mut v, u);
                }
                v.extend([
                    c.contact_force_normal(),
                    c.contact_force_tangential(),
                    c.contact_speed_tangential(),
                ]);
            }
            AnyLock::Screw(s) => v.extend([s.thread(), s.transmission_ratio()]),
            AnyLock::Brake(b) => v.extend([
                b.brake_torque(),
                b.sticking_coeff(),
                f64::from(b.brake_mode() == BrakeMode::TranslateX),
                f64::from(b.last_direction()),
                f64::from(b.must_stick()),
                f64::from(b.is_stuck()),
            ]),
        }
        publish(&v)
    })
}

/// `LoadKRMMatrices(kfactor, rfactor, 0)` of a gear: the compliance of the row. NaN for another joint or a compliance that
/// is not finite.
#[no_mangle]
pub extern "C" fn link_law_krm(kfactor: f64, rfactor: f64) -> f64 {
    LOCK.with_borrow(|(link, _)| match link {
        AnyLock::Gear(g) => g.load_krm(kfactor, rfactor).unwrap_or(f64::NAN),
        _ => f64::NAN,
    })
}

/// `SaveInternalState` of a pulley (32 values) or a gear (33), in the order of the C++ checkpoint; zero for another joint.
#[no_mangle]
pub extern "C" fn link_law_internal_state() -> usize {
    LOCK.with_borrow(|(link, _)| match link {
        AnyLock::Pulley(p) => publish(&p.save_internal_state()),
        AnyLock::Gear(g) => publish(&g.save_internal_state()),
        _ => 0,
    })
}

/// `LoadInternalState` of a pulley or a gear from `len` values of the shared buffer. False, unchanged, for another joint,
/// another length or a value that is not valid.
#[no_mangle]
pub extern "C" fn link_law_load_internal_state(len: usize) -> bool {
    if len > 64 {
        return false;
    }
    let Some(v) = input(len) else {
        return false;
    };
    LOCK.with_borrow_mut(|(link, _)| match link {
        AnyLock::Pulley(p) => p.load_internal_state(&v),
        AnyLock::Gear(g) => g.load_internal_state(&v),
        _ => false,
    })
}
