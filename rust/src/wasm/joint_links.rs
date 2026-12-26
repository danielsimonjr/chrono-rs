//! ChLinkLock subclasses with imposed motion and the other joints that add
//! rows of their own (marker links). Each export validates its input and
//! leaves the world unchanged on failure. Laws use the motion-law encoding
//! of the motor exports: kind 0 constant, 1 ramp, 2 sine, then four values.

use super::{
    geometry::{index, DATA},
    Joint, Vec3, WORLD,
};
use crate::{
    coupled::Spindle,
    joints::{sequence_from_code, LineSegment},
    math::{Frame, Quat},
    shaft::MotorFunction,
};
use std::cell::Cell;

thread_local! {
    /// Laws staged by `motion_imposed_law`: x, y, z, then the three angles.
    static MOTION_LAWS: Cell<[Option<MotorFunction>; 6]> = const { Cell::new([None; 6]) };
}

fn motion_law(kind: f64, a: f64, b: f64, c: f64, d: f64) -> Option<MotorFunction> {
    MotorFunction::unpack(u8::try_from(index(kind)?).ok()?, [a, b, c, d])
}

/// ChLinkLockLinActuator between the world points (ax, ay, az) on body A and
/// (bx, by, bz) on body B. The distance is `law(t) + offset`.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lin_actuator_joint(
    a: usize,
    b: usize,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    kind: f64,
    p0: f64,
    p1: f64,
    p2: f64,
    p3: f64,
    offset: f64,
) -> bool {
    let Some(law) = motion_law(kind, p0, p1, p2, p3) else {
        return false;
    };
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::lin_actuator(
            a,
            b,
            Vec3::new(ax, ay, az),
            Vec3::new(bx, by, bz),
            law,
            offset,
            world.bodies(),
        ) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// ChLinkLockTrajectory. Marker 1 is the body-A point (lx, ly, lz). The line
/// runs from (ax, ay, az) to (bx, by, bz) in body B axes, and the law gives s(t).
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn trajectory_joint(
    a: usize,
    b: usize,
    lx: f64,
    ly: f64,
    lz: f64,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    kind: f64,
    p0: f64,
    p1: f64,
    p2: f64,
    p3: f64,
    modulo: u32,
) -> bool {
    let Some(law) = motion_law(kind, p0, p1, p2, p3) else {
        return false;
    };
    if modulo > 1 {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let line = LineSegment {
            a: Vec3::new(ax, ay, az),
            b: Vec3::new(bx, by, bz),
        };
        let Some(joint) = Joint::trajectory(
            a,
            b,
            Vec3::new(lx, ly, lz),
            line,
            law,
            modulo == 1,
            world.bodies(),
        ) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// ChLinkLockPointSpline. Marker 1 is the world point (px, py, pz) on body A.
/// The line runs from (ax, ay, az) to (bx, by, bz) in body B axes.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn point_spline_joint(
    a: usize,
    b: usize,
    px: f64,
    py: f64,
    pz: f64,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    tolerance: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        let line = LineSegment {
            a: Vec3::new(ax, ay, az),
            b: Vec3::new(bx, by, bz),
        };
        let Some(joint) =
            Joint::point_spline(a, b, Vec3::new(px, py, pz), line, tolerance, world.bodies())
        else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// ChLinkLockPulley with the belt length held. Shaft A is the world point
/// (ax, ay, az) with axis (dax, day, daz) on body A, shaft B likewise on body B.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn pulley_joint(
    a: usize,
    b: usize,
    ax: f64,
    ay: f64,
    az: f64,
    dax: f64,
    day: f64,
    daz: f64,
    bx: f64,
    by: f64,
    bz: f64,
    dbx: f64,
    dby: f64,
    dbz: f64,
    radius_a: f64,
    radius_b: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::pulley(
            a,
            b,
            Vec3::new(ax, ay, az),
            Vec3::new(dax, day, daz),
            Vec3::new(bx, by, bz),
            Vec3::new(dbx, dby, dbz),
            radius_a,
            radius_b,
            world.bodies(),
        ) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// The spindle of a `SetSpindleConstraint` code.
fn spindle_of(code: u32) -> Option<Spindle> {
    Spindle::ALL.get(code as usize).copied()
}

/// ChLinkMotorRotationSpeed between `rotor` and `stator` at the world frame (position, then the unit quaternion w, x, y,
/// z, Z along the motor axis), with the speed in rad/s, `SetAngleOffset` in radians and the `SetSpindleConstraint`
/// code `spindle` (0 FREE, 1 REVOLUTE, 2 CYLINDRICAL, 3 OLDHAM; another code is refused).
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn rotation_speed_joint(
    rotor: usize,
    stator: usize,
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    offset: f64,
    spindle: u32,
) -> bool {
    let frame = Frame::new(Vec3::new(x, y, z), Quat::new(w, qx, qy, qz));
    let Some(spindle) = spindle_of(spindle) else {
        return false;
    };
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::rotation_speed_spindle(
            rotor,
            stator,
            frame,
            speed,
            offset,
            spindle,
            world.bodies(),
        ) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// Set the speed of a ChLinkMotorRotationSpeed in rad/s. False, changing nothing, for another joint or a non-finite
/// speed.
#[no_mangle]
pub extern "C" fn set_rotation_speed(id: usize, speed: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        world
            .joints
            .get_mut(id)
            .is_some_and(|j| j.set_rotation_speed(speed))
    })
}

/// `SetSpindleConstraint` of a ChLinkMotorRotationSpeed from the next step, with the codes of [rotation_speed_joint].
/// False, changing nothing, for another joint or code.
#[no_mangle]
pub extern "C" fn set_rotation_spindle(id: usize, spindle: u32) -> bool {
    WORLD.with_borrow_mut(|world| {
        (world.joints.get_mut(id).zip(spindle_of(spindle)))
            .is_some_and(|(j, spindle)| j.set_rotation_spindle(spindle))
    })
}

/// `GetMotorAngleDt` of a ChLinkMotorRotationSpeed in rad/s, or NaN for another joint.
#[no_mangle]
pub extern "C" fn rotation_speed_rate(id: usize) -> f64 {
    WORLD.with_borrow(|world| {
        (world.joints.get(id))
            .and_then(|j| j.rotation_speed_rate(world.bodies()))
            .unwrap_or(f64::NAN)
    })
}

/// `GetMotorTorque` (N·m) and `GetReaction2` force (N) and torque (N·m) in the axes of frame 2 of a
/// ChLinkMotorRotationSpeed after the last step (7 values), or 0 for another joint or before the first step.
#[no_mangle]
pub extern "C" fn rotation_speed_reaction(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some((joint, reaction)) = world.joints.get(id).zip(world.link_reaction(id)) else {
            return 0;
        };
        let Some((force, torque)) = joint.rotation_speed_reaction(&reaction, world.bodies()) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                -torque.z, force.x, force.y, force.z, torque.x, torque.y, torque.z,
            ]);
            data.len()
        })
    })
}

/// ChLinkLockGear. Shaft A is the world pose (position, then the unit quaternion w, x, y, z, Z along the shaft) on body
/// A, shaft B likewise on body B. `flags`: 1 epicyclic, 2 enforce the phase, 4 set the phase at the first update.
/// Angles in radians.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lock_gear_joint(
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
    ratio: f64,
    pressure_angle: f64,
    helix_angle: f64,
    phase: f64,
    flags: u32,
) -> bool {
    if flags > 7 {
        return false;
    }
    let spec = crate::joints::GearSpec {
        ratio,
        pressure_angle,
        helix_angle,
        epicyclic: flags & 1 != 0,
        enforce_phase: flags & 2 != 0,
        phase,
        automatic_phase: flags & 4 != 0,
    };
    let shaft_a = Frame::new(Vec3::new(ax, ay, az), Quat::new(aw, aqx, aqy, aqz));
    let shaft_b = Frame::new(Vec3::new(bx, by, bz), Quat::new(bw, bqx, bqy, bqz));
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::lock_gear(a, b, shaft_a, shaft_b, spec, world.bodies()) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// The settings of a screw or of a lock joint with a law ([Joint::link_parameters]), kind first: 1 screw (thread,
/// ratio), 2 linear actuator (law, offset), 3 trajectory (line ends, law, modulo), 4 point spline (line ends,
/// tolerance), 5 pulley (radii, ratio, world shaft points and directions), 6 clearance (clearance), 7 gear (ratio,
/// pressure angle, pitch angle, epicyclic, enforce phase, phase, world shaft points and directions, shaft frames in
/// the body axes). A law is five values (kind and four parameters): 0 constant, 1 ramp, 2 sine, and 6 to 8 the states
/// of a setpoint (value, rate and two times or values of its last call). 0 for another joint.
#[no_mangle]
pub extern "C" fn link_parameters(id: usize) -> usize {
    use crate::joints::LinkParameters as P;
    WORLD.with_borrow(|world| {
        let Some(p) = world
            .joints
            .get(id)
            .and_then(|j| j.link_parameters(world.bodies()))
        else {
            return 0;
        };
        let law = |f: MotorFunction| {
            let (kind, values) = f.packed();
            [f64::from(kind), values[0], values[1], values[2], values[3]]
        };
        let v3 = |v: Vec3| [v.x, v.y, v.z];
        let line = |l: LineSegment| [l.a.x, l.a.y, l.a.z, l.b.x, l.b.y, l.b.z];
        let mut out: Vec<f64> = Vec::new();
        match p {
            P::Screw {
                thread,
                transmission_ratio,
            } => out.extend([1., thread, transmission_ratio]),
            P::LinActuator { law: f, offset } => {
                out.push(2.);
                out.extend(law(f));
                out.push(offset);
            }
            P::Trajectory {
                line: l,
                law: f,
                modulo,
            } => {
                out.push(3.);
                out.extend(line(l));
                out.extend(law(f));
                out.push(f64::from(u8::from(modulo)));
            }
            P::PointSpline { line: l, tolerance } => {
                out.push(4.);
                out.extend(line(l));
                out.push(tolerance);
            }
            P::Pulley {
                radii,
                transmission_ratio,
                positions,
                directions,
            } => {
                out.extend([5., radii[0], radii[1], transmission_ratio]);
                for v in [positions[0], directions[0], positions[1], directions[1]] {
                    out.extend(v3(v));
                }
            }
            P::Clearance { clearance } => out.extend([6., clearance]),
            P::Gear {
                spec,
                frames,
                positions,
                directions,
            } => {
                out.extend([
                    7.,
                    spec.ratio,
                    spec.pressure_angle,
                    spec.helix_angle,
                    f64::from(u8::from(spec.epicyclic)),
                    f64::from(u8::from(spec.enforce_phase)),
                    spec.phase,
                ]);
                for v in [positions[0], directions[0], positions[1], directions[1]] {
                    out.extend(v3(v));
                }
                for f in frames {
                    out.extend(v3(f.position));
                    out.extend([f.rotation.w, f.rotation.x, f.rotation.y, f.rotation.z]);
                }
            }
        }
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(out);
            data.len()
        })
    })
}

/// The last update of a ChLinkLockGear: rotations a1, a2, radii r1, r2, world positions of markers 1 and 2, the world X
/// axis of marker 2, shaft 1 in the axes of A and the phase (17 values), or 0 for another joint.
#[no_mangle]
pub extern "C" fn gear_report(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(r) = world
            .joints
            .get(id)
            .and_then(|j| j.gear_report(world.bodies()))
        else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(r.rotations);
            data.extend(r.radii);
            for v in [r.markers[0], r.markers[1], r.axis, r.shaft_a] {
                data.extend([v.x, v.y, v.z]);
            }
            data.push(r.phase);
            data.len()
        })
    })
}

/// ChLinkLockClearance. Frame A is the world pose (position, then the unit
/// quaternion w, x, y, z) of the pin on body A, frame B the one of the hole on
/// body B, both with Z along the axis.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn clearance_joint(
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
    clearance: f64,
) -> bool {
    let pin = frame([ax, ay, az], [aw, aqx, aqy, aqz]);
    let hole = frame([bx, by, bz], [bw, bqx, bqy, bqz]);
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::clearance(a, b, pin, hole, clearance, world.bodies()) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

pub(super) fn frame([x, y, z]: [f64; 3], [w, qx, qy, qz]: [f64; 4]) -> Frame {
    Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(w, qx, qy, qz),
    }
}

/// Stage one of the six motion laws of `motion_imposed_joint`: slots 0 to 2 are
/// the position x, y and z, slots 3 to 5 the three angles. The law encoding is the
/// one of `lin_actuator_joint`.
#[no_mangle]
pub extern "C" fn motion_imposed_law(
    slot: usize,
    kind: f64,
    p0: f64,
    p1: f64,
    p2: f64,
    p3: f64,
) -> bool {
    let Some(law) = motion_law(kind, p0, p1, p2, p3) else {
        return false;
    };
    if slot >= 6 {
        return false;
    }
    MOTION_LAWS.with(|laws| {
        let mut all = laws.get();
        all[slot] = Some(law);
        laws.set(all);
    });
    true
}

/// ChLinkMotionImposed. Frame A is a world pose (position, then the unit
/// quaternion w, x, y, z) on body A, frame B likewise on body B. `sequence` is
/// 0 Euler ZXZ, 1 Cardan ZXY, 2 Cardan ZYX or 3 Cardan XYZ. The six laws come
/// from `motion_imposed_law` and are cleared by this call.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn motion_imposed_joint(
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
    sequence: f64,
) -> bool {
    let staged = MOTION_LAWS.with(|laws| laws.replace([None; 6]));
    let [Some(x), Some(y), Some(z), Some(ra), Some(rb), Some(rc)] = staged else {
        return false;
    };
    let Some(sequence) = index(sequence)
        .and_then(|code| u8::try_from(code).ok())
        .and_then(sequence_from_code)
    else {
        return false;
    };
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::motion_imposed(
            a,
            b,
            frame([ax, ay, az], [aw, aqx, aqy, aqz]),
            frame([bx, by, bz], [bw, bqx, bqy, bqz]),
            [x, y, z],
            [ra, rb, rc],
            sequence,
            world.bodies(),
        ) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// ChLinkMateGeneric: frames as for [motion_imposed_joint]; bit k of `mask` holds movement k of x, y, z, rx, ry, rz.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn mate_joint(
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
    mask: u32,
) -> bool {
    if mask > 63 {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let joint = Joint::mate(
            a,
            b,
            frame([ax, ay, az], [aw, aqx, aqy, aqz]),
            frame([bx, by, bz], [bw, bqx, bqy, bqz]),
            std::array::from_fn(|k| mask >> k & 1 == 1),
            world.bodies(),
        );
        let made = joint.is_some();
        world.joints.extend(joint);
        made
    })
}

/// ChLinkMotorRotation::GetMotorNumTurns of the motor angle `angle` (rad), or NaN when undefined.
#[no_mangle]
pub extern "C" fn motor_angle_turns(angle: f64) -> f64 {
    crate::joints::motor_num_turns(angle).map_or(f64::NAN, f64::from)
}

/// ChLinkMotorRotation::GetMotorAngleWrapped of the motor angle `angle` (rad): in [-pi, pi] as documented, or the compiled
/// value with `compiled_quirks`. NaN for an angle that is not finite.
#[no_mangle]
pub extern "C" fn motor_angle_wrapped(angle: f64, compiled_quirks: bool) -> f64 {
    crate::joints::motor_angle_wrapped(angle, compiled_quirks).unwrap_or(f64::NAN)
}
