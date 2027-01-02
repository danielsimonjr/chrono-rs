//! Multibody assembly operations on the instance's rigid-body system.
mod body_easy;
mod markers_forces;
mod moving;
mod system_items;
mod system_meshes;
mod system_shafts;

use super::{
    geometry::{DATA, INPUT},
    Joint, Vec3, WORLD,
};
use crate::physics::object::MAX_NAME;
use crate::{
    drive::Drive,
    kinematics::MovingFrame,
    math::{Frame, Quat},
    physics::{
        ContactCompliance, ContactResistance, HertzMaterial, PhysicalSmcLaw, Smc, SmcAdhesion,
        SmcMaterial, SmcModel, Spring, System,
    },
};

/// Refresh JavaScript body handles after installing a variable-size assembly.
#[no_mangle]
pub extern "C" fn body_count() -> usize {
    WORLD.with_borrow(|world| world.bodies().len())
}

/// Most bodies that [duplicate_body] leaves in the world.
const MAX_DUPLICATED_BODIES: usize = 65_536;

/// `AddBody(chrono_types::make_shared<ChBody>(*body))`: add a copy of body `id` with a new identifier and tag -1
/// (the ChBody copy constructor) and return its index, or -1 for an unknown body or a world of 65,536 bodies.
#[no_mangle]
pub extern "C" fn duplicate_body(id: usize) -> i32 {
    WORLD.with_borrow_mut(|world| {
        if world.bodies().len() >= MAX_DUPLICATED_BODIES {
            return -1;
        }
        match world.body(id).cloned() {
            Some(body) => world.add_body(body) as i32,
            None => -1,
        }
    })
}

/// `ChObj::GetIdentifier` of body `id`, or NaN for an unknown body.
#[no_mangle]
pub extern "C" fn body_identifier(id: usize) -> f64 {
    WORLD.with_borrow(|world| {
        world
            .body(id)
            .map_or(f64::NAN, |b| f64::from(b.identifier()))
    })
}

/// `ChObj::GetTag` of body `id`, or NaN for an unknown body.
#[no_mangle]
pub extern "C" fn body_tag(id: usize) -> f64 {
    WORLD.with_borrow(|world| world.body(id).map_or(f64::NAN, |b| f64::from(b.tag())))
}

/// `ChObj::SetTag`.
#[no_mangle]
pub extern "C" fn set_body_tag(id: usize, tag: i32) -> bool {
    WORLD.with_borrow_mut(|world| world.body_mut(id).map(|b| b.set_tag(tag)).is_some())
}

/// The UTF-8 input bytes as a name of at most [MAX_NAME] bytes.
fn input_name<T>(f: impl FnOnce(&str) -> Option<T>) -> Option<T> {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_NAME {
            return None;
        }
        f(std::str::from_utf8(bytes).ok()?)
    })
}

/// `ChObj::SetName` of body `id` from the UTF-8 input bytes, at most 4096 of them.
#[no_mangle]
pub extern "C" fn set_body_name(id: usize) -> bool {
    input_name(|name| {
        WORLD.with_borrow_mut(|world| world.body_mut(id)?.set_name(name).then_some(()))
    })
    .is_some()
}

/// `ChObj::GetName` of body `id`: the name goes to the text buffer and the call returns its length in bytes, or
/// -1 for an unknown body.
#[no_mangle]
pub extern "C" fn body_name(id: usize) -> i32 {
    match WORLD.with_borrow(|world| world.body(id).map(|b| b.name().into_owned())) {
        Some(name) => super::mesh_io::text(name),
        None => -1,
    }
}

/// `ChSystem::SetName` from the UTF-8 input bytes, at most 4096 of them; a refused name keeps the old one.
#[no_mangle]
pub extern "C" fn system_set_name() -> bool {
    input_name(|name| WORLD.with_borrow_mut(|world| world.set_name(name).then_some(()))).is_some()
}

/// Replace the system by its copy without items (`ChSystem::Clone`), for an instance that holds a copy of the memory of
/// another one. False, with the system kept, if the name of the copy is too long.
#[no_mangle]
pub extern "C" fn system_keep_copy() -> bool {
    WORLD.with_borrow_mut(|world| {
        let copy = world.empty_copy();
        copy.map(|copy| *world = copy).is_some()
    })
}

/// `ChSystem::GetName`: the name goes to the text buffer and the call returns its length in bytes.
#[no_mangle]
pub extern "C" fn system_name() -> i32 {
    super::mesh_io::text(WORLD.with_borrow(|world| world.name().to_owned()))
}

/// `ChAssembly::SearchBody` with the UTF-8 input bytes as the name: the body index, or -1.
#[no_mangle]
pub extern "C" fn search_body() -> i32 {
    input_name(|name| WORLD.with_borrow(|world| world.search_body(name)))
        .and_then(|i| i32::try_from(i).ok())
        .unwrap_or(-1)
}

/// `ChAssembly::SearchBodyID`: the index of the body with this identifier, or -1.
#[no_mangle]
pub extern "C" fn search_body_id(identifier: u32) -> i32 {
    WORLD
        .with_borrow(|world| world.search_body_id(identifier))
        .and_then(|i| i32::try_from(i).ok())
        .unwrap_or(-1)
}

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
            // ChLinkLockLock (or ChLinkMateFix) at a world point.
            8 => Joint::weld_at(a, b, point, bodies),
            // ChLinkLockSpherical (or ChLinkMateSpherical) at a world point.
            9 => Joint::lock_spherical(a, b, point, bodies),
            _ => None,
        };
        let Some(j) = joint else { return false };
        world.joints.push(j);
        true
    })
}

/// Signed tension in a rod or unilateral distance limit, in newtons.
#[no_mangle]
pub extern "C" fn distance_reaction(id: usize) -> f64 {
    WORLD.with_borrow(|world| world.distance_reaction(id).unwrap_or(f64::NAN))
}

/// Reaction on the first body about its anchor after implicit hydraulics.
#[no_mangle]
pub extern "C" fn hydraulic_joint_reaction(id: usize) -> usize {
    WORLD.with_borrow(|world| write_reaction(world.hydraulic_joint_reaction(id)))
}

/// Flags 1 and 2 enable lower and upper limits respectively.
#[no_mangle]
pub extern "C" fn set_prismatic_limits(id: usize, flags: u32, min: f64, max: f64) -> bool {
    flags <= 3
        && WORLD.with_borrow_mut(|world| {
            world.set_prismatic_limits(
                id,
                (flags & 1 != 0).then_some(min),
                (flags & 2 != 0).then_some(max),
            )
        })
}

/// Returns the enabled bit mask and two finite slots, or -1 on failure.
#[no_mangle]
pub extern "C" fn prismatic_limits(id: usize) -> i32 {
    let Some([min, max]) = WORLD.with_borrow(|world| world.prismatic_limits(id)) else {
        return -1;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([min.unwrap_or_default(), max.unwrap_or_default()]);
    });
    i32::from(min.is_some()) | (i32::from(max.is_some()) << 1)
}

#[no_mangle]
pub extern "C" fn prismatic_travel(id: usize) -> f64 {
    WORLD.with_borrow(|world| world.prismatic_travel(id).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn prismatic_violation(id: usize) -> f64 {
    WORLD.with_borrow(|world| world.prismatic_violation(id).unwrap_or(f64::NAN))
}

/// World wrench on guide A about its anchor, in force then torque order.
#[no_mangle]
pub extern "C" fn prismatic_reaction(id: usize) -> usize {
    WORLD.with_borrow(|world| write_reaction(world.prismatic_reaction(id)))
}

/// World wrench on A about B's anchor, in force then torque order.
#[no_mangle]
pub extern "C" fn universal_reaction(id: usize) -> usize {
    WORLD.with_borrow(|world| write_reaction(world.universal_reaction(id)))
}

/// Row multipliers of a joint with its own rows, divided by the step.
/// Returns the number of values written to the data buffer, or zero.
#[no_mangle]
pub extern "C" fn link_multipliers(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(reaction) = world.link_reaction(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend_from_slice(&reaction.multipliers);
            data.len()
        })
    })
}

/// World-space loads on the two bodies of a joint with its own rows, A first.
#[no_mangle]
pub extern "C" fn link_reactions(id: usize) -> usize {
    WORLD.with_borrow(|world| write_anchors(world.link_reaction(id).map(|r| r.loads)))
}

/// ChLinkRevoluteTranslational from world-space geometry: pivot, axis Z,
/// slider point, direction X and direction Y. A zero flag keeps the
/// initial distance and a nonzero flag uses `distance` in metres.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn revolute_translational_joint(
    a: usize,
    b: usize,
    flag: u32,
    distance: f64,
    px: f64,
    py: f64,
    pz: f64,
    zx: f64,
    zy: f64,
    zz: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    xx: f64,
    xy: f64,
    xz: f64,
    yx: f64,
    yy: f64,
    yz: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::revolute_translational_at(
            a,
            b,
            Vec3::new(px, py, pz),
            Vec3::new(zx, zy, zz),
            Vec3::new(qx, qy, qz),
            Vec3::new(xx, xy, xz),
            Vec3::new(yx, yy, yz),
            (flag != 0).then_some(distance),
            world.bodies(),
        ) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// World-space reactions on the two bodies of a universal joint, A first.
#[no_mangle]
pub extern "C" fn universal_reactions(id: usize) -> usize {
    WORLD.with_borrow(|world| write_anchors(world.universal_reactions(id)))
}

#[no_mangle]
pub extern "C" fn prismatic_reactions(id: usize) -> usize {
    WORLD.with_borrow(|world| write_anchors(world.prismatic_reactions(id)))
}

#[no_mangle]
pub extern "C" fn distance_reactions(id: usize) -> usize {
    WORLD.with_borrow(|world| write_anchors(world.distance_reactions(id)))
}

fn write_anchors(loads: Option<[crate::joints::AnchorReaction; 2]>) -> usize {
    let Some(loads) = loads else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        for load in loads {
            for v in [
                load.anchor,
                load.force,
                load.torque,
                load.center,
                load.center_torque,
            ] {
                out.extend([v.x, v.y, v.z]);
            }
        }
        out.len()
    })
}

fn write_reaction(reaction: Option<crate::joints::JointReaction>) -> usize {
    let Some(load) = reaction else {
        return 0;
    };
    let (f, t) = (load.force, load.torque);
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
        out.len()
    })
}

/// Lock-formulation hinge. The world frame's local Z is its free axis.
#[no_mangle]
pub extern "C" fn lock_revolute_joint(
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> bool {
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::lock_revolute(a, b, frame, world.bodies()) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// Universal joint with an explicit world-space marker frame.
#[no_mangle]
pub extern "C" fn universal_frame_joint(
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> bool {
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    WORLD.with_borrow_mut(|world| {
        let Some(joint) = Joint::universal_frame(a, b, frame, world.bodies()) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// Attach a screw with a world-space axis and signed travel per revolution.
#[no_mangle]
pub extern "C" fn screw_joint(
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
    lead: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        let point = Vec3::new(x, y, z);
        let axis = Vec3::new(u, v, w);
        let Some(joint) = Joint::screw(a, b, point, axis, lead, world.bodies()) else {
            return false;
        };
        world.joints.push(joint);
        true
    })
}

/// Three world-space vectors. The last is a bearing axis, a ball center
/// or the hinge axis of a revolute-prismatic joint.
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
            2 => Joint::revolute_prismatic(a, b, point, axis, other, world.bodies()),
            _ => None,
        };
        let Some(joint) = joint else { return false };
        world.joints.push(joint);
        true
    })
}

/// `GetConstraintViolation` and the Jacobian of the ChLinkRevoluteSpherical joint `id` at the present pose
/// ([Joint::revolute_spherical_rows]): 26 values, the violation and 12 entries of the length row, then of the plane
/// row; a nonzero `compiled` gives the compiled plane row. Returns the count of values in the geometry buffer, or 0
/// for another joint.
#[no_mangle]
pub extern "C" fn revolute_spherical_rows(id: usize, compiled: u32) -> usize {
    WORLD.with_borrow(|world| {
        let Some(rows) = world
            .joints
            .get(id)
            .and_then(|j| j.revolute_spherical_rows(world.bodies(), compiled != 0))
        else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(rows.iter().flatten());
            out.len()
        })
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

fn write_body_vector(result: Vec3) -> usize {
    if !result.is_finite() {
        return 0;
    }
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([result.x, result.y, result.z]);
        out.len()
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
            7 => body.acceleration,
            8 => body.angular_acceleration,
            9 => body.point_velocity(v),
            10 => body.point_acceleration(v),
            11 => body.acceleration_at(v),
            _ => return 0,
        };
        write_body_vector(result)
    })
}

/// Transform a moving point's velocity or acceleration between body and world axes.
#[no_mangle]
pub extern "C" fn body_motion(
    id: usize,
    kind: u32,
    px: f64,
    py: f64,
    pz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    ax: f64,
    ay: f64,
    az: f64,
) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        let p = Vec3::new(px, py, pz);
        let v = Vec3::new(vx, vy, vz);
        let a = Vec3::new(ax, ay, az);
        if !p.is_finite() || !v.is_finite() || !a.is_finite() {
            return 0;
        }
        let result = match kind {
            0 => body.velocity_to_world(p, v),
            1 => body.velocity_to_local(p, v),
            2 => body.acceleration_to_world(p, v, a),
            3 => body.acceleration_to_local(p, v, a),
            _ => return 0,
        };
        write_body_vector(result)
    })
}

pub(super) fn read_moving_frame(data: &[f64]) -> Option<MovingFrame> {
    let mut motion = frame_components(data)?;
    if !motion.frame.rotation.norm().is_normal() {
        return None;
    }
    motion.frame.rotation = motion.frame.rotation.normalized();
    Some(motion)
}

fn frame_components(data: &[f64]) -> Option<MovingFrame> {
    if data.len() != 19 || !data.iter().all(|x| x.is_finite()) {
        return None;
    }
    let xyz = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
    let q = Quat::new(data[3], data[4], data[5], data[6]);
    Some(MovingFrame {
        frame: Frame {
            position: xyz(0),
            rotation: q,
        },
        velocity: xyz(7),
        angular_velocity: xyz(10),
        acceleration: xyz(13),
        angular_acceleration: xyz(16),
    })
}

pub(super) fn write_frame(result: MovingFrame, include_motion: bool) -> usize {
    if !result.is_finite() {
        return 0;
    }
    DATA.with_borrow_mut(|out| {
        let p = result.frame.position;
        let q = result.frame.rotation;
        out.clear();
        out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        if include_motion {
            for v in [
                result.velocity,
                result.angular_velocity,
                result.acceleration,
                result.angular_acceleration,
            ] {
                out.extend([v.x, v.y, v.z]);
            }
        }
        out.len()
    })
}

/// Read a body frame, transform DATA to world/local axes, or express another
/// body in this frame. The wire order is position, wxyz, v, omega, a, alpha.
#[no_mangle]
pub extern "C" fn moving_frame(id: usize, kind: u32, other: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        let reference = body.moving_frame();
        let result = match kind {
            0 => reference,
            1 | 2 => {
                let Some(input) = DATA.with_borrow(|data| read_moving_frame(data)) else {
                    return 0;
                };
                if kind == 1 {
                    reference.to_world(input)
                } else {
                    reference.to_local(input)
                }
            }
            3 => {
                let Some(target) = world.body(other) else {
                    return 0;
                };
                reference.to_local(target.moving_frame())
            }
            _ => return 0,
        };
        write_frame(result, true)
    })
}

/// The local reference pose has seven fields. The world frame includes motion.
#[no_mangle]
pub extern "C" fn body_reference(id: usize, kind: u32) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        match kind {
            0 => write_frame(body.reference_to_com.into(), false),
            1 => world
                .reference_moving_frame(id)
                .map_or(0, |frame| write_frame(frame, true)),
            2 => write_frame(body.reference_to_com.inverse().into(), false),
            _ => 0,
        }
    })
}

#[no_mangle]
pub extern "C" fn set_body_reference(
    id: usize,
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> bool {
    // Body validates and normalizes the input pose before changing either frame.
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        match kind {
            0 => body.set_reference_to_com(frame),
            1 => body.set_com_to_reference(frame),
            2 => body.set_reference_to_world(frame),
            _ => return false,
        }
        .is_ok()
    })
}

/// The frame setters of ChBodyFrame and ChBodyAuxRef on body `id`, with the numbers that `mesh_values` holds:
/// kind 0 `operator=(ChFrameMoving)` (position, quaternion wxyz, velocity, angular velocity, acceleration, angular
/// acceleration: 19), 1 `operator=(ChFrame)` (position, quaternion: 7), 2 `SetCoordsys` (7), 3 `SetRot(ChMatrix33)`
/// (nine entries row by row), 4 `SetRotDt` (quaternion derivative: 4), 5 `SetAngVelLocal` (3), 6 `SetCoordsysDt`
/// (velocity, quaternion derivative: 7), 7 `SetRotDt2` (4), 8 `SetAngAccLocal` (3) and 9 `SetCoordsysDt2` (7).
/// Returns false and leaves the body unchanged for an unknown body or kind, a bad count or a rejected value.
#[no_mangle]
pub extern "C" fn set_body_motion(id: usize, kind: u32) -> bool {
    const COUNTS: [usize; 10] = [19, 7, 7, 9, 4, 3, 7, 4, 3, 7];
    let Some(values) = DATA
        .with_borrow(|data| (COUNTS.get(kind as usize) == Some(&data.len())).then(|| data.clone()))
    else {
        return false;
    };
    let v = |i: usize| Vec3::new(values[i], values[i + 1], values[i + 2]);
    let q = |i: usize| Quat::new(values[i], values[i + 1], values[i + 2], values[i + 3]);
    // Only the kinds with at least seven numbers read a pose.
    let pose = || Frame {
        position: v(0),
        rotation: q(3),
    };
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        match kind {
            0 => body.set_moving_frame(MovingFrame {
                frame: pose(),
                velocity: v(7),
                angular_velocity: v(10),
                acceleration: v(13),
                angular_acceleration: v(16),
            }),
            1 => body.assign_frame(pose()),
            2 => body.set_coordsys(pose()),
            3 => body.set_rotation_matrix(crate::mbd_matrix::Matrix(
                [0, 3, 6].map(|r| [values[r], values[r + 1], values[r + 2]]),
            )),
            4 => body.set_rot_dt(q(0)),
            5 => body.set_angular_velocity_local(v(0)),
            6 => body.set_coordsys_dt(v(0), q(3)),
            7 => body.set_rot_dt2(q(0)),
            8 => body.set_angular_acceleration_local(v(0)),
            _ => body.set_coordsys_dt2(v(0), q(3)),
        }
        .is_ok()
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

fn insert_drive(world: &mut System, drive: Option<Drive>) -> i32 {
    let Some(drive) = drive else { return -1 };
    let id = world.joints.len();
    world.joints.push(Joint::Drive(drive));
    id as i32
}

#[no_mangle]
pub extern "C" fn rack_pinion_add(
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
    radius: f64,
    pressure: f64,
    helix: f64,
) -> i32 {
    WORLD.with_borrow_mut(|world| {
        let drive = Drive::rack_pinion(
            a,
            b,
            Vec3::new(x, y, z),
            Vec3::new(u, v, w),
            radius,
            world.bodies(),
        )
        .and_then(|drive| drive.with_rack_angles(pressure, helix));
        insert_drive(world, drive)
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
    WORLD.with_borrow_mut(|world| {
        let first = Vec3::new(x, y, z);
        let second = Vec3::new(u, v, w);
        let bodies = world.bodies();
        let cap = (limit != f64::INFINITY).then_some(limit);
        let drive = match kind {
            0 => Drive::rotation(a, b, first, target, cap, bodies),
            1 => Drive::linear(a, b, first, second, target, cap, bodies),
            2 => Drive::gear(a, b, first, second, target, bodies),
            3 => Drive::rack_pinion(a, b, first, second, target, bodies),
            4 => Drive::linear_tracked(a, b, first, second, target, limit, bodies),
            _ => None,
        };
        insert_drive(world, drive)
    })
}

#[no_mangle]
pub extern "C" fn linear_motor_target(id: usize) -> f64 {
    WORLD.with_borrow(|world| match world.joints.get(id) {
        Some(Joint::Drive(drive)) => drive.linear_target().unwrap_or(f64::NAN),
        _ => f64::NAN,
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
pub extern "C" fn set_motor_work_enabled(id: usize, enabled: u32) -> bool {
    enabled <= 1 && WORLD.with_borrow_mut(|world| world.set_motor_work_enabled(id, enabled == 1))
}

#[no_mangle]
pub extern "C" fn motor_work(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        world
            .motor_work(id)
            .map_or(0, |m| write_solver_values(m.values()))
    })
}

#[no_mangle]
pub extern "C" fn set_max_penetration_recovery_speed(enable: u32, speed: f64) -> bool {
    enable <= 1
        && WORLD.with_borrow_mut(|world| {
            world.set_max_penetration_recovery_speed((enable == 1).then_some(speed))
        })
}

#[no_mangle]
pub extern "C" fn max_penetration_recovery_speed() -> f64 {
    WORLD.with_borrow(|world| world.max_penetration_recovery_speed().unwrap_or(-1.))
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

/// `System::set_spring_damper`: the linear penalty contact law, without NSC or SMC contacts.
#[no_mangle]
pub extern "C" fn set_spring_damper() {
    WORLD.with_borrow_mut(System::set_spring_damper);
}

#[no_mangle]
pub extern "C" fn set_hertz(enabled: u32) -> bool {
    enabled <= 1 && WORLD.with_borrow_mut(|system| system.set_hertz(enabled == 1))
}

#[no_mangle]
pub extern "C" fn hertz() -> bool {
    WORLD.with_borrow(System::hertz)
}

#[no_mangle]
pub extern "C" fn set_hertz_material(id: usize, young: f64, poisson: f64) -> bool {
    let material = HertzMaterial { young, poisson };
    if !material.valid() {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.hertz_material = material;
        true
    })
}

#[no_mangle]
pub extern "C" fn hertz_material(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        let m = body.hertz_material;
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([m.young, m.poisson]);
            out.len()
        })
    })
}

/// Model 0 disables SMC. A radius of zero uses each contact's geometric radius.
#[no_mangle]
pub extern "C" fn set_smc(
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
) -> bool {
    let Ok(settings) = decode_smc(
        model,
        use_material_properties,
        one_step,
        adhesion,
        slip_threshold,
        impact_velocity,
        effective_radius,
    ) else {
        return false;
    };
    WORLD.with_borrow_mut(|system| system.set_smc(settings))
}

/// Model zero disables SMC for rigid bodies. Shell self-contact requires an active model.
pub(super) fn decode_smc(
    model: u32,
    use_material_properties: u32,
    one_step: u32,
    adhesion: u32,
    slip_threshold: f64,
    impact_velocity: f64,
    effective_radius: f64,
) -> Result<Option<Smc>, ()> {
    if use_material_properties > 1 || one_step > 1 {
        return Err(());
    }
    let adhesion = match adhesion {
        0 => SmcAdhesion::Constant,
        1 => SmcAdhesion::Dmt,
        2 => SmcAdhesion::Perko,
        _ => return Err(()),
    };
    let model = match model {
        0 => return Ok(None),
        1 => SmcModel::Hooke,
        2 => SmcModel::Hertz,
        3 => SmcModel::PlainCoulomb,
        4 => SmcModel::Flores,
        _ => return Err(()),
    };
    let settings = Smc {
        model,
        use_material_properties: use_material_properties == 1,
        one_step: one_step == 1,
        adhesion,
        slip_threshold,
        impact_velocity,
        effective_radius: (effective_radius != 0.).then_some(effective_radius),
    };
    Ok(Some(settings))
}

/// `ChSystem::GetContactMethod`: 0 for NSC, 1 for SMC, 2 for the linear penalty law, which is neither.
#[no_mangle]
pub extern "C" fn system_contact_method() -> u32 {
    use crate::physics::contact_material::ContactMethod;
    WORLD.with_borrow(|world| match world.contact_method() {
        Some(ContactMethod::Nsc) => 0,
        Some(ContactMethod::Smc) => 1,
        None => 2,
    })
}

/// `ChSystemSMC::SetContactForceTorqueAlgorithm`: 0 restores the default force, 1 installs
/// ChContactForcePhysicalSMC with the Hooke law and 2 with the Hertz law. Rejected while SMC is disabled.
#[no_mangle]
pub extern "C" fn set_smc_force_law(law: u32) -> bool {
    let law = match law {
        0 => None,
        1 => Some(PhysicalSmcLaw::Hooke),
        2 => Some(PhysicalSmcLaw::Hertz),
        _ => return false,
    };
    WORLD.with_borrow_mut(|world| world.set_smc_force_law(law))
}

/// The code of set_smc_force_law in effect.
#[no_mangle]
pub extern "C" fn smc_force_law() -> u32 {
    WORLD.with_borrow(|world| match world.smc_force_law() {
        None => 0,
        Some(PhysicalSmcLaw::Hooke) => 1,
        Some(PhysicalSmcLaw::Hertz) => 2,
    })
}

/// Return the seven set_smc arguments in order, or zero values when disabled.
#[no_mangle]
pub extern "C" fn smc() -> usize {
    WORLD.with_borrow(|world| write_smc(world.smc()))
}

pub(super) fn write_smc(settings: Option<Smc>) -> usize {
    let Some(s) = settings else { return 0 };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            match s.model {
                SmcModel::Hooke => 1.,
                SmcModel::Hertz => 2.,
                SmcModel::PlainCoulomb => 3.,
                SmcModel::Flores => 4.,
            },
            f64::from(s.use_material_properties),
            f64::from(s.one_step),
            match s.adhesion {
                SmcAdhesion::Constant => 0.,
                SmcAdhesion::Dmt => 1.,
                SmcAdhesion::Perko => 2.,
            },
            s.slip_threshold,
            s.impact_velocity,
            s.effective_radius.unwrap_or(0.),
        ]);
        out.len()
    })
}

#[no_mangle]
pub extern "C" fn set_smc_material(
    id: usize,
    kn: f64,
    kt: f64,
    gn: f64,
    gt: f64,
    adhesion: f64,
    adhesion_dmt: f64,
) -> bool {
    let material = SmcMaterial {
        kn,
        kt,
        gn,
        gt,
        adhesion,
        adhesion_dmt,
    };
    if !material.valid() {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.smc_material = material;
        true
    })
}

#[no_mangle]
pub extern "C" fn smc_material(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        let m = body.smc_material;
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([m.kn, m.kt, m.gn, m.gt, m.adhesion, m.adhesion_dmt]);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn set_contact_resistance(id: usize, rolling: f64, spinning: f64) -> bool {
    let resistance = ContactResistance { rolling, spinning };
    if !resistance.valid() {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.resistance = resistance;
        true
    })
}

#[no_mangle]
pub extern "C" fn contact_resistance(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        let r = body.resistance;
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([r.rolling, r.spinning]);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn set_contact_compliance(
    id: usize,
    normal: f64,
    tangential: f64,
    rolling: f64,
    spinning: f64,
    damping: f64,
) -> bool {
    let compliance = ContactCompliance {
        normal,
        tangential,
        rolling,
        spinning,
        damping,
    };
    if !compliance.valid() {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.compliance = compliance;
        true
    })
}

#[no_mangle]
pub extern "C" fn contact_compliance(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        let c = body.compliance;
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([c.normal, c.tangential, c.rolling, c.spinning, c.damping]);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn set_cohesion_impulse(id: usize, value: f64) -> bool {
    if !crate::physics::valid_nsc_coefficient(value) {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.cohesion_impulse = value;
        true
    })
}

#[no_mangle]
pub extern "C" fn cohesion_impulse(id: usize) -> f64 {
    WORLD.with_borrow(|world| {
        world
            .body(id)
            .map_or(f64::NAN, |body| body.cohesion_impulse)
    })
}

#[no_mangle]
pub extern "C" fn set_collision_envelope(id: usize, length: f64) -> bool {
    if !length.is_finite() || length < 0. {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.collision_envelope = length;
        true
    })
}

/// Sphere collider about the center of mass. Zero removes it. A body with another collider keeps its shape.
#[no_mangle]
pub extern "C" fn set_collision_radius(id: usize, radius: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        let old = std::mem::replace(&mut body.radius, radius);
        let valid = body.validate().is_ok();
        if !valid {
            body.radius = old;
        }
        valid
    })
}

#[no_mangle]
pub extern "C" fn collision_envelope(id: usize) -> f64 {
    WORLD.with_borrow(|world| {
        world
            .body(id)
            .map_or(f64::NAN, |body| body.collision_envelope)
    })
}

#[no_mangle]
pub extern "C" fn set_mesh_box_margin(id: usize, metres: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        if body.cuboid.is_none() || !body.valid_mesh_box_margin(metres) {
            return false;
        }
        body.mesh_box_margin = metres;
        true
    })
}

#[no_mangle]
pub extern "C" fn mesh_box_margin(id: usize) -> f64 {
    WORLD.with_borrow(|world| {
        world
            .body(id)
            .filter(|body| body.cuboid.is_some())
            .map_or(f64::NAN, |body| body.mesh_box_margin)
    })
}

#[no_mangle]
pub extern "C" fn set_mesh_cylinder_margin(id: usize, metres: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        if body.cylinder.is_none() || !body.valid_mesh_cylinder_margin(metres) {
            return false;
        }
        body.mesh_cylinder_margin = metres;
        true
    })
}

#[no_mangle]
pub extern "C" fn mesh_cylinder_margin(id: usize) -> f64 {
    WORLD.with_borrow(|world| {
        world
            .body(id)
            .filter(|body| body.cylinder.is_some())
            .map_or(f64::NAN, |body| body.mesh_cylinder_margin)
    })
}

// Each unset coefficient inherits the current global setting, including
// after switching between the smooth and non-smooth contact laws.
#[no_mangle]
pub extern "C" fn body_material(
    id: usize,
    fields: u32,
    friction: f64,
    restitution: f64,
    stiffness: f64,
    damping: f64,
) -> bool {
    let material = crate::physics::Material {
        friction: (fields & 1 != 0).then_some(friction),
        restitution: (fields & 2 != 0).then_some(restitution),
        stiffness: (fields & 4 != 0).then_some(stiffness),
        damping: (fields & 8 != 0).then_some(damping),
    };
    if fields > 15 || !material.valid() {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.material = material;
        true
    })
}

// The coefficients that body_material sets, NaN for one that follows the global
// setting; 0 for a body that does not exist.
#[no_mangle]
pub extern "C" fn body_material_state(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        let m = body.material;
        let values = [m.friction, m.restitution, m.stiffness, m.damping];
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(values.map(|v| v.unwrap_or(f64::NAN)));
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn collision_filter(id: usize, family: u32, mask: u32) -> bool {
    if family >= 16 || mask > u16::MAX as u32 {
        return false;
    }
    WORLD.with_borrow_mut(|world| world.set_collision_filter(id, family as u8, mask as u16))
}

/// ChBody::EnableCollision.
#[no_mangle]
pub extern "C" fn set_collision_enabled(id: usize, enabled: bool) -> bool {
    WORLD.with_borrow_mut(|world| world.set_collision_enabled(id, enabled))
}

/// ChBody::IsCollisionEnabled: 0 or 1, -1 for an unknown body.
#[no_mangle]
pub extern "C" fn collision_enabled(id: usize) -> i32 {
    WORLD.with_borrow(|world| world.body(id).map_or(-1, |body| i32::from(body.collide)))
}

#[no_mangle]
pub extern "C" fn surface_settings(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        let m = body.material;
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([f64::from(body.family), f64::from(body.mask)]);
            for value in [m.friction, m.restitution, m.stiffness, m.damping] {
                out.push(value.unwrap_or(-1.));
            }
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn add_accumulator(id: usize) -> i32 {
    WORLD.with_borrow_mut(|world| {
        world
            .body_mut(id)
            .and_then(|b| b.add_accumulator())
            .map_or(-1, |slot| slot as i32)
    })
}

#[no_mangle]
pub extern "C" fn accumulator_count(id: usize) -> i32 {
    WORLD.with_borrow(|world| world.body(id).map_or(-1, |b| b.accumulator_count() as i32))
}

#[no_mangle]
pub extern "C" fn empty_accumulator(id: usize, slot: usize) -> bool {
    WORLD.with_borrow_mut(|world| {
        world
            .body_mut(id)
            .is_some_and(|b| b.empty_accumulator(slot))
    })
}

#[no_mangle]
pub extern "C" fn accumulate_force(
    id: usize,
    slot: usize,
    fx: f64,
    fy: f64,
    fz: f64,
    px: f64,
    py: f64,
    pz: f64,
    local: u32,
) -> bool {
    if local > 1 {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        world.body_mut(id).is_some_and(|b| {
            b.accumulate_force(
                slot,
                Vec3::new(fx, fy, fz),
                Vec3::new(px, py, pz),
                local != 0,
            )
        })
    })
}

#[no_mangle]
pub extern "C" fn accumulate_frame_force(
    id: usize,
    slot: usize,
    fx: f64,
    fy: f64,
    fz: f64,
    px: f64,
    py: f64,
    pz: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        world.body_mut(id).is_some_and(|body| {
            body.accumulate_frame_force(slot, Vec3::new(fx, fy, fz), Vec3::new(px, py, pz))
        })
    })
}

#[no_mangle]
pub extern "C" fn accumulate_torque(
    id: usize,
    slot: usize,
    x: f64,
    y: f64,
    z: f64,
    local: u32,
) -> bool {
    if local > 1 {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        world
            .body_mut(id)
            .is_some_and(|b| b.accumulate_torque(slot, Vec3::new(x, y, z), local != 0))
    })
}

fn write_force_torque(force: Vec3, torque: Vec3) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        for v in [force, torque] {
            out.extend([v.x, v.y, v.z]);
        }
        out.len()
    })
}

/// Persistent force in world axes and torque in body axes.
#[no_mangle]
pub extern "C" fn accumulator(id: usize, slot: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(load) = world.body(id).and_then(|b| b.accumulator(slot)) else {
            return 0;
        };
        write_force_torque(load.force, load.torque)
    })
}

/// Applied force in world axes and applied torque in body axes.
#[no_mangle]
pub extern "C" fn body_applied_load(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(load) = world.applied_load(id) else {
            return 0;
        };
        write_force_torque(load.force, load.torque)
    })
}

/// Net contact force and torque about the body center, both in world space.
#[no_mangle]
pub extern "C" fn body_contact_load(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(load) = world.contact_load(id) else {
            return 0;
        };
        write_force_torque(load.force, load.torque)
    })
}

#[no_mangle]
pub extern "C" fn body_contact_wrench(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(w) = world.contact_wrench(id) else {
            return 0;
        };
        let (f, t, c) = (w.force, w.torque, w.couple);
        write_solver_values([f.x, f.y, f.z, t.x, t.y, t.z, c.x, c.y, c.z])
    })
}

/// 0: fresh, 1: update the independent reporting tree, 2: last report,
/// 3: clear the report and its tree. Output is adjacent body ID pairs.
#[no_mangle]
pub extern "C" fn collision_proximities(mode: u32) -> i32 {
    WORLD.with_borrow_mut(|world| {
        let fresh;
        let pairs = match mode {
            0 => {
                let Ok(found) = world.collision_proximities() else {
                    return -1;
                };
                fresh = found;
                &fresh[..]
            }
            1 => match world.update_proximities() {
                Ok(pairs) => pairs,
                Err(_) => return -1,
            },
            2 => world.proximities(),
            3 => {
                world.clear_proximities();
                return 0;
            }
            _ => return -1,
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(pairs.iter().flat_map(|&(a, b)| [a as f64, b as f64]));
            out.len() as i32
        })
    })
}

/// Use -1 for all rigid shapes. Return -1 on invalid input, 0 for a miss
/// or 8 output values (body, fraction, point XYZ, normal XYZ).
#[no_mangle]
pub extern "C" fn ray_hit(
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    body: i32,
    group: u32,
    mask: u32,
) -> i32 {
    let (Ok(group), Ok(mask)) = (u16::try_from(group), u16::try_from(mask)) else {
        return -1;
    };
    if body < -1 {
        return -1;
    }
    let filter = crate::physics::RayFilter {
        body: usize::try_from(body).ok(),
        group,
        mask,
    };
    WORLD.with_borrow(|world| {
        match world.ray_hit(Vec3::new(ax, ay, az), Vec3::new(bx, by, bz), filter) {
            Ok(Some(hit)) => {
                let (p, n) = (hit.point, hit.normal);
                write_solver_values([hit.body as f64, hit.fraction, p.x, p.y, p.z, n.x, n.y, n.z])
                    as i32
            }
            Ok(None) => 0,
            Err(_) => -1,
        }
    })
}

/// Last contact load about a specified point in world coordinates.
#[no_mangle]
pub extern "C" fn body_contact_load_at(id: usize, x: f64, y: f64, z: f64) -> usize {
    WORLD.with_borrow(|world| {
        let Some(load) = world.contact_load_at(id, Vec3::new(x, y, z)) else {
            return 0;
        };
        write_force_torque(load.force, load.torque)
    })
}

fn write_solver_values<const N: usize>(values: [f64; N]) -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(values);
        out.len()
    })
}

fn write_sweep_settings<const SEQUENTIAL: bool>(
    settings: crate::solver::ProjectedSweep<SEQUENTIAL>,
) -> usize {
    write_solver_values([
        settings.max_iterations as f64,
        settings.omega,
        settings.sharpness,
        settings.tolerance,
    ])
}

/// Return the persistent settings even when another solver is active.
#[no_mangle]
pub extern "C" fn jacobi_settings() -> usize {
    write_sweep_settings(WORLD.with_borrow(|world| world.jacobi_settings()))
}

#[no_mangle]
pub extern "C" fn chrono_psor_settings() -> usize {
    write_sweep_settings(WORLD.with_borrow(|world| world.chrono_psor_settings()))
}

#[no_mangle]
pub extern "C" fn apgd_settings() -> usize {
    let settings = WORLD.with_borrow(|world| world.apgd_settings());
    write_solver_values([settings.max_iterations as f64, settings.tolerance])
}

/// APGD diagnostics from the last successful step, or zero fields.
#[no_mangle]
pub extern "C" fn apgd_solve_stats() -> usize {
    WORLD.with_borrow(|world| {
        let Some(stats) = world.apgd_solve_stats() else {
            return 0;
        };
        write_solver_values([
            stats.iterations as f64,
            stats.residual,
            f64::from(stats.converged),
        ])
    })
}

fn write_sweep_stats(stats: Option<crate::physics::JacobiSolveStats>) -> usize {
    let Some(stats) = stats else {
        return 0;
    };
    write_solver_values([
        stats.iterations as f64,
        stats.max_violation,
        stats.max_delta,
    ])
}

/// Projected Jacobi diagnostics from the last successful step, or zero fields.
#[no_mangle]
pub extern "C" fn jacobi_solve_stats() -> usize {
    write_sweep_stats(WORLD.with_borrow(|world| world.jacobi_solve_stats()))
}

#[no_mangle]
pub extern "C" fn chrono_psor_solve_stats() -> usize {
    write_sweep_stats(WORLD.with_borrow(|world| world.chrono_psor_solve_stats()))
}

#[no_mangle]
pub extern "C" fn set_bb_contact_settings(max_iterations: usize, record: u32) -> bool {
    record <= 1
        && WORLD.with_borrow_mut(|w| {
            w.set_bb_contact_settings(crate::physics::BbContactSettings {
                max_iterations,
                record_violation: record == 1,
            })
        })
}

#[no_mangle]
pub extern "C" fn bb_contact_settings() -> usize {
    let settings = WORLD.with_borrow(|w| w.bb_contact_settings());
    write_solver_values([
        settings.max_iterations as f64,
        f64::from(settings.record_violation),
    ])
}

/// Best sweep index, followed by residuals then trial impulse changes.
#[no_mangle]
pub extern "C" fn contact_solve_trace() -> usize {
    WORLD.with_borrow(|w| {
        let Some(trace) = w.contact_solve_trace() else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.push(trace.best_iteration as f64);
            out.extend_from_slice(&trace.relative_residuals);
            out.extend_from_slice(&trace.delta_lambda);
            out.len()
        })
    })
}

/// Return the iteration count, relative residual and convergence flag, or zero fields.
#[no_mangle]
pub extern "C" fn contact_solve_stats() -> usize {
    WORLD.with_borrow(|world| {
        let Some(stats) = world.contact_solve_stats() else {
            return 0;
        };
        write_solver_values([
            stats.iterations as f64,
            stats.relative_residual,
            f64::from(stats.converged),
        ])
    })
}

fn contact_data<T>(rows: &[T], width: usize, write: impl Fn(&mut Vec<f64>, &T)) -> i32 {
    DATA.with_borrow_mut(|out| {
        out.clear();
        let Some(len) = rows
            .len()
            .checked_mul(width)
            .filter(|n| *n <= i32::MAX as usize)
        else {
            return -1;
        };
        if out.try_reserve(len).is_err() {
            return -1;
        }
        for row in rows {
            write(out, row);
        }
        len as i32
    })
}

fn hit_record(hit: &crate::physics::Hit) -> [f64; 13] {
    let c = hit.contact;
    [
        hit.a as f64,
        hit.b as f64,
        c.depth,
        c.effective_radius,
        c.normal.x,
        c.normal.y,
        c.normal.z,
        c.point_a.x,
        c.point_a.y,
        c.point_a.z,
        c.point_b.x,
        c.point_b.y,
        c.point_b.z,
    ]
}

pub(super) fn write_hit(out: &mut Vec<f64>, hit: &crate::physics::Hit) {
    out.extend(hit_record(hit));
}

type SelectionResult = Result<(), crate::physics::Error>;

/// The contacts that JavaScript keeps, from `data` with one 13-scalar record for each of `count` contacts, the mask vector
/// and, with registered callbacks, 11 replacement scalars for each. None for another content.
pub(super) fn selection(
    data: Vec<f64>,
    count: usize,
) -> Option<impl FnOnce(&mut Vec<crate::physics::Hit>, &mut Vec<u64>) -> SelectionResult> {
    let editing = count.checked_mul(25) == Some(data.len());
    if !editing && count.checked_mul(14) != Some(data.len()) {
        return None;
    }
    if !data[count * 13..count * 14]
        .iter()
        .all(|&m| m == 0. || m == 1.)
    {
        return None;
    }
    Some(
        move |hits: &mut Vec<crate::physics::Hit>, children: &mut Vec<u64>| {
            let (points, rest) = data.split_at(count * 13);
            let (mask, edits) = rest.split_at(count);
            // The full geometry must be that of the callbacks.
            if hits.len() != count
                || !hits
                    .iter()
                    .zip(points.as_chunks::<13>().0)
                    .all(|(hit, point)| hit_record(hit) == *point)
            {
                return Err(crate::physics::Error::InvalidStep);
            }
            if editing {
                for ((hit, keep), row) in hits.iter_mut().zip(mask).zip(edits.as_chunks::<11>().0) {
                    if *keep == 0. {
                        continue;
                    }
                    let vec = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
                    if !hit.set_edited_contact(crate::geometry::Contact {
                        depth: row[0],
                        effective_radius: row[1],
                        normal: vec(2),
                        point_a: vec(5),
                        point_b: vec(8),
                    }) {
                        return Err(crate::physics::Error::InvalidBody);
                    }
                }
            }
            let mut decisions = mask.iter();
            crate::physics::retain_hits(hits, children, |_| decisions.next() == Some(&1.));
            Ok(())
        },
    )
}

/// A step with the [selection] of DATA for the contacts at `time`.
#[no_mangle]
pub extern "C" fn step_filtered(dt: f64, time: f64, count: usize) -> bool {
    WORLD.with_borrow_mut(|world| {
        world.step_failure = None;
        let Some(select) = selection(DATA.with_borrow(Vec::clone), count) else {
            return false;
        };
        world.time() == time
            && world
                .with_step_hooks(|world| {
                    world.step_selected(
                        dt,
                        |_| {},
                        None,
                        |hits, _, children| select(hits, children),
                    )
                })
                .is_ok()
    })
}

/// Current collision visualization lines as triples of XYZ, XYZ, RGB.
#[no_mangle]
pub extern "C" fn collision_lines(flags: u32, normal_scale: f64) -> i32 {
    let Ok(mode) = u8::try_from(flags) else {
        return -1;
    };
    WORLD.with_borrow_mut(|world| {
        let Ok(lines) = world.collision_lines(mode, normal_scale) else {
            return -1;
        };
        contact_data(&lines, 9, |out, line| {
            for v in [line.from, line.to, line.color] {
                out.extend([v.x, v.y, v.z]);
            }
        })
    })
}

/// Return the raw solver witnesses followed by dispatcher slot records
/// (body A, body B, count, then indices into the witness list).
#[no_mangle]
pub extern "C" fn contact_manifolds() -> i32 {
    WORLD.with_borrow_mut(|w| {
        let Ok((hits, slots)) = w.contact_manifolds() else {
            return -1;
        };
        DATA.with_borrow_mut(|out| {
            let len = 1 + 14 * hits.len() + 3 * slots.len();
            out.clear();
            if len > i32::MAX as usize || out.try_reserve(len).is_err() {
                return -1;
            }
            out.push(hits.len() as f64);
            for hit in hits {
                write_hit(out, hit);
            }
            for slot in slots {
                out.extend([slot.a as f64, slot.b as f64, slot.indices.len() as f64]);
                out.extend(slot.indices.iter().map(|&i| i as f64));
            }
            len as i32
        })
    })
}

/// Return 13 scalars per active witness, zero for no contact and -1 on error.
#[no_mangle]
pub extern "C" fn contact_geometry() -> i32 {
    WORLD.with_borrow_mut(|system| {
        system
            .contacts()
            .map_or(-1, |hits| contact_data(hits, 13, write_hit))
    })
}

/// The broadphase of `contact_geometry` alone. False on error.
#[no_mangle]
pub extern "C" fn contact_geometry_pairs() -> bool {
    WORLD.with_borrow_mut(|system| system.stage_contacts().is_ok())
}

/// The narrow phase after `contact_geometry_pairs`, with the result of
/// `contact_geometry`; -1 also when another query or a step came between, or a
/// body was added or removed.
#[no_mangle]
pub extern "C" fn contact_geometry_staged() -> i32 {
    WORLD.with_borrow_mut(|system| {
        system
            .staged_contacts()
            .map_or(-1, |hits| contact_data(hits, 13, write_hit))
    })
}

/// `ChCollisionSystemBullet::SetContactBreakingThreshold`, m. False, with
/// nothing changed, for an invalid value.
#[no_mangle]
pub extern "C" fn set_contact_breaking_threshold(threshold: f64) -> bool {
    WORLD.with_borrow_mut(|w| w.set_contact_breaking_threshold(threshold).is_ok())
}

/// The contact breaking threshold in effect, m.
#[no_mangle]
pub extern "C" fn contact_breaking_threshold() -> f64 {
    WORLD.with_borrow(|w| w.contact_breaking_threshold())
}

/// Select the scalar Bullet interior-face query before creating contact manifolds.
#[no_mangle]
pub extern "C" fn set_box_cylinder_faces(enabled: bool) -> bool {
    WORLD.with_borrow_mut(|w| w.set_box_cylinder_faces(enabled))
}

/// Whether this world uses the optional query.
#[no_mangle]
pub extern "C" fn box_cylinder_faces() -> bool {
    WORLD.with_borrow(|w| w.box_cylinder_faces())
}

/// Last accepted step's geometry plus world force and direct couple on B.
#[no_mangle]
pub extern "C" fn contact_reports() -> i32 {
    WORLD.with_borrow(|system| {
        contact_data(system.contact_reports(), 19, |out, row| {
            write_hit(out, &row.hit);
            for v in [row.force, row.torque] {
                out.extend([v.x, v.y, v.z]);
            }
        })
    })
}

#[no_mangle]
pub extern "C" fn set_contact_work_enabled(enabled: u32) -> bool {
    if enabled > 1 {
        return false;
    }
    WORLD.with_borrow_mut(|world| world.set_contact_work_enabled(enabled == 1));
    true
}

#[no_mangle]
pub extern "C" fn contact_work_enabled() -> bool {
    WORLD.with_borrow(|world| world.contact_work_enabled())
}

#[no_mangle]
pub extern "C" fn body_contact_work(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(m) = world.contact_work(id) else {
            return 0;
        };
        write_solver_values([
            m.power,
            m.force_power,
            m.couple_power,
            m.work,
            m.force_work,
            m.couple_work,
        ])
    })
}

#[no_mangle]
pub extern "C" fn contact_powers() -> i32 {
    WORLD.with_borrow(|world| {
        contact_data(world.contact_powers(), 6, |out, row| {
            out.extend([
                row.power_a,
                row.power_b,
                row.normal,
                row.sliding,
                row.rolling,
                row.spinning,
            ]);
        })
    })
}

/// `ChSystem::SetSleepingAllowed` with a flag of 0 or 1.
#[no_mangle]
pub extern "C" fn set_sleeping_allowed(flag: u32) -> bool {
    if flag > 1 {
        return false;
    }
    WORLD.with_borrow_mut(|world| world.set_sleeping_allowed(flag != 0));
    true
}

/// `ChSystem::IsSleepingAllowed`: 1 or 0.
#[no_mangle]
pub extern "C" fn sleeping_allowed() -> u32 {
    WORLD.with_borrow(|world| u32::from(world.sleeping_allowed()))
}

/// `ChBody::SetSleeping` of body `id` with a flag of 0 or 1.
#[no_mangle]
pub extern "C" fn body_set_asleep(id: usize, flag: u32) -> bool {
    flag <= 1
        && WORLD.with_borrow_mut(|world| {
            world
                .body_mut(id)
                .map(|b| b.sleep.asleep = flag != 0)
                .is_some()
        })
}

/// `ChBody::IsSleeping` of body `id`: 1 or 0, or -1 for a missing body.
#[no_mangle]
pub extern "C" fn body_asleep(id: usize) -> i32 {
    WORLD.with_borrow(|world| world.body(id).map_or(-1, |b| i32::from(b.sleep.asleep)))
}

/// `ChBody::IsSleepingAllowed`, GetSleepTime, GetSleepMinLinVel and GetSleepMinAngVel of body `id`: 4 values (the flag as 0
/// or 1, then s, m/s and 1/s as stored in single precision). 0 for an unknown or removed body.
#[no_mangle]
pub extern "C" fn body_sleep_limits(id: usize) -> usize {
    let Some(sleep) = WORLD.with_borrow(|world| world.body(id).map(|b| b.sleep)) else {
        return 0;
    };
    super::geometry::DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(u8::from(sleep.allowed)),
            f64::from(sleep.time),
            f64::from(sleep.min_speed),
            f64::from(sleep.min_angular_speed),
        ]);
        data.len()
    })
}

/// `ChBody::SetSleepingAllowed`, `SetSleepTime` (s), `SetSleepMinLinVel` (m/s) and `SetSleepMinAngVel` (1/s) of
/// body `id`. Each threshold must be finite and nonnegative as a float; a rejected call changes nothing.
#[no_mangle]
pub extern "C" fn body_set_sleep_limits(
    id: usize,
    allowed: u32,
    time: f64,
    min_speed: f64,
    min_angular_speed: f64,
) -> bool {
    let float = |x: f64| Some(x as f32).filter(|y| y.is_finite() && *y >= 0. && x.is_finite());
    let (Some(time), Some(min_speed), Some(min_angular_speed)) =
        (float(time), float(min_speed), float(min_angular_speed))
    else {
        return false;
    };
    allowed <= 1
        && WORLD.with_borrow_mut(|world| {
            world
                .body_mut(id)
                .map(|b| {
                    b.sleep.allowed = allowed != 0;
                    b.sleep.time = time;
                    b.sleep.min_speed = min_speed;
                    b.sleep.min_angular_speed = min_angular_speed;
                })
                .is_some()
        })
}
