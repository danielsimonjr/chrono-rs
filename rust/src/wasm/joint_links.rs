//! ChLinkLock subclasses with imposed motion and the other joints that add
//! rows of their own (marker links). Each export validates its input and
//! leaves the world unchanged on failure. Laws use the motion-law encoding
//! of the motor exports: kind 0 constant, 1 ramp, 2 sine, then four values.

use super::{geometry::index, Joint, Vec3, WORLD};
use crate::{joints::LineSegment, shaft::MotorFunction};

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
