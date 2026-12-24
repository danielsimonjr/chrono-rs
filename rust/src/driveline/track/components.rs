//! Prescribed articulation of the single-pin M113. Hardpoints and body poses
//! are in world axes. The tireless wheels and sprockets have zero spin relative
//! to the chassis. The assembled shoes retain their nominal chassis poses.
//! This evaluates the mass distribution and component loads, without solving
//! constraints or fitting a new chain path to the displaced wheels.
use super::SinglePinSpec;
use crate::{
    composite::{from_components, Component, MassProperties},
    math::{Frame, Quat, Vec3},
};

pub(super) const CHASSIS_COM: Vec3 = Vec3::new(-2.006, 0., 0.406);
pub(super) const CHASSIS_MASS: f64 = 7819.24;
pub(super) const CHASSIS_MOMENTS: Vec3 = Vec3::new(13983.08, 27287.61, 28805.57);
pub(super) const SHOE_MASS: f64 = 18.02;
pub(super) const SHOE_MOMENTS: Vec3 = Vec3::new(0.22, 0.04, 0.25);
pub(super) const GEAR_MASS: f64 = 27.68;
pub(super) const GEAR_MOMENTS: Vec3 = Vec3::new(0.646, 0.883, 0.646);

/// Five trailing arms ordered front to rear. Positive rotation is about
/// chassis +Y, in radians. Idler displacement is along chassis +X, in metres.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct M113Travel {
    pub angles: [f64; 5],
    pub speeds: [f64; 5],
    pub idler_position: f64,
    pub idler_speed: f64,
}

/// TSDA extension rate is positive when the endpoints separate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxialLoad {
    pub length: f64,
    pub velocity: f64,
    pub force: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M113Suspension {
    pub arm: Component,
    pub wheel: Component,
    pub arm_chassis: Vec3,
    pub arm_wheel: Vec3,
    pub shock_c: Vec3,
    pub shock_a: Vec3,
    pub angle: f64,
    pub speed: f64,
    pub spring_torque: f64,
    /// Only stations 0, 1 and 4 have the translational shock.
    pub shock: Option<AxialLoad>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M113Idler {
    pub carrier: Component,
    pub wheel: Component,
    /// Fixed point on the prismatic joint's chassis side.
    pub carrier_chassis: Vec3,
    pub tsda_chassis: Vec3,
    pub tsda_carrier: Vec3,
    pub tensioner: AxialLoad,
}

#[derive(Clone, Debug, PartialEq)]
pub struct M113Side {
    pub sprocket: Component,
    pub idler: M113Idler,
    pub suspensions: [M113Suspension; 5],
    pub shoes: Vec<Component>,
    pub properties: MassProperties,
}

#[derive(Clone, Debug, PartialEq)]
pub struct M113Components {
    /// Centroidal body frame, distinct from the chassis reference.
    pub chassis: Component,
    pub driver: Frame,
    pub left: M113Side,
    pub right: M113Side,
    /// All 154 rigid components, including the chassis.
    pub properties: MassProperties,
}

fn solid(frame: Frame, mass: f64, d: Vec3) -> Component {
    Component {
        frame,
        mass,
        inertia: [[d.x, 0., 0.], [0., d.y, 0.], [0., 0., d.z]],
        is_void: false,
    }
}

fn idler(base: Frame, sign: f64, travel: M113Travel) -> Option<M113Idler> {
    let x = travel.idler_position;
    let separation = 0.5 - x;
    if !x.is_finite() || separation == 0. {
        return None;
    }
    let length = separation.abs();
    let velocity = -separation.signum() * travel.idler_speed;
    let force = 2e4 - 1e6 * (length - 0.75) - 1.4e4 * velocity;
    if !force.is_finite() {
        return None;
    }
    let point = |x, y| base.transform_point(Vec3::new(x, sign * y, 0.));
    Some(M113Idler {
        carrier: solid(
            Frame::new(point(x, -0.1), base.rotation),
            10.,
            Vec3::new(0.04, 0.04, 0.04),
        ),
        wheel: solid(
            Frame::new(point(x, 0.), base.rotation),
            25.76,
            Vec3::new(0.618, 1.12, 0.618),
        ),
        carrier_chassis: point(0., -0.2),
        tsda_chassis: point(0.5, -0.2),
        tsda_carrier: point(x, -0.2),
        tensioner: AxialLoad {
            length,
            velocity,
            force,
        },
    })
}

fn station(base: Frame, sign: f64, i: usize, angle: f64, speed: f64) -> Option<M113Suspension> {
    // ChLinkRSDA starts with the arm at its nominal angle. A single
    // prescribed pose contains no turn count.
    if angle.abs() >= std::f64::consts::PI {
        return None;
    }
    let spring_torque = -1e4 - 2.5e4 * angle - 500. * speed;
    if !spring_torque.is_finite() {
        return None;
    }
    let y = -0.12 * sign;
    let pivot = Vec3::new(0.288, y, 0.134);
    let wheel_mount = Vec3::new(0., y, 0.);
    let arm = Vec3::new(0.144, y, 0.067);
    let shock_c = Vec3::new(-0.3, y, 0.3);
    let shock_arm = Vec3::new(0.184, y, -0.106);
    // Initial arm axes as in ChTranslationalDamperSuspension::Construct.
    let u = (wheel_mount - pivot).normalized();
    let w = u.cross(Vec3::Y).normalized();
    let initial = Quat::from_axes(u, w.cross(u), w);
    let q = Quat::from_axis_angle(Vec3::Y, angle);
    let moved = |p| pivot + q.rotate(p - pivot);
    let world = |p| base.transform_point(moved(p));
    let shock = if matches!(i, 0 | 1 | 4) {
        let a = moved(shock_arm);
        let line = a - shock_c;
        let length = line.norm();
        let velocity = Vec3::Y.cross(a - pivot).dot(line) / length * speed;
        let force = -100. * velocity;
        if !force.is_finite() {
            return None;
        }
        Some(AxialLoad {
            length,
            velocity,
            force,
        })
    } else {
        None
    };
    Some(M113Suspension {
        arm: solid(
            Frame::new(world(arm), base.rotation * q * initial),
            75.26,
            Vec3::new(0.37, 0.77, 0.77),
        ),
        wheel: solid(
            Frame::new(world(Vec3::ZERO), base.rotation),
            35.56,
            Vec3::new(1.14, 2.16, 1.14),
        ),
        arm_chassis: base.transform_point(pivot),
        arm_wheel: world(wheel_mount),
        shock_c: base.transform_point(shock_c),
        shock_a: world(shock_arm),
        angle,
        speed,
        spring_torque,
        shock,
    })
}

fn side(
    reference: Frame,
    left: bool,
    travel: M113Travel,
    parts: &mut Vec<Component>,
) -> Option<M113Side> {
    let spec = SinglePinSpec::m113(left)?;
    let sign = if left { 1. } else { -1. };
    let base = |position| Frame::new(reference.transform_point(position), reference.rotation);
    let sprocket = solid(base(spec.sprocket), GEAR_MASS, GEAR_MOMENTS);
    let idler = idler(base(spec.idler), sign, travel)?;
    let start = parts.len();
    parts.extend([sprocket, idler.carrier, idler.wheel]);
    let mut suspensions = Vec::with_capacity(5);
    for (i, wheel) in spec.road_wheels.iter().enumerate() {
        let s = station(base(*wheel), sign, i, travel.angles[i], travel.speeds[i])?;
        parts.extend([s.arm, s.wheel]);
        suspensions.push(s);
    }
    let shoes: Vec<_> = spec
        .assemble()?
        .shoes
        .into_iter()
        .map(|pose| solid(reference * pose, SHOE_MASS, SHOE_MOMENTS))
        .collect();
    parts.extend_from_slice(&shoes);
    Some(M113Side {
        sprocket,
        idler,
        suspensions: suspensions.try_into().ok()?,
        shoes,
        properties: from_components(&parts[start..])?,
    })
}

/// M113_Vehicle_SinglePin in a world-space chassis reference pose.
/// Input rotations must be unit quaternions. Each arm angle is in
/// `(-π, π)`. Coincident idler tensioner endpoints are rejected.
pub fn m113_components(
    reference: Frame,
    left: M113Travel,
    right: M113Travel,
) -> Option<M113Components> {
    let q = reference.rotation;
    if !reference.position.is_finite() || !q.is_finite() || (q.norm() - 1.).abs() > 1e-9 {
        return None;
    }
    let reference = Frame::new(reference.position, q);
    let chassis = solid(
        reference * Frame::new(CHASSIS_COM, Quat::IDENTITY),
        CHASSIS_MASS,
        CHASSIS_MOMENTS,
    );
    let driver = reference * Frame::new(Vec3::new(0., 0.5, 1.2), Quat::IDENTITY);
    let mut parts = vec![chassis];
    let left = side(reference, true, left, &mut parts)?;
    let right = side(reference, false, right, &mut parts)?;
    Some(M113Components {
        chassis,
        driver,
        left,
        right,
        properties: from_components(&parts)?,
    })
}
