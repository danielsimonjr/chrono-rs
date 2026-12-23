//! A planar sample at the center of each ChDoubleTrackWheel band.
use super::{
    super::{
        super::{m113_components, M113Components, M113Side, M113Travel},
        surface, surface_force, Frame, SinglePinSpec, Smc, SHOE_MASS,
    },
    M113Track, ShoeLoad, Vec3,
};
use crate::geometry::{Cuboid, Sphere};

/// Prescribed M113 axle offsets. Angles in radians about +Y are ordered
/// front to rear. Idler displacement is in metres along chassis +X.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct M113WheelMounts {
    pub arm_angles: [f64; 5],
    pub idler_position: f64,
}

/// Freely rotating road wheel or idler. World coordinates, SI units.
/// Rotation and torque about +Y, force on the wheel from all top pads.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct M113Wheel {
    /// Initial wheel center in the chassis reference frame.
    pub mount: Vec3,
    pub mass: f64,
    pub inertia: f64,
    pub radius: f64,
    pub position: Vec3,
    pub velocity: Vec3,
    pub angle: f64,
    pub speed: f64,
    /// Number of penetrating wheel band samples in the incoming pose.
    pub contacts: usize,
    pub contact_force: Vec3,
    pub contact_torque: f64,
    /// Direct bearing reaction on the chassis in the advanced orientation.
    /// Zero with a moving carrier, which receives the bearing force instead.
    pub chassis_force: Vec3,
}

pub(super) type Wheels = [[M113Wheel; 6]; 2];

pub(super) fn parts(mounts: [M113WheelMounts; 2]) -> Option<M113Components> {
    if mounts
        .iter()
        .any(|m| !m.idler_position.is_finite() || m.idler_position.abs() >= 0.5)
    {
        return None;
    }
    let [left, right] = mounts.map(|m| M113Travel {
        angles: m.arm_angles,
        idler_position: m.idler_position,
        ..M113Travel::default()
    });
    m113_components(Frame::IDENTITY, left, right)
}

pub(super) fn assemble(parts: &M113Components) -> Option<Wheels> {
    let side = |parts: &M113Side, left: bool| {
        let spec = SinglePinSpec::m113(left)?;
        Some(std::array::from_fn(|i| {
            let (wheel, radius) = if i == 5 {
                (parts.idler.wheel, spec.idler_radius)
            } else {
                (parts.suspensions[i].wheel, spec.wheel_radius)
            };
            M113Wheel {
                mount: wheel.frame.position,
                position: wheel.frame.position,
                mass: wheel.mass,
                inertia: wheel.inertia[1][1],
                radius,
                ..M113Wheel::default()
            }
        }))
    };
    Some([side(&parts.left, true)?, side(&parts.right, false)?])
}

// Sum the external and wheel forces about each incoming shoe center.
// The two opposed bands generate equal planar forces. Their lateral
// moment arms cancel, so no roll or yaw is transmitted to either body.
pub(super) fn shoe_loads(
    wheels: &mut [M113Wheel; 6],
    track: &M113Track,
    external: Option<&[ShoeLoad]>,
    dt: f64,
) -> Option<Vec<ShoeLoad>> {
    if external.is_some_and(|loads| loads.len() != track.state.shoes.len()) {
        return None;
    }
    let mut loads = Vec::with_capacity(track.state.shoes.len());
    for (i, shoe) in track.state.shoes.iter().enumerate() {
        let load = external.map(|l| l[i]).unwrap_or_default();
        let point = shoe.frame.position;
        loads.push(ShoeLoad {
            point,
            force: load.force,
            moment: Vec3::Y * load.torque(point)?,
        });
    }
    let pad = Cuboid::new(Vec3::new(0.10, 0.18, 0.03))?;
    let mut material = surface(SHOE_MASS, 0.8);
    material.hertz_material.young = 1e7;
    for wheel in wheels {
        let mut rubber = surface(wheel.mass, 0.4);
        rubber.hertz_material.young = 1e7;
        let circle = Sphere::new(wheel.radius)?;
        wheel.contacts = 0;
        wheel.contact_force = Vec3::ZERO;
        wheel.contact_torque = 0.;
        for (load, shoe) in loads.iter_mut().zip(&track.state.shoes) {
            let frame = Frame::new(
                shoe.frame.transform_point(Vec3::Z * 0.015),
                shoe.frame.rotation,
            );
            // PRIMS box_sphere in each wheel's XZ cross-section. Both strips
            // lie inside the top pad's width. No edge contact with guide pins.
            for offset in [-0.058, 0.058] {
                let center = wheel.position + Vec3::Y * offset;
                let Some(c) = pad.contact_sphere(frame, center, circle, 0.) else {
                    continue;
                };
                let a = c.point_a - shoe.frame.position;
                let b = c.point_b - wheel.position;
                let va = shoe.velocity + Vec3::Y.cross(a) * shoe.speed;
                let vb = wheel.velocity + Vec3::Y.cross(b) * wheel.speed;
                let f = surface_force(Smc::default(), &material, &rubber, c, vb - va, dt)?;
                wheel.contacts += 1;
                wheel.contact_force += f;
                wheel.contact_torque += b.cross(f).y;
                load.force -= f;
                load.moment.y -= a.cross(f).y;
            }
        }
        wheel.speed += wheel.contact_torque * dt / wheel.inertia;
        wheel.angle += wheel.speed * dt;
    }
    Some(loads)
}
