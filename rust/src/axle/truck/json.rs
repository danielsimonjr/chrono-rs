//! SolidThreeLinkAxle and SolidBellcrankThreeLinkAxle parameters.
use crate::{
    axle::{mirror, positive, LeafElement, Spindle, Upright},
    math::Vec3,
    tsda::ForceLaw,
    vehicle_json::Object,
};

/// A rigid link's mass and diagonal inertia in its local frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TruckBody {
    pub mass: f64,
    pub inertia: Vec3,
}

/// A triangle guide or a longitudinal link. The COM lies midway
/// between the two joints.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TruckLink {
    pub body: TruckBody,
    pub chassis: Vec3,
    pub axle: Vec3,
}

/// The drag link is shared and uses both signed lateral coordinates.
/// Mirror the knuckle and both tie rod ends to obtain the right side.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TruckSteeringSpec {
    pub knuckle: TruckBody,
    pub knuckle_com: Vec3,
    /// Lower and upper kingpin hardpoints.
    pub kingpin: [Vec3; 2],
    pub knuckle_tierod: Vec3,
    pub bell_crank: TruckBody,
    pub bell_axle: Vec3,
    pub bell_tierod: Vec3,
    pub draglink: TruckBody,
    pub draglink_steering: Vec3,
    pub draglink_bell: Vec3,
    pub tierod: TruckBody,
}

/// Hardpoints use suspension-local coordinates in metres, left side first.
/// The triangular guide pivots about the line between the two chassis mounts.
#[derive(Clone, Debug, PartialEq)]
pub struct TruckSpec {
    pub spindle: Spindle,
    pub tube: Upright,
    pub triangle: TruckLink,
    pub link: TruckLink,
    pub spring: LeafElement,
    pub shock: LeafElement,
    pub axle_inertia: f64,
    /// Wheel alignment angles in radians.
    pub camber: f64,
    pub toe: f64,
    pub steering: Option<TruckSteeringSpec>,
}

impl TruckBody {
    fn read(part: &Object) -> Option<Self> {
        Some(Self {
            mass: part.number("Mass")?,
            inertia: part.vector("Inertia")?,
        })
    }

    fn valid(&self) -> bool {
        positive(&[self.mass, self.inertia.x, self.inertia.y, self.inertia.z])
    }
}

impl TruckLink {
    fn read(part: &Object) -> Option<Self> {
        if !part.only_keys(&["Mass", "Inertia", "Location Chassis", "Location Axle"]) {
            return None;
        }
        Some(Self {
            body: TruckBody::read(part)?,
            chassis: part.vector("Location Chassis")?,
            axle: part.vector("Location Axle")?,
        })
    }

    fn valid(&self) -> bool {
        let delta = self.chassis - self.axle;
        self.body.valid() && delta.norm().is_normal() && mirror(delta, 0.).norm().is_normal()
    }
}

impl TruckSteeringSpec {
    fn read(part: &Object) -> Option<Self> {
        let knuckle = part.object("Knuckle")?;
        let bell = part.object("Bellcrank")?;
        let drag = part.object("Draglink")?;
        let tierod = part.object("Tierod")?;
        if !knuckle.only_keys(&[
            "Mass",
            "Inertia",
            "COM",
            "Location Lower",
            "Location Upper",
            "Location Tierod",
        ]) || !bell.only_keys(&["Mass", "Inertia", "Location Axle", "Location Tierod"])
            || !drag.only_keys(&["Mass", "Inertia", "Location Steering", "Location Bellcrank"])
            || !tierod.only_keys(&["Mass", "Inertia"])
        {
            return None;
        }
        Some(Self {
            knuckle: TruckBody::read(knuckle)?,
            knuckle_com: knuckle.vector("COM")?,
            kingpin: [
                knuckle.vector("Location Lower")?,
                knuckle.vector("Location Upper")?,
            ],
            knuckle_tierod: knuckle.vector("Location Tierod")?,
            bell_crank: TruckBody::read(bell)?,
            bell_axle: bell.vector("Location Axle")?,
            bell_tierod: bell.vector("Location Tierod")?,
            draglink: TruckBody::read(drag)?,
            draglink_steering: drag.vector("Location Steering")?,
            draglink_bell: drag.vector("Location Bellcrank")?,
            tierod: TruckBody::read(tierod)?,
        })
    }

    fn valid(&self, spindle: Vec3) -> bool {
        let [low, high] = self.kingpin;
        let drag = self.draglink_steering - self.draglink_bell;
        self.knuckle.valid()
            && self.knuckle_com.is_finite()
            && self.bell_crank.valid()
            && self.tierod.valid()
            && self.draglink.valid()
            && positive(&[self.knuckle_tierod.y])
            && (low - high).norm().is_normal()
            && (low - spindle).cross(high - spindle).norm().is_normal()
            && (self.knuckle_tierod - self.bell_tierod).norm().is_normal()
            && (self.bell_tierod - self.bell_axle)
                .cross(Vec3::Z)
                .norm()
                .is_normal()
            && (self.draglink_bell - self.bell_axle)
                .cross(Vec3::Z)
                .norm()
                .is_normal()
            && drag.norm().is_normal()
            && drag.cross(Vec3::Z).norm().is_normal()
    }
}

fn element(part: &Object) -> Option<LeafElement> {
    Some(LeafElement {
        chassis: part.vector("Location Chassis")?,
        axle: part.vector("Location Axle")?,
        law: ForceLaw::from_object(part)?,
    })
}

impl TruckSpec {
    /// Read a rigid three-link truck axle with or without bell-crank steering.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        Self::read(part, None)
    }

    /// The MTV walking-beam parts contain singular [0, Iy, 0] spindle
    /// tensors. Only an explicit replacement for this case is accepted.
    pub(crate) fn from_object_with_spindle_inertia(part: &Object, inertia: Vec3) -> Option<Self> {
        Self::read(part, Some(inertia))
    }

    fn read(part: &Object, replacement: Option<Vec3>) -> Option<Self> {
        let steering = match part.part()? {
            ("Suspension", "SolidBellcrankThreeLinkAxle") => Some(TruckSteeringSpec::read(part)?),
            ("Suspension", "SolidThreeLinkAxle")
                if !["Knuckle", "Bellcrank", "Draglink", "Tierod"]
                    .iter()
                    .any(|key| part.contains(key)) =>
            {
                None
            }
            _ => return None,
        };
        let spindle = part.object("Spindle")?;
        let tube = part.object("Axle Tube")?;
        if spindle.contains("Bushing Data")
            || !tube.only_keys(&["Mass", "COM", "Inertia", "Radius"])
            || (part.contains("Vehicle-Frame Inertia") && part.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let spindle = if let Some(inertia) = replacement {
            let old = spindle.vector("Inertia")?;
            if steering.is_some()
                || !spindle.only_keys(&["Mass", "COM", "Inertia", "Radius", "Width"])
                || old.x != 0.
                || old.y <= 0.
                || old.z != 0.
            {
                return None;
            }
            Spindle {
                mass: spindle.number("Mass")?,
                com: spindle.vector("COM")?,
                inertia,
                radius: spindle.number("Radius")?,
                width: spindle.number("Width")?,
            }
        } else {
            Spindle::from_object(spindle)?
        };
        let spec = Self {
            spindle,
            tube: Upright::from_object(tube)?,
            triangle: TruckLink::read(part.object("Triangular Link")?)?,
            link: TruckLink::read(part.object("Longitudinal Link")?)?,
            spring: element(part.object("Spring")?)?,
            shock: element(part.object("Shock")?)?,
            axle_inertia: part.object("Axle")?.number("Inertia")?,
            camber: part.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            toe: part.number_or("Toe Angle (deg)", 0.)?.to_radians(),
            steering,
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        self.spindle.valid()
            && self.tube.valid()
            && self.triangle.valid()
            && self.link.valid()
            && positive(&[self.axle_inertia, self.triangle.chassis.y, self.link.axle.y])
            && self.camber.is_finite()
            && self.toe.is_finite()
            && self
                .steering
                .as_ref()
                .is_none_or(|s| s.valid(self.spindle.com))
            && [&self.spring, &self.shock]
                .iter()
                .all(|e| (e.chassis - e.axle).norm().is_normal() && e.law.valid())
    }
}
