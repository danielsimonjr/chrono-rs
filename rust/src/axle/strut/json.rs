//! MacPhersonStrut::Create parameters in the left suspension frame.
use crate::{
    axle::{positive, ControlArm, Spindle, Upright},
    math::Vec3,
    tsda::ForceLaw,
    vehicle_json::Object,
};

#[derive(Clone, Debug, PartialEq)]
pub struct StrutSpec {
    pub spindle: Spindle,
    pub upright: Upright,
    pub lower: ControlArm,
    pub strut: StrutBody,
    /// Massless tie rod, inboard point first.
    pub tierod: [Vec3; 2],
    pub spring: StrutElement,
    pub shock: StrutElement,
    pub axle_inertia: f64,
    /// Left-side wheel alignment in radians.
    pub camber: f64,
    pub toe: f64,
}

/// The strut body is centered between the two spring hardpoints.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StrutBody {
    pub mass: f64,
    pub inertia: Vec3,
    pub radius: f64,
}

/// Spring or damper between the chassis and the upright.
#[derive(Clone, Debug, PartialEq)]
pub struct StrutElement {
    pub chassis: Vec3,
    pub upright: Vec3,
    pub law: ForceLaw,
}

impl StrutElement {
    fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            chassis: part.vector("Location Chassis")?,
            upright: part.vector("Location Upright")?,
            law: ForceLaw::from_object(part)?,
        })
    }

    fn valid(&self) -> bool {
        (self.chassis - self.upright).norm().is_normal() && self.law.valid()
    }
}

impl StrutSpec {
    /// Read a Chrono MacPhersonStrut with rigid arm pivots and massless tie rods.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        if part.part()? != ("Suspension", "MacPhersonStrut")
            || (part.contains("Vehicle-Frame Inertia") && part.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let spindle = part.object("Spindle")?;
        let upright = part.object("Upright")?;
        let arm = part.object("Control Arm")?;
        let strut = part.object("Strut")?;
        let rod = part.object("Tierod")?;
        if [spindle, upright, arm, strut, rod]
            .iter()
            .any(|p| p.contains("Bushing Data"))
            || strut.contains("Products of Inertia")
            || strut.contains("Moments of Inertia")
            || !rod.only_keys(&["Location Chassis", "Location Upright"])
        {
            return None;
        }
        let spec = Self {
            spindle: Spindle::from_object(spindle)?,
            upright: Upright::from_object(upright)?,
            // Chrono reads diagonal "Inertia" here.
            lower: ControlArm::from_object(arm).filter(|a| a.products == Vec3::ZERO)?,
            strut: StrutBody {
                mass: strut.number("Mass")?,
                inertia: strut.vector("Inertia")?,
                radius: strut.number("Radius")?,
            },
            tierod: [
                rod.vector("Location Chassis")?,
                rod.vector("Location Upright")?,
            ],
            spring: StrutElement::from_object(part.object("Spring")?)?,
            shock: StrutElement::from_object(part.object("Shock")?)?,
            axle_inertia: part.object("Axle")?.number("Inertia")?,
            camber: part.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            toe: part.number_or("Toe Angle (deg)", 0.)?.to_radians(),
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        let s = self.strut;
        self.spindle.valid()
            && self.upright.valid()
            && positive(&[
                s.mass,
                s.radius,
                s.inertia.x,
                s.inertia.y,
                s.inertia.z,
                self.axle_inertia,
                (self.tierod[0] - self.tierod[1]).norm(),
            ])
            && self.lower.bushing.is_none()
            && self.lower.valid()
            && self.camber.is_finite()
            && self.toe.is_finite()
            && self.spring.valid()
            && self.shock.valid()
            && self.joint_axes(1.).is_some()
    }
}
