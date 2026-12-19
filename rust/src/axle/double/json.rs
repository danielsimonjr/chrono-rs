//! Chrono DoubleWishbone::Create with rigid arms, diagonal inertia in each
//! body's centroidal frame and a massless tie rod. Left-side hardpoints are
//! expressed in metres relative to the suspension frame.
use crate::{
    axle::{positive, Arm, Spindle, Upright},
    math::Vec3,
    tsda::ForceLaw,
    vehicle_json::Object,
};

#[derive(Clone, Debug, PartialEq)]
pub struct DoubleSpec {
    pub spindle: Spindle,
    pub upright: Upright,
    pub upper: ControlArm,
    pub lower: ControlArm,
    /// Inboard and outboard tie rod endpoints.
    pub tierod: [Vec3; 2],
    pub spring: Element,
    pub shock: Element,
    /// Inertia of one axle shaft in kg·m².
    pub axle_inertia: f64,
    /// Camber in radians.
    pub camber: f64,
    /// Toe in radians.
    pub toe: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ControlArm {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    pub radius: f64,
    pub points: Arm,
}

/// Spring or damper connecting the chassis and lower control arm.
#[derive(Clone, Debug, PartialEq)]
pub struct Element {
    pub chassis: Vec3,
    pub arm: Vec3,
    pub law: ForceLaw,
}

fn diagonal(part: &Object) -> Option<Vec3> {
    if part.contains("Bushing Data") || part.vector("Products of Inertia")? != Vec3::ZERO {
        return None;
    }
    part.vector("Moments of Inertia")
}

fn valid_body(mass: f64, com: Vec3, inertia: Vec3, radius: f64) -> bool {
    com.is_finite() && positive(&[mass, radius, inertia.x, inertia.y, inertia.z])
}

impl ControlArm {
    fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            mass: part.number("Mass")?,
            com: part.vector("COM")?,
            inertia: diagonal(part)?,
            radius: part.number("Radius")?,
            points: Arm::from_object(part)?,
        })
    }

    fn valid(&self) -> bool {
        self.points.valid() && valid_body(self.mass, self.com, self.inertia, self.radius)
    }
}

impl Element {
    fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            chassis: part.vector("Location Chassis")?,
            arm: part.vector("Location Arm")?,
            law: ForceLaw::from_object(part)?,
        })
    }

    fn valid(&self) -> bool {
        positive(&[(self.chassis - self.arm).norm()]) && self.law.valid()
    }
}

impl DoubleSpec {
    /// Parse a Chrono DoubleWishbone suspension, rejecting unsupported
    /// inertia frames, products of inertia, bushings and tie rod bodies.
    pub fn from_json(text: &str) -> Option<Self> {
        let part = Object::parse_suspension(text)?;
        if part.part()? != ("Suspension", "DoubleWishbone")
            || (part.contains("Vehicle-Frame Inertia") && part.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let upright = part.object("Upright")?;
        let tierod = part.object("Tierod")?;
        if tierod.contains("Mass") || tierod.contains("Bushing Data") {
            return None;
        }
        let spec = Self {
            spindle: Spindle::from_object(part.object("Spindle")?)?,
            upright: Upright {
                mass: upright.number("Mass")?,
                com: upright.vector("COM")?,
                inertia: diagonal(upright)?,
                radius: upright.number("Radius")?,
            },
            upper: ControlArm::from_object(part.object("Upper Control Arm")?)?,
            lower: ControlArm::from_object(part.object("Lower Control Arm")?)?,
            tierod: [
                tierod.vector("Location Chassis")?,
                tierod.vector("Location Upright")?,
            ],
            spring: Element::from_object(part.object("Spring")?)?,
            shock: Element::from_object(part.object("Shock")?)?,
            axle_inertia: part.object("Axle")?.number("Inertia")?,
            camber: part.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            toe: part.number_or("Toe Angle (deg)", 0.)?.to_radians(),
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        let u = self.upright;
        self.spindle.valid()
            && valid_body(u.mass, u.com, u.inertia, u.radius)
            && self.upper.valid()
            && self.lower.valid()
            && self.spring.valid()
            && self.shock.valid()
            && self.camber.is_finite()
            && self.toe.is_finite()
            && positive(&[
                self.axle_inertia,
                (self.tierod[0] - self.tierod[1]).norm(),
                (self.upper.points.upright - self.lower.points.upright).norm(),
            ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    macro_rules! suspension {
        ($name:literal) => {
            include_str!(concat!("../../../../data/vehicle/", $name, ".json"))
        };
    }
    const FRONT: &str = suspension!("hmmwv/suspension/HMMWV_DoubleWishboneFront");

    #[test]
    fn bundled_double_wishbones() {
        for text in [
            FRONT,
            suspension!("hmmwv/suspension/HMMWV_DoubleWishboneRear"),
            suspension!("generic/suspension/DoubleWishbone"),
            suspension!("generic/suspension/DoubleWishboneCurve"),
            suspension!("fmi/wheeled_vehicle/DoubleWishboneFront"),
            suspension!("fmi/wheeled_vehicle/DoubleWishboneRear"),
            suspension!("fmi/wheeled_vehicle_ptrain/DoubleWishboneFront"),
            suspension!("fmi/wheeled_vehicle_ptrain/DoubleWishboneRear"),
            suspension!("Nissan_Patrol/json/suv_DoubleWishboneFront"),
            suspension!("Nissan_Patrol/json/suv_DoubleWishboneRear"),
            suspension!("Polaris/Polaris_Front_DoubleWishbone"),
            suspension!("VW_microbus/json/van_DoubleWishboneFront"),
            suspension!("audi/json/audi_DoubleWishbone"),
            suspension!("sedan/suspension/Sedan_DoubleWishbone"),
        ] {
            assert!(DoubleSpec::from_json(text).is_some(), "{text}");
        }
        for text in [
            suspension!("hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings"),
            suspension!("hmmwv/suspension/HMMWV_DoubleWishboneRear_bushings"),
            suspension!("hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock"),
            suspension!("hmmwv/suspension/HMMWV_DoubleWishboneRear_mapShock"),
        ] {
            assert!(DoubleSpec::from_json(text).is_none());
        }
    }

    #[test]
    fn hmmwv_rigid_arms_and_separate_force_laws() {
        let text = FRONT.replace(r#""Camber Angle (deg)": 0"#, r#""Camber Angle (deg)": -2"#);
        let spec = DoubleSpec::from_json(&text).unwrap();
        assert_eq!(spec.camber, (-2_f64).to_radians());
        assert_eq!(spec.upper.mass, 5.813);
        assert_eq!(spec.upper.points.back, Vec3::new(-0.268, 0.478, 0.196));
        assert_eq!(spec.lower.inertia, Vec3::new(0.4, 0.4, 0.8938));
        assert_eq!(spec.spring.arm, Vec3::new(0.097, 0.543, -0.047));
        assert_eq!(spec.spring.law.stops, Some([0.15, 0.3]));
        assert_eq!(spec.shock.law.force(0.3, 1.), -19015.5692);
    }

    #[test]
    fn rejects_unsupported_options_and_degenerate_geometry() {
        for text in [
            FRONT.replace("DoubleWishbone", "DoubleWishboneReduced"),
            FRONT.replace("false", "true"),
            FRONT.replace("false", "0"),
            FRONT.replacen("[ 0, 0, 0 ]", "[ 0, 0, 0.01 ]", 1),
            FRONT.replace(r#""Tierod": {"#, r#""Tierod": {"Mass":1,"#),
            FRONT.replace(
                r#""Lower Control Arm": {"#,
                r#""Lower Control Arm": {"Bushing Data":{},"#,
            ),
            FRONT.replace("5.813", "-1"),
            FRONT.replace("0.15,", "0.31,"),
            FRONT.replace("Damping Coefficient", "Map Data"),
        ] {
            assert!(DoubleSpec::from_json(&text).is_none(), "{text}");
        }
        let mut spec = DoubleSpec::from_json(FRONT).unwrap();
        spec.lower.points.back = spec.lower.points.front;
        assert!(!spec.valid());
        let mut spec = DoubleSpec::from_json(FRONT).unwrap();
        spec.spring.arm = spec.spring.chassis;
        assert!(!spec.valid());
    }
}
