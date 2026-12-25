//! ThreeLinkIRS::Create parameters. Left-side hardpoints are in metres
//! relative to the suspension origin.
use crate::{
    axle::{positive, Element, PivotSpec, Spindle},
    math::Vec3,
    vehicle_json::Object,
};

#[derive(Clone, Debug, PartialEq)]
pub struct ThreeLinkSpec {
    pub spindle: Spindle,
    pub arm: TrailingArm,
    pub upper: SideLink,
    pub lower: SideLink,
    pub spring: Element,
    pub shock: Element,
    /// Inertia of each axle shaft in kg·m².
    pub axle_inertia: f64,
    /// Toe in radians.
    pub toe: f64,
    /// Camber in radians.
    pub camber: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrailingArm {
    pub mass: f64,
    pub inertia: Vec3,
    pub com: Vec3,
    pub radius: f64,
    pub chassis: Vec3,
    /// Spindle-side arm endpoint, which can differ from the spindle COM.
    pub spindle: Vec3,
    /// "Bushing Data Chassis" (ThreeLinkIRS::getArmChassisBushingData): the chassis spherical joint is a bushing.
    pub chassis_bushing: Option<PivotSpec>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SideLink {
    pub mass: f64,
    pub inertia: Vec3,
    pub com: Vec3,
    pub radius: f64,
    pub chassis: Vec3,
    pub arm: Vec3,
    /// First axis of the universal joint at the chassis.
    pub axis: Vec3,
    /// "Bushing Data Arm" (getArmUpperBushingData, getArmLowerBushingData): the spherical joint to the arm is a bushing.
    pub arm_bushing: Option<PivotSpec>,
    /// "Bushing Data Chassis" (getChassisUpperBushingData, getChassisLowerBushingData): the universal joint to the
    /// chassis is a bushing.
    pub chassis_bushing: Option<PivotSpec>,
}

/// The optional bushing data of a ThreeLinkIRS part under `key`.
fn bushing(part: &Object, key: &str) -> Option<Option<PivotSpec>> {
    if !part.contains(key) {
        return Some(None);
    }
    let data = PivotSpec::from_object(part.object(key)?)?;
    Some(Some(data.valid().then_some(data)?))
}

fn body_valid(mass: f64, inertia: Vec3, com: Vec3, radius: f64) -> bool {
    com.is_finite() && positive(&[mass, inertia.x, inertia.y, inertia.z, radius])
}

impl SideLink {
    fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            mass: part.number("Mass")?,
            inertia: part.vector("Inertia")?,
            com: part.vector("COM")?,
            radius: part.number("Radius")?,
            chassis: part.vector("Location Chassis")?,
            arm: part.vector("Location Arm")?,
            axis: part.vector("Universal Joint Axis")?,
            arm_bushing: bushing(part, "Bushing Data Arm")?,
            chassis_bushing: bushing(part, "Bushing Data Chassis")?,
        })
    }

    fn valid(self) -> bool {
        body_valid(self.mass, self.inertia, self.com, self.radius)
            && (self.arm - self.chassis).norm().is_normal()
            && self.axis.norm().is_normal()
            && self.arm_bushing.is_none_or(PivotSpec::valid)
            && self.chassis_bushing.is_none_or(PivotSpec::valid)
    }
}

impl ThreeLinkSpec {
    /// Parse a Chrono ThreeLinkIRS with separate spring and damper laws and the bushing data of ThreeLinkIRS::Create
    /// (ThreeLinkIRS.cpp:104-137): "Bushing Data Chassis" of the trailing arm, "Bushing Data Arm" and "Bushing Data
    /// Chassis" of each link. A plain "Bushing Data" key, which the reader does not know, is refused.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(root: &Object) -> Option<Self> {
        if root.part()? != ("Suspension", "ThreeLinkIRS") {
            return None;
        }
        let arm = root.object("Trailing Arm")?;
        let upper = root.object("Upper Link")?;
        let lower = root.object("Lower Link")?;
        if [arm, upper, lower]
            .iter()
            .any(|part| part.contains("Bushing Data"))
            || arm.contains("Bushing Data Arm")
        {
            return None;
        }
        let spec = Self {
            spindle: Spindle::from_object(root.object("Spindle")?)?,
            arm: TrailingArm {
                mass: arm.number("Mass")?,
                inertia: arm.vector("Inertia")?,
                com: arm.vector("COM")?,
                radius: arm.number("Radius")?,
                chassis: arm.vector("Location Chassis")?,
                spindle: arm.vector("Location Spindle")?,
                chassis_bushing: bushing(arm, "Bushing Data Chassis")?,
            },
            upper: SideLink::from_object(upper)?,
            lower: SideLink::from_object(lower)?,
            spring: Element::from_object(root.object("Spring")?)?,
            shock: Element::from_object(root.object("Shock")?)?,
            axle_inertia: root.object("Axle")?.number("Inertia")?,
            toe: root.number_or("Toe Angle (deg)", 0.)?.to_radians(),
            camber: root.number_or("Camber Angle (deg)", 0.)?.to_radians(),
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        let arm = self.arm;
        self.spindle.valid()
            && body_valid(arm.mass, arm.inertia, arm.com, arm.radius)
            && (arm.chassis - arm.spindle).norm().is_normal()
            && arm.chassis_bushing.is_none_or(PivotSpec::valid)
            && self.upper.valid()
            && self.lower.valid()
            && (self.upper.arm - self.lower.arm).norm().is_normal()
            && self.spring.valid()
            && self.shock.valid()
            && positive(&[self.axle_inertia])
            && self.toe.is_finite()
            && self.camber.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GENERIC: &str =
        include_str!("../../../../data/vehicle/generic/suspension/ThreeLinkIRS.json");
    const HMMWV: &str =
        include_str!("../../../../data/vehicle/hmmwv/suspension/HMMWV_ThreeLinkIRS.json");
    const POLARIS: &str =
        include_str!("../../../../data/vehicle/Polaris/Polaris_Rear_TrailingArm.json");

    #[test]
    fn hardpoints_and_inertias_are_read_for_each_link() {
        let generic = ThreeLinkSpec::from_json(GENERIC).unwrap();
        assert_eq!(generic.spindle.com, Vec3::new(0., 1.1, 0.));
        assert_eq!(generic.arm.spindle, Vec3::new(0., 0.9, 0.));
        assert_eq!(generic.arm.chassis, Vec3::new(0.7, 0.9, 0.));
        assert_eq!(generic.upper.arm, Vec3::new(-0.1, 0.9, 0.1));
        assert_eq!(generic.lower.axis, Vec3::X);
        assert_eq!(generic.shock.law.force(0.5, 1.), -5000.);
        let hmmwv = ThreeLinkSpec::from_json(HMMWV).unwrap();
        assert_eq!(hmmwv.arm.mass, 7.);
        assert_eq!(hmmwv.upper.inertia, Vec3::new(0.01, 0.1, 0.1));
        assert_eq!(hmmwv.lower.inertia, Vec3::new(0.1, 0.01, 0.1));
        assert_eq!(hmmwv.spring.law.rest_length, 0.42);
        assert_eq!(hmmwv.axle_inertia, 0.4);
    }

    #[test]
    fn shared_polaris_anchors_retain_distinct_laws_and_optional_alignment() {
        let spec = ThreeLinkSpec::from_json(POLARIS).unwrap();
        assert_eq!(spec.spring.arm, spec.shock.arm);
        assert_eq!(spec.spring.chassis, spec.shock.chassis);
        assert_eq!(spec.spring.law.rest_length, 0.561998);
        assert_eq!(spec.shock.law.force(0.5, 1.), -10000.);
        assert_eq!((spec.camber, spec.toe), (0., 0.));
        let aligned = POLARIS.replacen('{', r#"{"Camber Angle (deg)":-2,"Toe Angle (deg)":1,"#, 1);
        let spec = ThreeLinkSpec::from_json(&aligned).unwrap();
        assert_eq!(spec.camber, (-2_f64).to_radians());
        assert_eq!(spec.toe, 1_f64.to_radians());
    }

    #[test]
    fn rejects_invalid_bushings_malformed_links_and_degenerate_geometry() {
        for text in [
            POLARIS.replace("ThreeLinkIRS", "DoubleWishbone"),
            POLARIS.replace(
                r#""Trailing Arm": {"#,
                r#""Trailing Arm": {"Bushing Data Chassis":{},"#,
            ),
            POLARIS.replace(
                r#""Lower Link": {"#,
                r#""Lower Link": {"Bushing Data Arm":{},"#,
            ),
            POLARIS.replace(r#""Lower Link": {"#, r#""Lower Link": {"Bushing Data":{},"#),
            POLARIS.replace("Location Spindle", "Endpoint"),
            POLARIS.replace("17.41794701", "-1"),
            POLARIS.replace("[ 1, 0, 0 ]", "[ 0, 0, 0 ]"),
            POLARIS.replace("Damping Coefficient", "Damping"),
            GENERIC.replace("Upper Link", "Lower Link"),
        ] {
            assert!(ThreeLinkSpec::from_json(&text).is_none(), "{text}");
        }
        let mut spec = ThreeLinkSpec::from_json(HMMWV).unwrap();
        spec.arm.spindle = spec.arm.chassis;
        assert!(!spec.valid());
        let mut spec = ThreeLinkSpec::from_json(GENERIC).unwrap();
        spec.lower.axis.x = f64::NAN;
        assert!(!spec.valid());
    }
}
