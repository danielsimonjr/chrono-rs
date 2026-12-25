//! SemiTrailingArm::Create parameters, with left-side hardpoints in metres
//! relative to the suspension frame.
use crate::{
    axle::{positive, Element, PivotSpec, Spindle},
    math::Vec3,
    vehicle_json::Object,
};

#[derive(Clone, Debug, PartialEq)]
pub struct SemiSpec {
    pub spindle: Spindle,
    pub arm: SemiArm,
    pub spring: Element,
    pub shock: Element,
    /// Toe in radians.
    pub toe: f64,
    /// Camber in radians.
    pub camber: f64,
    /// Inertia of each axle shaft in kg·m².
    pub axle_inertia: f64,
}

/// The inner and outer chassis pivots define the hinge axis. The spindle
/// endpoint defines the arm plane and may differ from the wheel center.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SemiArm {
    pub mass: f64,
    pub inertia: Vec3,
    pub com: Vec3,
    pub radius: f64,
    pub spindle: Vec3,
    pub outer: Vec3,
    pub inner: Vec3,
    /// The "Bushing Data" of the arm (SemiTrailingArm::getCABushingData), None for a rigid pivot.
    pub bushing: Option<PivotSpec>,
}

impl SemiSpec {
    /// Parse a Chrono SemiTrailingArm with rigid chassis pivots.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(root: &Object) -> Option<Self> {
        if root.part()? != ("Suspension", "SemiTrailingArm") {
            return None;
        }
        let arm = root.object("Trailing Arm")?;
        let bushing = if arm.contains("Bushing Data") {
            Some(PivotSpec::from_object(arm.object("Bushing Data")?)?)
        } else {
            None
        };
        let spec = Self {
            spindle: Spindle::from_object(root.object("Spindle")?)?,
            arm: SemiArm {
                mass: arm.number("Mass")?,
                inertia: arm.vector("Inertia")?,
                com: arm.vector("COM")?,
                radius: arm.number("Radius")?,
                spindle: arm.vector("Location Spindle")?,
                outer: arm.vector("Location Chassis Outer")?,
                inner: arm.vector("Location Chassis Inner")?,
                bushing,
            },
            spring: Element::from_object(root.object("Spring")?)?,
            shock: Element::from_object(root.object("Shock")?)?,
            toe: root.number_or("Toe Angle (deg)", 0.)?.to_radians(),
            camber: root.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            axle_inertia: root.object("Axle")?.number("Inertia")?,
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        let arm = self.arm;
        let normal = (arm.outer - arm.spindle).cross(arm.inner - arm.spindle);
        self.spindle.valid()
            && arm.com.is_finite()
            && positive(&[
                arm.mass,
                arm.inertia.x,
                arm.inertia.y,
                arm.inertia.z,
                arm.radius,
                self.axle_inertia,
            ])
            && (arm.outer - arm.inner).norm().is_normal()
            && normal.norm().is_normal()
            && self.spring.valid()
            && self.shock.valid()
            && self.toe.is_finite()
            && self.camber.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GENERIC: &str =
        include_str!("../../../../data/vehicle/generic/suspension/SemiTrailingArm.json");
    const VAN: &str =
        include_str!("../../../../data/vehicle/VW_microbus/json/van_SemiTrailingArm.json");

    #[test]
    fn tilted_pivot_and_offset_spindle_endpoint() {
        let spec = SemiSpec::from_json(GENERIC).unwrap();
        assert_eq!(spec.arm.inner, Vec3::new(0.42, 0.6, -0.05));
        assert_eq!(spec.arm.outer, Vec3::new(0.5, 0.9, 0.));
        assert_eq!(spec.arm.spindle, Vec3::new(0., 0.9, 0.));
        assert_eq!(spec.spindle.com, Vec3::new(0., 1.1, 0.));
        assert_eq!(spec.arm.inertia, Vec3::new(0.006, 0.002, 0.007));
        assert_eq!(spec.spring.law.rest_length, 0.356);
        assert_eq!(spec.shock.law.force(0.5, 1.), -20000.);
        assert_eq!(spec.axle_inertia, 0.4);
    }

    #[test]
    fn van_force_laws_and_optional_alignment() {
        let bare = VAN
            .lines()
            .filter(|s| !s.contains("Angle (deg)"))
            .collect::<String>();
        let van = SemiSpec::from_json(&bare).unwrap();
        assert_eq!((van.camber, van.toe), (0., 0.));
        assert_eq!(van.spindle.com.y, 0.7275);
        assert_eq!(van.arm.spindle.y, 0.5275);
        assert_eq!(van.spring.arm, Vec3::new(0., 0.6075, 0.));
        assert_eq!(van.shock.chassis, Vec3::new(0., 0.5275, 0.4));
        assert_eq!(van.shock.law.force(0.4, 1.), -8263.762265);
        assert!((van.spring.law.force(0.4, 0.) - 550.7239256).abs() < 1e-9);
        let angled = bare.replacen('{', r#"{"Camber Angle (deg)":-2,"Toe Angle (deg)":1,"#, 1);
        let spec = SemiSpec::from_json(&angled).unwrap();
        assert_eq!(spec.camber, (-2_f64).to_radians());
        assert_eq!(spec.toe, 1_f64.to_radians());
    }

    #[test]
    fn rejects_unsupported_pivot_and_degenerate_arm_geometry() {
        for text in [
            GENERIC.replace("SemiTrailingArm", "ThreeLinkIRS"),
            GENERIC.replace("Location Spindle", "Location Arm"),
            GENERIC.replace("0.006", "-0.006"),
            GENERIC.replace("[0.42, 0.6, -0.05]", "[0.5, 0.9, 0.0]"),
            GENERIC.replace("[0.42, 0.6, -0.05]", "[0.2, 0.9, 0.0]"),
            GENERIC.replace(
                r#""Location Chassis Inner":"#,
                r#""Bushing Data":{},"Location Chassis Inner":"#,
            ),
            GENERIC.replace("Free Length", "Unused"),
        ] {
            assert!(SemiSpec::from_json(&text).is_none(), "{text}");
        }
        let mut spec = SemiSpec::from_json(VAN).unwrap();
        spec.arm.outer.x = f64::NAN;
        assert!(!spec.valid());
    }
}
