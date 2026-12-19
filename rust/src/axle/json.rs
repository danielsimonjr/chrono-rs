//! Suspension parameters from RigidSuspension::Create and RigidPinnedAxle::Create.
use super::{RigidAxleSpec, Spindle, Tube};
use crate::vehicle_json::Object;

impl Spindle {
    pub(super) fn from_object(part: &Object) -> Option<Self> {
        if part.contains("Products of Inertia") || part.contains("Moments of Inertia") {
            return None;
        }
        let spindle = Self {
            mass: part.number("Mass")?,
            com: part.vector("COM")?,
            inertia: part.vector("Inertia")?,
            radius: part.number("Radius")?,
            width: part.number("Width")?,
        };
        spindle.valid().then_some(spindle)
    }
}

impl RigidAxleSpec {
    /// Read a Chrono rigid suspension or pinned axle. The spindle COM is
    /// specified on the left side in the suspension frame.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        let tube = match part.part()? {
            ("Suspension", "RigidSuspension") => None,
            ("Suspension", "RigidPinnedAxle") => {
                let tube = part.object("Tube")?;
                Some(Tube {
                    mass: tube.number("Mass")?,
                    com: tube.vector("COM")?,
                    inertia: tube.vector("Inertia")?,
                    radius: tube.number("Radius")?,
                    pin: tube.vector("Pin Location")?,
                })
            }
            _ => return None,
        };
        let spec = Self {
            spindle: Spindle::from_object(part.object("Spindle")?)?,
            axle_inertia: part.object("Axle")?.number("Inertia")?,
            tube,
        };
        spec.valid().then_some(spec)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    const GENERIC: &str =
        include_str!("../../../data/vehicle/generic/suspension/RigidSuspension.json");
    const PINNED: &str =
        include_str!("../../../data/vehicle/generic/suspension/RigidPinnedAxle.json");
    const ACV: &str =
        include_str!("../../../data/vehicle/articulated_chassis/ACV_RigidSuspension.json");
    const GATOR: &str =
        include_str!("../../../data/vehicle/gator/json/Gator_RigidSuspensionRear.json");

    #[test]
    fn standalone_and_manifest_loaders_accept_line_comments() {
        use crate::wheeled::SuspensionSpec;
        let rigid = format!("// chassis-mounted hubs\n{GENERIC}");
        assert!(
            matches!(SuspensionSpec::from_json(&rigid), Some(SuspensionSpec::Rigid(s)) if s == RigidAxleSpec::from_json(&rigid).unwrap())
        );
        let reduced = format!(
            "// independent front axle\n{}",
            include_str!(
                "../../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json"
            )
        );
        assert!(
            matches!(SuspensionSpec::from_json(&reduced), Some(SuspensionSpec::Reduced(s)) if *s == crate::axle::ReducedSpec::from_json(&reduced).unwrap())
        );
    }

    #[test]
    fn rigid_suspensions_use_left_spindle_data() {
        for (text, mass, offset, radius, width) in [
            (GENERIC, 1.103, 1.1, 0.15, 0.06),
            (ACV, 1.1, 1.1, 0.15, 0.06),
            (GATOR, 3.0, 0.62, 0.06, 0.025),
        ] {
            let spec = RigidAxleSpec::from_json(text).unwrap();
            assert!(spec.tube.is_none());
            assert_eq!(spec.axle_inertia, 0.4);
            assert_eq!(spec.spindle.mass, mass);
            assert_eq!(spec.spindle.com, Vec3::new(0., offset, 0.));
            assert_eq!(spec.spindle.radius, radius);
            assert_eq!(spec.spindle.width, width);
        }
    }

    #[test]
    fn pinned_axle_keeps_distinct_inertias_and_pin() {
        let spec = RigidAxleSpec::from_json(PINNED).unwrap();
        assert_eq!(spec.axle_inertia, 0.4);
        assert_eq!(
            spec.spindle.inertia,
            Vec3::new(0.000478, 0.000496, 0.000478)
        );
        let tube = spec.tube.unwrap();
        assert_eq!(tube.mass, 10.);
        assert_eq!(tube.com, Vec3::ZERO);
        assert_eq!(tube.inertia, Vec3::new(0.006, 0.003, 0.006));
        assert_eq!(tube.radius, 0.05);
        assert_eq!(tube.pin, Vec3::new(0., 0., 0.15));
    }

    #[test]
    fn rejects_wrong_parts_missing_fields_and_invalid_parameters() {
        for invalid in [
            GENERIC.replace(r#""Suspension""#, r#""Wheel""#),
            GENERIC.replace("RigidSuspension", "SolidAxle"),
            GENERIC.replace("RigidSuspension", "RigidPinnedAxle"),
            GENERIC.replace("Spindle", "Hub"),
            GENERIC.replace("Axle", "Shaft"),
            GENERIC.replace("0.4", "-1"),
            GENERIC.replace("0.06", r#""0.06""#),
            GENERIC.replace("1.103", r#"1.103,"Mass":2"#),
            PINNED.replace("Pin Location", "Pin"),
            PINNED.replace("[0.0, 0.0, 0.15]", "[0.0, 0.15]"),
            PINNED.replace("10.0", "0"),
        ] {
            assert!(RigidAxleSpec::from_json(&invalid).is_none(), "{invalid}");
        }
    }
}
