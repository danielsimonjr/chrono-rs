//! Rack-and-pinion steering descriptions following RackPinion::Create.
use super::RackSpec;
use crate::vehicle_json::Object;

impl RackSpec {
    /// Read a Chrono RackPinion part. The signed pinion radius determines
    /// rack travel direction. Convert the steering limit to radians.
    pub fn from_json(text: &str) -> Option<Self> {
        let part = Object::parse_nested(text)?;
        if part.part()? != ("Steering", "RackPinion") {
            return None;
        }
        let link = part.object("Steering Link")?;
        let pinion = part.object("Pinion")?;
        let spec = Self {
            mass: link.number("Mass")?,
            com: link.number("COM")?,
            inertia: link.vector("Inertia")?,
            radius: link.number("Radius")?,
            length: link.number("Length")?,
            pinion_radius: pinion.number("Radius")?,
            max_angle: pinion.number("Maximum Angle (deg)")?.to_radians(),
        };
        spec.valid().then_some(spec)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    macro_rules! rack {
        ($name:literal) => {
            include_str!(concat!("../../../data/vehicle/", $name, ".json"))
        };
    }

    const GENERIC: &str = rack!("generic/steering/RackPinion");

    #[test]
    fn bundled_racks_preserve_direction_and_convert_limits() {
        for (text, radius, degrees) in [
            (GENERIC, 0.1, 30_f64),
            (rack!("VW_microbus/json/van_RackPinion"), 0.1, 35.),
            (rack!("audi/json/audi_RackPinion"), 0.3, 15.5),
            (rack!("citybus/steering/CityBus_RackPinion"), -0.03, 15.5),
            (rack!("gator/json/Gator_RackPinion"), 0.035, 55.),
            (rack!("hmmwv/steering/HMMWV_RackPinion"), 0.1, 50.),
            (rack!("sedan/steering/Sedan_RackPinion"), 0.3, 15.5),
        ] {
            let spec = RackSpec::from_json(text).unwrap();
            assert_eq!(spec.radius, 0.03);
            assert_eq!(spec.pinion_radius, radius);
            assert_eq!(spec.max_angle, degrees.to_radians());
        }
    }

    #[test]
    fn link_uses_scalar_com_and_principal_inertias() {
        let text = rack!("audi/json/audi_RackPinion").replace(" 0,", " -0.1,");
        let spec = RackSpec::from_json(&text).unwrap();
        assert_eq!(spec.com, -0.1);
        assert_eq!(spec.mass, 1.889);
        assert_eq!(spec.length, 0.5);
        assert_eq!(spec.inertia, Vec3::new(0.138, 0.00009, 0.138));
    }

    #[test]
    fn rejects_bad_templates_missing_fields_and_invalid_values() {
        for invalid in [
            GENERIC.replace(r#""Steering""#, r#""Suspension""#),
            GENERIC.replace("RackPinion", "PitmanArm"),
            GENERIC.replace("Steering Link", "Rack"),
            GENERIC.replace("Maximum Angle (deg)", "Maximum Angle"),
            GENERIC.replace("[1, 1, 1]", "[1, 1]"),
            GENERIC.replace("9.072", "-1"),
            GENERIC.replace("0.1", "0"),
            GENERIC.replace("0.03", "-0.03"),
            GENERIC.replace("0.896", r#"0.896, "Length": 1"#),
        ] {
            assert!(RackSpec::from_json(&invalid).is_none(), "{invalid}");
        }
    }
}
