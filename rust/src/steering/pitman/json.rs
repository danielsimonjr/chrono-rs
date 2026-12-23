//! Pitman arm steering descriptions following PitmanArm::Create.
use super::{PitmanPart, PitmanSpec};
use crate::vehicle_json::Object;

impl PitmanPart {
    fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            mass: part.number("Mass")?,
            com: part.vector("COM")?,
            inertia: part.vector("Moments of Inertia")?,
            products: part.vector("Products of Inertia")?,
            radius: part.number("Radius")?,
        })
    }
}

impl PitmanSpec {
    /// Read a Chrono PitmanArm steering with the moments and products of
    /// inertia of each body in the steering frame. The revolute joint limit is stored in radians.
    pub fn from_json(text: &str) -> Option<Self> {
        let part = Object::parse_suspension(text)?;
        if part.part()? != ("Steering", "PitmanArm")
            || (part.contains("Vehicle-Frame Inertia") && part.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let pivot = part.object("Revolute Joint")?;
        let universal = part.object("Universal Joint")?;
        let idler = part.object("Revolute-Spherical Joint")?;
        let tierods = part.object("Tierod Locations")?;
        let spec = Self {
            link: PitmanPart::from_object(part.object("Steering Link")?)?,
            arm: PitmanPart::from_object(part.object("Pitman Arm")?)?,
            pivot: pivot.vector("Location")?,
            axis: pivot.vector("Direction")?,
            max_angle: pivot.number("Maximum Angle (deg)")?.to_radians(),
            universal: universal.vector("Location")?,
            arm_axis: universal.vector("Direction Arm")?,
            link_axis: universal.vector("Direction Link")?,
            idler_pivot: idler.vector("Location Chassis")?,
            idler_link: idler.vector("Location Link")?,
            idler_axis: idler.vector("Direction")?,
            tierods: [
                tierods.vector("Pitman Side")?,
                tierods.vector("Idler Side")?,
            ],
        };
        spec.valid().then_some(spec)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    macro_rules! steering {
        ($name:literal) => {
            include_str!(concat!("../../../../data/vehicle/", $name, ".json"))
        };
    }

    const HMMWV: &str = steering!("hmmwv/steering/HMMWV_PitmanArm");
    const NISSAN: &str = steering!("Nissan_Patrol/json/suv_PitmanArm");

    #[test]
    fn bundled_steering_limits_and_axes() {
        for (text, degrees) in [
            (HMMWV, 30_f64),
            (NISSAN, 50.),
            (steering!("generic/steering/PitmanArm"), 30.),
            (steering!("Polaris/Polaris_PitmanArm"), 28.),
            (steering!("fmi/wheeled_vehicle/PitmanArm"), 30.),
            (steering!("fmi/wheeled_vehicle_ptrain/PitmanArm"), 30.),
        ] {
            let spec = PitmanSpec::from_json(text).unwrap();
            assert_eq!(spec.max_angle, degrees.to_radians());
            assert_eq!(spec.axis, Vec3::Z);
            assert_eq!(spec.idler_axis, Vec3::Z);
            assert_eq!(spec.arm_axis, Vec3::Z);
            assert_eq!(spec.link_axis, Vec3::X);
        }
    }

    #[test]
    fn preserves_link_and_arm_geometry_and_asymmetric_tie_rods() {
        let spec = PitmanSpec::from_json(HMMWV).unwrap();
        assert_eq!(spec.link.mass, 3.681);
        assert_eq!(spec.link.inertia, Vec3::new(0.252, 0.00233, 0.254));
        assert_eq!(spec.arm.mass, 1.605);
        assert_eq!(spec.arm.com, Vec3::new(0.064, 0.249, 0.));
        assert_eq!(spec.pivot, Vec3::new(0., 0.249, 0.));
        assert_eq!(spec.universal, Vec3::new(0.129, 0.249, 0.));
        assert_eq!(spec.idler_pivot, Vec3::new(0., -0.325, 0.));
        assert_eq!(spec.idler_link, Vec3::new(0.129, -0.325, 0.));
        assert_eq!(
            PitmanSpec::from_json(NISSAN).unwrap().tierods,
            [
                Vec3::new(0.195, 0.498, 0.035),
                Vec3::new(0.195, -0.448, 0.035),
            ]
        );
    }

    #[test]
    fn rejects_unsupported_inertia_and_bad_joint_data() {
        for invalid in [
            HMMWV.replace("PitmanArm", "RackPinion"),
            HMMWV.replace(r#""Steering""#, r#""Suspension""#),
            HMMWV.replace("false", "true"),
            HMMWV.replace("false", "0"),
            // Products on the Pitman arm.
            HMMWV.replace("[0, 0, 0]", "[0, 0.0001, 0]"),
            HMMWV.replace("Products of Inertia", "Products"),
            HMMWV.replace("1.605", "-1"),
            HMMWV.replace("Idler Side", "Other Side"),
            HMMWV.replace("[1, 0, 0]", "[0, 0, 1]"),
            HMMWV.replace("[0.129, -0.325, 0]", "[0, -0.325, 0]"),
            HMMWV.replace("Maximum Angle (deg)", "Maximum Angle"),
        ] {
            assert!(PitmanSpec::from_json(&invalid).is_none(), "{invalid}");
        }
    }
}
