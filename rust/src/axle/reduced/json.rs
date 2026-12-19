//! Hardpoints from DoubleWishboneReduced::Create. Coordinates in metres refer
//! to the left side in the suspension frame (X forward, Y left, Z up).
use crate::{
    axle::{positive, Spindle},
    math::Vec3,
    vehicle_json::Object,
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Upright {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    pub radius: f64,
}

/// A wishbone described by its two chassis pivots and outer joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arm {
    pub front: Vec3,
    pub back: Vec3,
    pub upright: Vec3,
}

impl Arm {
    pub(in crate::axle) fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            front: part.vector("Location Chassis Front")?,
            back: part.vector("Location Chassis Back")?,
            upright: part.vector("Location Upright")?,
        })
    }

    pub(in crate::axle) fn valid(self) -> bool {
        let front = self.front - self.upright;
        let back = self.back - self.upright;
        positive(&[front.norm(), back.norm(), front.cross(back).norm()])
    }
}

/// Linear spring and damper acting between chassis and upright.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shock {
    pub chassis: Vec3,
    pub upright: Vec3,
    pub rest_length: f64,
    /// N/m.
    pub stiffness: f64,
    /// N·s/m.
    pub damping: f64,
}

impl Shock {
    fn from_object(part: &Object) -> Option<Self> {
        // ReadTSDAFunctorJSON can override the linear law or add stops.
        // Reject even partial specifications of these unsupported options.
        if [
            "Preload",
            "Minimum Length",
            "Maximum Length",
            "Spring Curve Data",
            "Damping Curve Data",
            "Degressivity Compression",
            "Degressivity Expansion",
            "Map Data",
            "Deformation",
        ]
        .iter()
        .any(|key| part.contains(key))
        {
            return None;
        }
        Some(Self {
            chassis: part.vector("Location Chassis")?,
            upright: part.vector("Location Upright")?,
            rest_length: part.number("Free Length")?,
            stiffness: part.number("Spring Coefficient")?,
            damping: part.number("Damping Coefficient")?,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReducedSpec {
    pub spindle: Spindle,
    pub upright: Upright,
    pub upper: Arm,
    pub lower: Arm,
    /// Tie rod ends in chassis, upright order.
    pub tierod: [Vec3; 2],
    pub shock: Shock,
    /// Inertia of each axle shaft in kg·m².
    pub axle_inertia: f64,
    /// Camber angle in radians.
    pub camber: f64,
    /// Toe angle in radians.
    pub toe: f64,
}

impl ReducedSpec {
    /// Parse a Chrono DoubleWishboneReduced suspension with a linear shock.
    pub fn from_json(text: &str) -> Option<Self> {
        let part = Object::parse_nested(text)?;
        if part.part()? != ("Suspension", "DoubleWishboneReduced") {
            return None;
        }
        let upright = part.object("Upright")?;
        let tierod = part.object("Tierod")?;
        let spec = Self {
            spindle: Spindle::from_object(part.object("Spindle")?)?,
            upright: Upright {
                mass: upright.number("Mass")?,
                com: upright.vector("COM")?,
                inertia: upright.vector("Inertia")?,
                radius: upright.number("Radius")?,
            },
            upper: Arm::from_object(part.object("Upper Control Arm")?)?,
            lower: Arm::from_object(part.object("Lower Control Arm")?)?,
            tierod: [
                tierod.vector("Location Chassis")?,
                tierod.vector("Location Upright")?,
            ],
            shock: Shock::from_object(part.object("Shock")?)?,
            axle_inertia: part.object("Axle")?.number("Inertia")?,
            camber: part.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            toe: part.number_or("Toe Angle (deg)", 0.)?.to_radians(),
        };
        spec.valid().then_some(spec)
    }

    /// Check masses, geometry and linear shock parameters before assembly.
    pub fn valid(&self) -> bool {
        let u = self.upright;
        let shock = self.shock;
        self.spindle.valid()
            && u.com.is_finite()
            && self.camber.is_finite()
            && self.toe.is_finite()
            && self.upper.valid()
            && self.lower.valid()
            && positive(&[
                u.mass,
                u.radius,
                u.inertia.x,
                u.inertia.y,
                u.inertia.z,
                self.axle_inertia,
                (self.upper.upright - self.lower.upright).norm(),
                (self.tierod[0] - self.tierod[1]).norm(),
                (shock.chassis - shock.upright).norm(),
                shock.rest_length,
            ])
            && [shock.stiffness, shock.damping]
                .into_iter()
                .all(|v| v.is_finite() && v >= 0.)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRONT: &str = include_str!(
        "../../../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json"
    );
    const REAR: &str = include_str!(
        "../../../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json"
    );

    #[test]
    fn bundled_hmmwv_hardpoints_and_linear_shocks() {
        let front = ReducedSpec::from_json(FRONT).unwrap();
        assert_eq!(front.spindle.com, Vec3::new(-0.04, 0.91, -0.026));
        assert_eq!(front.upright.inertia, Vec3::new(5., 5., 5.));
        assert_eq!(front.upper.front, Vec3::new(-0.048, 0.446, 0.245));
        assert_eq!(front.lower.back, Vec3::new(-0.223, 0.307, 0.));
        assert_eq!(
            front.tierod,
            [
                Vec3::new(-0.25, 0.448, 0.054),
                Vec3::new(-0.176, 0.821, -0.016)
            ]
        );
        assert_eq!(front.shock.rest_length, 0.339);
        assert_eq!(front.shock.stiffness, 167062.);
        assert_eq!(front.shock.damping, 60068.);
        let rear = ReducedSpec::from_json(REAR).unwrap();
        assert_eq!(rear.axle_inertia, 0.4);
        assert_eq!(rear.lower.upright, Vec3::new(0.036, 0.787, -0.118));
        assert_eq!(rear.shock.chassis, Vec3::new(-0.104, 0.498, 0.323));
        assert_eq!(rear.shock.rest_length, 0.382);
        assert_eq!(rear.shock.stiffness, 369149.);
        assert_eq!(rear.shock.damping, 63921.);
    }

    #[test]
    fn optional_alignment_is_converted_to_radians() {
        let bare = FRONT
            .lines()
            .filter(|s| !s.contains("Angle (deg)"))
            .collect::<String>();
        let spec = ReducedSpec::from_json(&bare).unwrap();
        assert_eq!((spec.camber, spec.toe), (0., 0.));
        let aligned = bare.replacen('{', r#"{"Camber Angle (deg)":-2,"Toe Angle (deg)":1,"#, 1);
        let spec = ReducedSpec::from_json(&aligned).unwrap();
        assert_eq!(spec.camber, (-2_f64).to_radians());
        assert_eq!(spec.toe, 1_f64.to_radians());
    }

    #[test]
    fn rejects_unsupported_force_laws_and_invalid_geometry() {
        for key in [
            "Preload",
            "Maximum Length",
            "Minimum Length",
            "Degressivity Expansion",
            "Degressivity Compression",
            "Spring Curve Data",
            "Damping Curve Data",
            "Map Data",
            "Deformation",
        ] {
            let text = FRONT.replace("60068.000", &format!(r#"60068, "{key}": 1"#));
            assert!(ReducedSpec::from_json(&text).is_none(), "{key}");
        }
        for text in [
            FRONT.replace("DoubleWishboneReduced", "DoubleWishbone"),
            FRONT.replace("Location Chassis Back", "Back"),
            FRONT.replace("167062.000", "-1"),
            FRONT.replace("27.27", "0"),
            FRONT.replace("0.339", "0"),
        ] {
            assert!(ReducedSpec::from_json(&text).is_none(), "{text}");
        }
        let mut spec = ReducedSpec::from_json(REAR).unwrap();
        spec.tierod[1] = spec.tierod[0];
        assert!(!spec.valid());
        let mut spec = ReducedSpec::from_json(FRONT).unwrap();
        spec.upper.back = spec.upper.front;
        assert!(!spec.valid());
    }
}
