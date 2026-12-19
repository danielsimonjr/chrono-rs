//! Chrono DoubleWishbone::Create with diagonal inertia in each
//! body's centroidal frame. Left-side hardpoints are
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
    /// Omit for a massless distance constraint.
    pub tierod_body: Option<TierodSpec>,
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
    /// Omit for a rigid revolute joint.
    pub bushing: Option<PivotSpec>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TierodSpec {
    pub mass: f64,
    pub inertia: Vec3,
    pub radius: f64,
}

/// Revolute bushing coefficients in joint coordinates. Entries apply to
/// translations (XYZ), transverse rotations (XY), and pivot rotation (Z).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PivotSpec {
    pub stiffness: [f64; 3],
    pub damping: [f64; 3],
}

impl PivotSpec {
    fn from_object(part: &Object) -> Option<Self> {
        if part.contains("Type") && part.string("Type")? != "Revolute" {
            return None;
        }
        // ReadBushingDataJSON reads all four DOF values. ChJoint::CreateBushing
        // overrides just the (5,5) entries for a revolute joint.
        let (k, c) = if part.contains("DOF") {
            let dof = part.object("DOF")?;
            dof.number("Stiffness Linear")?;
            dof.number("Damping Linear")?;
            (
                dof.number("Stiffness Rotational")?,
                dof.number("Damping Rotational")?,
            )
        } else {
            (0., 0.)
        };
        Some(Self {
            stiffness: [
                part.number("Stiffness Linear")?,
                part.number("Stiffness Rotational")?,
                k,
            ],
            damping: [
                part.number("Damping Linear")?,
                part.number("Damping Rotational")?,
                c,
            ],
        })
    }

    fn valid(self) -> bool {
        self.stiffness
            .into_iter()
            .chain(self.damping)
            .all(|v| v.is_finite() && v >= 0.)
    }
}

/// Spring or damper connecting the chassis and lower control arm.
#[derive(Clone, Debug, PartialEq)]
pub struct Element {
    pub chassis: Vec3,
    pub arm: Vec3,
    pub law: ForceLaw,
}

fn diagonal(part: &Object) -> Option<Vec3> {
    if part.contains("Inertia") {
        if part.contains("Products of Inertia") || part.contains("Moments of Inertia") {
            return None;
        }
        return part.vector("Inertia");
    }
    if part.vector("Products of Inertia")? != Vec3::ZERO {
        return None;
    }
    part.vector("Moments of Inertia")
}

fn valid_body(mass: f64, com: Vec3, inertia: Vec3, radius: f64) -> bool {
    com.is_finite() && positive(&[mass, radius, inertia.x, inertia.y, inertia.z])
}

impl TierodSpec {
    pub(in crate::axle) fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            mass: part.number("Mass")?,
            inertia: part.vector("Inertia")?,
            radius: part.number("Radius")?,
        })
    }

    pub(in crate::axle) fn valid(self) -> bool {
        positive(&[
            self.mass,
            self.radius,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
        ])
    }
}

impl Upright {
    pub(in crate::axle) fn from_object(part: &Object) -> Option<Self> {
        if part.contains("Bushing Data") {
            return None;
        }
        Some(Self {
            mass: part.number("Mass")?,
            com: part.vector("COM")?,
            inertia: diagonal(part)?,
            radius: part.number("Radius")?,
        })
    }

    pub(in crate::axle) fn valid(self) -> bool {
        valid_body(self.mass, self.com, self.inertia, self.radius)
    }
}

impl ControlArm {
    pub(in crate::axle) fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            mass: part.number("Mass")?,
            com: part.vector("COM")?,
            inertia: diagonal(part)?,
            radius: part.number("Radius")?,
            points: Arm::from_object(part)?,
            bushing: if part.contains("Bushing Data") {
                Some(PivotSpec::from_object(part.object("Bushing Data")?)?)
            } else {
                None
            },
        })
    }

    pub(in crate::axle) fn valid(&self) -> bool {
        self.points.valid()
            && self.bushing.is_none_or(PivotSpec::valid)
            && valid_body(self.mass, self.com, self.inertia, self.radius)
    }
}

impl Element {
    pub(in crate::axle) fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            chassis: part.vector("Location Chassis")?,
            arm: part.vector("Location Arm")?,
            law: ForceLaw::from_object(part)?,
        })
    }

    pub(in crate::axle) fn valid(&self) -> bool {
        positive(&[(self.chassis - self.arm).norm()]) && self.law.valid()
    }
}

impl DoubleSpec {
    /// Parse a Chrono DoubleWishbone suspension. Only arm pivots may use bushings.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        if part.part()? != ("Suspension", "DoubleWishbone")
            || (part.contains("Vehicle-Frame Inertia") && part.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let spindle = part.object("Spindle")?;
        let upright = part.object("Upright")?;
        let tierod = part.object("Tierod")?;
        if [spindle, tierod].iter().any(|p| p.contains("Bushing Data")) {
            return None;
        }
        let tierod_body = if ["Mass", "Radius", "Inertia"]
            .iter()
            .any(|k| tierod.contains(k))
        {
            Some(TierodSpec::from_object(tierod)?)
        } else {
            None
        };
        let spec = Self {
            spindle: Spindle::from_object(spindle)?,
            upright: Upright::from_object(upright)?,
            upper: ControlArm::from_object(part.object("Upper Control Arm")?)?,
            lower: ControlArm::from_object(part.object("Lower Control Arm")?)?,
            tierod_body,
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
        self.spindle.valid()
            && self.upright.valid()
            && self.tierod_body.is_none_or(TierodSpec::valid)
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
        let plain = DoubleSpec::from_json(FRONT).unwrap();
        assert!(plain.tierod_body.is_none());
        assert!(plain.upper.bushing.is_none() && plain.lower.bushing.is_none());
    }

    const BUSHINGS: &str = suspension!("hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings");
    const ROD: TierodSpec = TierodSpec {
        mass: 6.,
        radius: 0.02,
        inertia: Vec3::new(0.05, 0.05, 0.5),
    };

    #[test]
    fn revolute_pivots_and_tierod_bodies() {
        let pivot = PivotSpec {
            stiffness: [7e7, 1e5, 0.],
            damping: [35000., 500., 0.],
        };
        for text in [
            BUSHINGS,
            suspension!("hmmwv/suspension/HMMWV_DoubleWishboneRear_bushings"),
        ] {
            let spec = DoubleSpec::from_json(text).unwrap();
            assert_eq!(spec.tierod_body, Some(ROD));
            assert_eq!(spec.upper.bushing, Some(pivot));
            assert_eq!(spec.lower.bushing, Some(pivot));
        }
        let data = Object::parse_suspension(
            r#"{
            "Stiffness Linear":7e7, "Damping Linear":35000,
            "Stiffness Rotational":1e5, "Damping Rotational":500
        }"#,
        )
        .unwrap();
        assert_eq!(PivotSpec::from_object(&data), Some(pivot));
        let custom = Object::parse_suspension(
            r#"{
            "Stiffness Linear":7e7, "Damping Linear":35000,
            "Stiffness Rotational":1e5, "Damping Rotational":500,
            "DOF":{"Stiffness Linear":10,"Damping Linear":1,
                   "Stiffness Rotational":22,"Damping Rotational":3}
        }"#,
        )
        .unwrap();
        let pivot = PivotSpec::from_object(&custom).unwrap();
        assert_eq!(pivot.stiffness, [7e7, 1e5, 22.]);
        assert_eq!(pivot.damping, [35000., 500., 3.]);
    }

    #[test]
    fn map_shock_samples_and_tierod_bodies() {
        for (text, force) in [
            (
                suspension!("hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock"),
                -7486.67,
            ),
            (
                suspension!("hmmwv/suspension/HMMWV_DoubleWishboneRear_mapShock"),
                -11675.1,
            ),
        ] {
            let spec = DoubleSpec::from_json(text).unwrap();
            assert_eq!(spec.tierod_body, Some(ROD));
            assert!(spec.upper.bushing.is_none() && spec.lower.bushing.is_none());
            assert!((spec.shock.law.force(0.361899, 0.333333) - force).abs() < 1e-8);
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
            BUSHINGS.replace(r#""Tierod": {"#, r#""Tierod": {"Bushing Data":{},"#),
            BUSHINGS.replace(r#""Upright": {"#, r#""Upright": {"Bushing Data":{},"#),
            BUSHINGS.replace(
                r#""Bushing Data": {"#,
                r#""Bushing Data": {"Type":"Spherical","#,
            ),
            BUSHINGS.replace("7e7", "-1"),
            BUSHINGS.replace(r#""Mass": 6,"#, r#""Mass": -1,"#),
            BUSHINGS.replace(r#""DOF": {"#, r#""DOF": 1,"unused":{"#),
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
