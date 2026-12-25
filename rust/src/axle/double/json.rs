//! Chrono DoubleWishbone::Create. The upright and both arms take moments
//! and products of inertia in their own centroidal frames, or in the
//! chassis frame with "Vehicle-Frame Inertia". Left-side hardpoints are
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
    /// Products of inertia (Ixy, Ixz, Iyz) of the upright in kg·m².
    pub upright_products: Vec3,
    /// Moments and products of the upright and arms are in the chassis
    /// frame (ChPart::TransformInertiaMatrix) instead of the body frames.
    pub vehicle_frame_inertia: bool,
    pub upper: ControlArm,
    pub lower: ControlArm,
    /// Inboard and outboard tie rod endpoints.
    pub tierod: [Vec3; 2],
    /// Omit for a massless distance constraint.
    pub tierod_body: Option<TierodSpec>,
    /// The "Bushing Data" of a tie rod body (DoubleWishbone::getTierodBushingData): both tie rod joints are bushings.
    pub tierod_bushing: Option<PivotSpec>,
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
    /// Products of inertia (Ixy, Ixz, Iyz) in kg·m². Only DoubleWishbone
    /// reads them; the other suspensions sharing the arm require zero.
    pub products: Vec3,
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
    /// The linear "DOF" stiffness (N/m) and damping (N·s/m) of ReadBushingDataJSON. A revolute bushing does not use
    /// them; DoubleWishbone::getLCABushingData reports them.
    pub linear_dof: [f64; 2],
}

impl PivotSpec {
    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        // ReadBushingDataJSON reads all four DOF values. ChJoint::CreateBushing
        // overrides just the (5,5) entries for a revolute joint.
        let (k, c, linear_dof) = if part.contains("DOF") {
            let dof = part.object("DOF")?;
            (
                dof.number("Stiffness Rotational")?,
                dof.number("Damping Rotational")?,
                [
                    dof.number("Stiffness Linear")?,
                    dof.number("Damping Linear")?,
                ],
            )
        } else {
            (0., 0., [0.; 2])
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
            linear_dof,
        })
    }

    pub(crate) fn valid(self) -> bool {
        self.stiffness
            .into_iter()
            .chain(self.damping)
            .chain(self.linear_dof)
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

/// Moments and products (Ixy, Ixz, Iyz) of a centroidal inertia in kg·m².
pub(in crate::axle) fn moments_and_products(part: &Object) -> Option<(Vec3, Vec3)> {
    if part.contains("Inertia") {
        if part.contains("Products of Inertia") || part.contains("Moments of Inertia") {
            return None;
        }
        return Some((part.vector("Inertia")?, Vec3::ZERO));
    }
    Some((
        part.vector("Moments of Inertia")?,
        part.vector("Products of Inertia")?,
    ))
}

/// ChMatrix33(moments, products): the symmetric tensor with the products
/// as the off-diagonal entries.
pub(in crate::axle) fn tensor(moments: Vec3, products: Vec3) -> [[f64; 3]; 3] {
    let (d, p) = (moments, products);
    [[d.x, p.x, p.y], [p.x, d.y, p.z], [p.y, p.z, d.z]]
}

fn valid_body(mass: f64, com: Vec3, inertia: Vec3, radius: f64) -> bool {
    com.is_finite() && positive(&[mass, radius, inertia.x, inertia.y, inertia.z])
}

/// Positive moments and a positive definite tensor.
pub(in crate::axle) fn valid_tensor(moments: Vec3, products: Vec3) -> bool {
    products.is_finite()
        && (products == Vec3::ZERO
            || crate::dense::Cholesky::new(tensor(moments, products).as_flattened()).is_ok())
}

impl TierodSpec {
    /// The tie rod of DoubleWishbone, MacPhersonStrut, MultiLink, SingleWishbone and HendricksonPRIMAXX::Create: a body
    /// when the object has "Mass" (then "Inertia" and "Radius" are required), with its optional "Bushing Data", or a
    /// distance constraint (None, None), whose bushing data the classes do not read.
    pub(in crate::axle) fn body_from_object(
        part: &Object,
    ) -> Option<(Option<Self>, Option<PivotSpec>)> {
        if !part.only_keys(&[
            "Mass",
            "Radius",
            "Inertia",
            "Bushing Data",
            "Location Chassis",
            "Location Upright",
            "Location Knuckle",
        ]) {
            return None;
        }
        if !part.contains("Mass") {
            return Some((None, None));
        }
        let bushing = if part.contains("Bushing Data") {
            Some(PivotSpec::from_object(part.object("Bushing Data")?)?)
        } else {
            None
        };
        Some((Some(Self::from_object(part)?), bushing))
    }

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

    /// A tie rod body (UseTierodBodies): a positive mass and inertia. Its radius sizes the visualization cylinder
    /// only, and a zero radius is accepted as in C++ (BMW_E90_MacPhersonStrut has one).
    pub(in crate::axle) fn valid_body(self) -> bool {
        positive(&[self.mass, self.inertia.x, self.inertia.y, self.inertia.z])
            && self.radius.is_finite()
            && self.radius >= 0.
    }
}

impl Upright {
    /// An upright with diagonal inertia.
    pub(in crate::axle) fn from_object(part: &Object) -> Option<Self> {
        let (upright, products) = Self::with_products(part)?;
        (products == Vec3::ZERO).then_some(upright)
    }

    /// An upright and its products of inertia.
    pub(in crate::axle) fn with_products(part: &Object) -> Option<(Self, Vec3)> {
        if part.contains("Bushing Data") {
            return None;
        }
        let (inertia, products) = moments_and_products(part)?;
        let upright = Self {
            mass: part.number("Mass")?,
            com: part.vector("COM")?,
            inertia,
            radius: part.number("Radius")?,
        };
        Some((upright, products))
    }

    pub(in crate::axle) fn valid(self) -> bool {
        valid_body(self.mass, self.com, self.inertia, self.radius)
    }
}

impl ControlArm {
    pub(in crate::axle) fn from_object(part: &Object) -> Option<Self> {
        let (inertia, products) = moments_and_products(part)?;
        Some(Self {
            mass: part.number("Mass")?,
            com: part.vector("COM")?,
            inertia,
            products,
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
            && valid_tensor(self.inertia, self.products)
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
        if part.part()? != ("Suspension", "DoubleWishbone") {
            return None;
        }
        let vehicle_frame_inertia = if part.contains("Vehicle-Frame Inertia") {
            part.boolean("Vehicle-Frame Inertia")?
        } else {
            false
        };
        let spindle = part.object("Spindle")?;
        let upright = part.object("Upright")?;
        let tierod = part.object("Tierod")?;
        if spindle.contains("Bushing Data") {
            return None;
        }
        // DoubleWishbone::Create builds tie rod bodies when "Mass" is present, and then requires "Inertia" and
        // "Radius"; it reads the tie rod "Bushing Data" only then.
        let (tierod_body, tierod_bushing) = TierodSpec::body_from_object(tierod)?;
        let (upright, upright_products) = Upright::with_products(upright)?;
        let spec = Self {
            spindle: Spindle::from_object(spindle)?,
            upright,
            upright_products,
            vehicle_frame_inertia,
            upper: ControlArm::from_object(part.object("Upper Control Arm")?)?,
            lower: ControlArm::from_object(part.object("Lower Control Arm")?)?,
            tierod_body,
            tierod_bushing,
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
            && valid_tensor(self.upright.inertia, self.upright_products)
            && self.tierod_body.is_none_or(TierodSpec::valid_body)
            && self.tierod_bushing.is_none_or(PivotSpec::valid)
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
            linear_dof: [0.; 2],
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

    /// DoubleWishbone::Create reads "Products of Inertia" of the upright and
    /// both arms and the "Vehicle-Frame Inertia" flag. A tie rod body needs
    /// "Mass"; a "Radius" alone is ignored.
    #[test]
    fn products_of_inertia_and_the_vehicle_frame_flag() {
        let products = FRONT.replace("[ 0, 0, 0 ]", "[ 0.005, -0.004, 0.003 ]");
        let spec = DoubleSpec::from_json(&products).unwrap();
        let p = Vec3::new(0.005, -0.004, 0.003);
        assert_eq!(
            [
                spec.upright_products,
                spec.upper.products,
                spec.lower.products
            ],
            [p; 3]
        );
        assert!(!spec.vehicle_frame_inertia);
        let flag = FRONT.replace("false", "true");
        assert!(DoubleSpec::from_json(&flag).unwrap().vehicle_frame_inertia);
        let radius = FRONT.replace(r#""Tierod": {"#, r#""Tierod": {"Radius":0.02,"#);
        assert!(DoubleSpec::from_json(&radius)
            .unwrap()
            .tierod_body
            .is_none());
        // Suspensions that read a diagonal "Inertia" refuse arm products.
        let plain = DoubleSpec::from_json(FRONT).unwrap();
        assert_eq!(plain.upper.products, Vec3::ZERO);
    }

    #[test]
    fn rejects_unsupported_options_and_degenerate_geometry() {
        for text in [
            FRONT.replace("DoubleWishbone", "DoubleWishboneReduced"),
            FRONT.replace("false", "0"),
            // Indefinite tensors of the upright and of an arm.
            FRONT.replacen("[ 0, 0, 0 ]", "[ 0.2, 0, 0 ]", 1),
            FRONT.replace("[ 0, 0, 0 ]", "[ 0, 0, 0.1 ]"),
            FRONT.replacen("[ 0, 0, 0 ]", "[ 0, 0, NaN ]", 1),
            FRONT.replace(r#""Tierod": {"#, r#""Tierod": {"Mass":1,"#),
            FRONT.replace(
                r#""Lower Control Arm": {"#,
                r#""Lower Control Arm": {"Bushing Data":{},"#,
            ),
            BUSHINGS.replace(r#""Tierod": {"#, r#""Tierod": {"Bushing Data":{},"#),
            BUSHINGS.replace(
                r#""Tierod": {"#,
                r#""Tierod": {"Bushing Data":{"Stiffness Linear":-1,"Damping Linear":1,"Stiffness Rotational":1,"Damping Rotational":1},"#,
            ),
            BUSHINGS.replace(r#""Upright": {"#, r#""Upright": {"Bushing Data":{},"#),
            BUSHINGS.replace("7e7", "-1"),
            BUSHINGS.replace(r#""Mass": 6,"#, r#""Mass": -1,"#),
            BUSHINGS.replace(r#""DOF": {"#, r#""DOF": 1,"unused":{"#),
            FRONT.replace("5.813", "-1"),
            FRONT.replace("0.15,", "0.31,"),
            FRONT.replace("Damping Coefficient", "Map Data"),
        ] {
            assert!(DoubleSpec::from_json(&text).is_none(), "{text}");
        }
        // ReadBushingDataJSON (ChUtilsJSON.cpp:111-129) does not read a "Type": the template chooses the joint.
        let typed = BUSHINGS.replace(
            r#""Bushing Data": {"#,
            r#""Bushing Data": {"Type":"Spherical","#,
        );
        assert_ne!(typed, BUSHINGS);
        assert_eq!(
            DoubleSpec::from_json(&typed),
            DoubleSpec::from_json(BUSHINGS)
        );
        let mut spec = DoubleSpec::from_json(FRONT).unwrap();
        spec.lower.points.back = spec.lower.points.front;
        assert!(!spec.valid());
        let mut spec = DoubleSpec::from_json(FRONT).unwrap();
        spec.spring.arm = spec.spring.chassis;
        assert!(!spec.valid());
    }
}
