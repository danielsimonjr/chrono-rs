//! MultiLink::Create, with diagonal centroidal inertias and tie rods that are distance constraints or bodies.
use super::{MultiLinkRod, MultiLinkSpec};
use crate::{
    axle::{positive, ControlArm, Element, PivotSpec, Spindle, TierodSpec, Upright},
    math::Vec3,
    tsda::ForceLaw,
    vehicle_json::Object,
};

fn element(part: &Object) -> Option<Element> {
    Some(Element {
        chassis: part.vector("Location Chassis")?,
        arm: part.vector("Location Link")?,
        law: ForceLaw::from_object(part)?,
    })
}

impl MultiLinkRod {
    fn from_object(part: &Object) -> Option<Self> {
        Some(Self {
            mass: part.number("Mass")?,
            com: part.vector("COM")?,
            inertia: part.vector("Inertia")?,
            radius: part.number("Radius")?,
            chassis: part.vector("Location Chassis")?,
            upright: part.vector("Location Upright")?,
            axis_chassis: part.vector("Universal Joint Axis Chassis")?,
            axis_link: part.vector("Universal Joint Axis Link")?,
        })
    }

    fn valid(self, reference: Vec3) -> bool {
        let normal = (self.upright - reference).cross(self.chassis - reference);
        let lengths = [
            normal.norm(),
            (self.chassis - self.upright).norm(),
            self.axis_chassis.norm(),
            self.axis_link.norm(),
        ];
        // The bundled lateral directions are rounded to six decimal places.
        let alignment = self
            .axis_chassis
            .normalized()
            .dot(self.axis_link.normalized());
        self.com.is_finite()
            && positive(&[
                self.mass,
                self.radius,
                self.inertia.x,
                self.inertia.y,
                self.inertia.z,
            ])
            && lengths.into_iter().all(f64::is_normal)
            && alignment.abs() <= 1e-6
    }
}

impl MultiLinkSpec {
    /// Parse Chrono's MultiLink suspension with rigid pivots and distance tie rods.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(root: &Object) -> Option<Self> {
        if root.part()? != ("Suspension", "MultiLink")
            || (root.contains("Vehicle-Frame Inertia") && root.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let spindle = root.object("Spindle")?;
        let upright = root.object("Upright")?;
        let upper = root.object("Upper Arm")?;
        let lateral = root.object("Lateral")?;
        let trailing = root.object("Trailing Link")?;
        let tierod = root.object("Tierod")?;
        // MultiLink::Create reads the "Bushing Data" of a tie rod body only.
        let (tierod_body, tierod_bushing) = TierodSpec::body_from_object(tierod)?;
        if [spindle, upright, upper, lateral, trailing]
            .iter()
            .any(|part| part.contains("Bushing Data") || part.contains("Products of Inertia"))
        {
            return None;
        }
        let spec = Self {
            spindle: Spindle::from_object(spindle)?,
            upright: Upright::from_object(upright)?,
            // Chrono reads diagonal "Inertia" here.
            upper: ControlArm::from_object(upper).filter(|a| a.products == Vec3::ZERO)?,
            lateral: MultiLinkRod::from_object(lateral)?,
            trailing: MultiLinkRod::from_object(trailing)?,
            tierod: [
                tierod.vector("Location Chassis")?,
                tierod.vector("Location Upright")?,
            ],
            tierod_body,
            tierod_bushing,
            spring: element(root.object("Spring")?)?,
            shock: element(root.object("Shock")?)?,
            axle_inertia: root.object("Axle")?.number("Inertia")?,
            camber: root.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            toe: root.number_or("Toe Angle (deg)", 0.)?.to_radians(),
            compiled_quirks: false,
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        self.spindle.valid()
            && self.upright.valid()
            && self.upper.bushing.is_none()
            && self.upper.valid()
            && self.tierod_body.is_none_or(TierodSpec::valid_body)
            && self.tierod_bushing.is_none_or(PivotSpec::valid)
            && self.lateral.valid(self.trailing.upright)
            && self.trailing.valid(self.spring.arm)
            && self.spring.valid()
            && self.shock.valid()
            && self.camber.is_finite()
            && self.toe.is_finite()
            && positive(&[
                self.axle_inertia,
                (self.tierod[0] - self.tierod[1]).norm(),
                (self.upper.points.upright - self.lateral.upright).norm(),
                (self.upper.points.upright - self.trailing.upright).norm(),
            ])
    }
}
