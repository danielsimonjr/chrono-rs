//! Parameters from SolidAxle::Create in suspension-local coordinates.
use super::link_frame;
use crate::{
    axle::{positive, LeafElement, Spindle, TierodSpec, Upright},
    math::Vec3,
    tsda::ForceLaw,
    vehicle_json::Object,
};

/// Upper or lower longitudinal link. The chassis joint is universal,
/// the axle joint spherical. Inertia is given in the link frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolidLink {
    pub body: Upright,
    pub chassis: Vec3,
    pub axle: Vec3,
}

/// The knuckle and longitudinal link data describe the left side.
/// The other connections are shared and retain their signed lateral positions.
#[derive(Clone, Debug, PartialEq)]
pub struct SolidSpec {
    pub spindle: Spindle,
    pub tube: Upright,
    pub knuckle: Upright,
    /// Lower and upper kingpin hardpoints.
    pub kingpin: [Vec3; 2],
    pub upper: SolidLink,
    pub lower: SolidLink,
    pub trackbar: TierodSpec,
    pub trackbar_axle: Vec3,
    pub trackbar_chassis: Vec3,
    pub tierod: TierodSpec,
    pub tierod_knuckle: Vec3,
    pub draglink: TierodSpec,
    pub draglink_chassis: Vec3,
    pub bell_crank: TierodSpec,
    pub bell_draglink: Vec3,
    pub bell_axle: Vec3,
    pub bell_tierod: Vec3,
    pub spring: LeafElement,
    pub shock: LeafElement,
    pub axle_inertia: f64,
    /// Wheel alignment in radians.
    pub camber: f64,
    pub toe: f64,
}

impl SolidLink {
    fn read(part: &Object) -> Option<Self> {
        if !part.only_keys(&[
            "Mass",
            "COM",
            "Inertia",
            "Radius",
            "Location Axle",
            "Location Chassis",
        ]) {
            return None;
        }
        Some(Self {
            body: Upright::from_object(part)?,
            chassis: part.vector("Location Chassis")?,
            axle: part.vector("Location Axle")?,
        })
    }
}

fn element(part: &Object) -> Option<LeafElement> {
    Some(LeafElement {
        chassis: part.vector("Location Chassis")?,
        axle: part.vector("Location Axle")?,
        law: ForceLaw::from_object(part)?,
    })
}

impl SolidSpec {
    /// Read a Chrono SolidAxle with rigid links, a trackbar and bell-crank steering.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        if part.part()? != ("Suspension", "SolidAxle")
            || (part.contains("Vehicle-Frame Inertia") && part.boolean("Vehicle-Frame Inertia")?)
        {
            return None;
        }
        let spindle = part.object("Spindle")?;
        let tube = part.object("Axle Tube")?;
        let knuckle = part.object("Knuckle")?;
        let bar = part.object("Trackbar")?;
        let rod = part.object("Tierod")?;
        let drag = part.object("Draglink")?;
        let bell = part.object("Bell Crank")?;
        if spindle.contains("Bushing Data")
            || !tube.only_keys(&["Mass", "Inertia", "COM", "Radius"])
            || !knuckle.only_keys(&[
                "Mass",
                "Inertia",
                "COM",
                "Radius",
                "Location Lower",
                "Location Upper",
            ])
            || !bar.only_keys(&[
                "Mass",
                "Inertia",
                "Radius",
                "Location Axle",
                "Location Chassis",
            ])
            || !rod.only_keys(&["Mass", "Inertia", "Radius", "Location Knuckle"])
            || !drag.only_keys(&[
                "Mass",
                "Inertia",
                "Radius",
                "Location Chassis",
                "Location Bell Crank",
            ])
            || !bell.only_keys(&[
                "Mass",
                "Inertia",
                "Radius",
                "Location Tierod",
                "Location Axle",
            ])
        {
            return None;
        }
        let spec = Self {
            spindle: Spindle::from_object(spindle)?,
            tube: Upright::from_object(tube)?,
            knuckle: Upright::from_object(knuckle)?,
            kingpin: [
                knuckle.vector("Location Lower")?,
                knuckle.vector("Location Upper")?,
            ],
            upper: SolidLink::read(part.object("Upper Link")?)?,
            lower: SolidLink::read(part.object("Lower Link")?)?,
            trackbar: TierodSpec::from_object(bar)?,
            trackbar_axle: bar.vector("Location Axle")?,
            trackbar_chassis: bar.vector("Location Chassis")?,
            tierod: TierodSpec::from_object(rod)?,
            tierod_knuckle: rod.vector("Location Knuckle")?,
            draglink: TierodSpec::from_object(drag)?,
            draglink_chassis: drag.vector("Location Chassis")?,
            bell_crank: TierodSpec::from_object(bell)?,
            bell_draglink: drag.vector("Location Bell Crank")?,
            bell_axle: bell.vector("Location Axle")?,
            bell_tierod: bell.vector("Location Tierod")?,
            spring: element(part.object("Spring")?)?,
            shock: element(part.object("Shock")?)?,
            axle_inertia: part.object("Axle")?.number("Inertia")?,
            camber: part.number_or("Camber Angle (deg)", 0.)?.to_radians(),
            toe: part.number_or("Toe Angle (deg)", 0.)?.to_radians(),
        };
        spec.valid().then_some(spec)
    }

    pub fn valid(&self) -> bool {
        let [low, high] = self.kingpin;
        let bar = self.trackbar_chassis - self.trackbar_axle;
        self.spindle.valid()
            && self.knuckle.valid()
            && self.tube.valid()
            && self.upper.body.valid()
            && self.lower.body.valid()
            && self.trackbar.valid()
            && self.tierod.valid()
            && self.draglink.valid()
            && self.bell_crank.valid()
            && self.toe.is_finite()
            && self.camber.is_finite()
            && positive(&[self.axle_inertia, 2. * self.tierod_knuckle.y])
            && self.tierod_knuckle.is_finite()
            && bar.norm().is_normal()
            && bar.y.is_normal()
            && link_frame(low, high, self.spindle.com).is_some()
            && link_frame(self.upper.axle, self.upper.chassis, self.lower.axle).is_some()
            && link_frame(self.lower.chassis, self.lower.axle, self.upper.axle).is_some()
            && link_frame(self.bell_draglink, self.draglink_chassis, self.lower.axle).is_some()
            && link_frame(self.bell_draglink, self.bell_tierod, self.bell_axle).is_some()
            && [&self.spring, &self.shock]
                .iter()
                .all(|e| (e.chassis - e.axle).norm().is_normal() && e.law.valid())
    }
}
