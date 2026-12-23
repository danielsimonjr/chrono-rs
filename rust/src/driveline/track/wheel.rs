//! ChDoubleTrackWheel and ChSingleTrackWheel: wheel placement, the contact
//! cylinders of Construct and the JSON reader (DoubleTrackWheel and
//! SingleTrackWheel). Lengths are in metres, mass in kg and inertia in kg·m².
//!
//! The wheel turns about its Y axis. A single wheel has one cylinder of the full
//! width. A double wheel has two cylinders of width `(width - gap) / 2`, centred
//! `(width + gap) / 4` either side of the mid plane, which leaves the gap for the
//! guide pins of the track shoes. A cylinder axis is the Z axis of its frame, and
//! each frame is rotated a quarter turn about X so that the axis lies on the wheel
//! Y axis.
use crate::{
    chassis::contact_material as material,
    math::{Frame, Quat, Vec3},
    physics::Material,
    vehicle_json::Object,
};
use core::f64::consts::FRAC_PI_2;

/// A cylindrical collision shape. The axis is the Z axis of `frame`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelCylinder {
    pub frame: Frame,
    pub radius: f64,
    /// Full length along the axis in m.
    pub height: f64,
}

/// Placement of a track wheel in world axes.
#[derive(Clone, Debug, PartialEq)]
pub struct WheelPose {
    /// Wheel body frame.
    pub wheel: Frame,
    /// Revolute joint to the carrier: the wheel frame turned a quarter turn about X.
    pub joint: Frame,
    /// Contact cylinders in world axes.
    pub cylinders: Vec<WheelCylinder>,
}

/// Parameters of a track wheel.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackWheel {
    /// A double wheel has a central gap.
    pub double: bool,
    pub radius: f64,
    pub width: f64,
    /// Gap between the two rims of a double wheel. A single wheel has zero.
    pub gap: f64,
    pub mass: f64,
    pub inertia: Vec3,
    pub material: Material,
}

impl TrackWheel {
    /// `GetTemplateName` of ChDoubleTrackWheel and ChSingleTrackWheel.
    pub fn template_name(&self) -> &'static str {
        if self.double {
            "DoubleTrackWheel"
        } else {
            "SingleTrackWheel"
        }
    }

    pub fn valid(&self) -> bool {
        let positive = |v: f64| v.is_finite() && v > 0.;
        positive(self.radius)
            && positive(self.width)
            && positive(self.mass)
            && self.gap.is_finite()
            && self.gap >= 0.
            && (self.double || self.gap == 0.)
            && (!self.double || self.gap < self.width)
            && [self.inertia.x, self.inertia.y, self.inertia.z]
                .into_iter()
                .all(positive)
            && self.material.valid()
    }

    /// The cylinders added by Construct, in the wheel frame.
    pub fn local_cylinders(&self) -> Option<Vec<WheelCylinder>> {
        if !self.valid() {
            return None;
        }
        let turn = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        let shape = |y: f64, height: f64| WheelCylinder {
            frame: Frame::new(Vec3::new(0., y, 0.), turn),
            radius: self.radius,
            height,
        };
        Some(if self.double {
            let height = 0.5 * (self.width - self.gap);
            let offset = 0.25 * (self.width + self.gap);
            vec![shape(offset, height), shape(-offset, height)]
        } else {
            vec![shape(0., self.width)]
        })
    }

    /// Place a wheel at `location` in the chassis frame, as ChTrackWheel::Initialize
    /// does. `None` for invalid parameters, a non-finite location or a chassis
    /// frame that is not finite and normalised.
    pub fn pose(&self, chassis: Frame, location: Vec3) -> Option<WheelPose> {
        if !location.is_finite()
            || !chassis.position.is_finite()
            || !chassis.rotation.is_finite()
            || (chassis.rotation.norm() - 1.).abs() > 1e-10
        {
            return None;
        }
        let local = self.local_cylinders()?;
        let wheel = Frame::new(
            chassis.position + chassis.rotation.rotate(location),
            chassis.rotation,
        );
        let joint = Frame::new(
            wheel.position,
            wheel.rotation * Quat::from_axis_angle(Vec3::X, FRAC_PI_2),
        );
        let cylinders = local
            .into_iter()
            .map(|c| WheelCylinder {
                frame: Frame::new(
                    wheel.transform_point(c.frame.position),
                    wheel.rotation * c.frame.rotation,
                ),
                ..c
            })
            .collect();
        Some(WheelPose {
            wheel,
            joint,
            cylinders,
        })
    }

    /// Read a Chrono DoubleTrackWheel or SingleTrackWheel description. The
    /// visualisation mesh is not read.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_suspension(text)?;
        let double = match fields.part()? {
            ("TrackWheel", "DoubleTrackWheel") => true,
            ("TrackWheel", "SingleTrackWheel") => false,
            _ => return None,
        };
        let wheel = fields.object("Wheel")?;
        let result = Self {
            double,
            radius: wheel.number("Radius")?,
            width: wheel.number("Width")?,
            gap: if double { wheel.number("Gap")? } else { 0. },
            mass: wheel.number("Mass")?,
            inertia: wheel.vector("Inertia")?,
            material: material(fields.object("Contact Material")?)?,
        };
        result.valid().then_some(result)
    }
}
