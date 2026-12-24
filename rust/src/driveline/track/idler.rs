//! ChDistanceIdler and ChTranslationalIdler: carrier placement, the distance
//! tensioner ramp and the translational tensioner force, with their JSON
//! readers (DistanceIdler and TranslationalIdler). Coordinates are in metres,
//! force in N and time in s.
//!
//! The carrier frame has the orientation of the idler reference frame. A
//! distance idler turns on a revolute pin and its linear actuator extends from
//! its assembled length to `distance` in `time`. A translational idler slides
//! on a prismatic joint, pitched by `pitch_angle` from the idler X axis, against
//! a spring-damper tensioner of force `preload - k (length - free) - c rate`.
use super::damper::RateLaw;
use crate::{
    math::{Frame, Quat, Vec3},
    vehicle_json::Object,
};
use core::f64::consts::FRAC_PI_2;

/// The tensioner of an idler.
#[derive(Clone, Debug, PartialEq)]
pub enum Tensioner {
    /// A linear actuator between a point of the last suspension arm and a point
    /// of the carrier.
    Distance {
        carrier: Vec3,
        arm: Vec3,
        /// Time to reach the final distance in s.
        time: f64,
        /// Final distance between the two points in m.
        distance: f64,
    },
    /// A spring-damper from a chassis point to a carrier point.
    Spring {
        chassis: Vec3,
        carrier: Vec3,
        free_length: f64,
        preload: f64,
        spring: RateLaw,
        damper: RateLaw,
    },
}

/// Parameters of one idler, in the idler reference frame.
#[derive(Clone, Debug, PartialEq)]
pub struct Idler {
    pub carrier_mass: f64,
    pub carrier_inertia: Vec3,
    pub carrier_vis_radius: f64,
    /// Pitch of the prismatic axis in rad. Only a translational idler uses it.
    pub pitch_angle: f64,
    pub carrier_com: Vec3,
    pub carrier_wheel: Vec3,
    pub carrier_chassis: Vec3,
    pub tensioner: Tensioner,
}

/// Placement of an idler in world axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarrierPose {
    /// Carrier body: at its centre of mass, with the idler orientation.
    pub carrier: Frame,
    /// Idler wheel centre.
    pub wheel: Vec3,
    /// Pin or sliding reference on the chassis, with the joint orientation.
    pub joint: Frame,
    /// Tensioner end points: arm and carrier for a distance idler, chassis and
    /// carrier for a translational idler.
    pub tensioner: [Vec3; 2],
}

impl CarrierPose {
    /// Distance between the tensioner end points in m.
    pub fn tensioner_length(&self) -> f64 {
        (self.tensioner[1] - self.tensioner[0]).norm()
    }
}

impl Idler {
    /// `GetTemplateName` of ChTranslationalIdler and ChDistanceIdler.
    pub fn template_name(&self) -> &'static str {
        match self.tensioner {
            Tensioner::Spring { .. } => "TranslationalIdler",
            Tensioner::Distance { .. } => "DistanceIdler",
        }
    }

    pub fn valid(&self) -> bool {
        let tensioner = match &self.tensioner {
            Tensioner::Distance {
                carrier,
                arm,
                time,
                distance,
            } => {
                carrier.is_finite()
                    && arm.is_finite()
                    && time.is_finite()
                    && *time > 0.
                    && distance.is_finite()
                    && *distance > 0.
            }
            Tensioner::Spring {
                chassis,
                carrier,
                free_length,
                preload,
                spring,
                damper,
            } => {
                chassis.is_finite()
                    && carrier.is_finite()
                    && free_length.is_finite()
                    && *free_length >= 0.
                    && preload.is_finite()
                    && spring.valid()
                    && damper.valid()
            }
        };
        tensioner
            && self.carrier_mass.is_finite()
            && self.carrier_mass > 0.
            && self.carrier_inertia.is_finite()
            && self.carrier_vis_radius.is_finite()
            && self.carrier_vis_radius >= 0.
            && self.pitch_angle.is_finite()
            && self.carrier_com.is_finite()
            && self.carrier_wheel.is_finite()
            && self.carrier_chassis.is_finite()
    }

    /// Place the carrier of an idler at `location` in the chassis frame.
    pub fn carrier_pose(&self, chassis: Frame, location: Vec3) -> Option<CarrierPose> {
        if !self.valid()
            || !location.is_finite()
            || !chassis.position.is_finite()
            || !chassis.rotation.is_finite()
            || (chassis.rotation.norm() - 1.).abs() > 1e-10
        {
            return None;
        }
        let to_abs = Frame::new(
            chassis.position + chassis.rotation.rotate(location),
            chassis.rotation,
        );
        let point = |p: Vec3| to_abs.transform_point(p);
        let (axis, ends) = match &self.tensioner {
            Tensioner::Distance { carrier, arm, .. } => (
                Quat::from_axis_angle(Vec3::X, FRAC_PI_2),
                [point(*arm), point(*carrier)],
            ),
            Tensioner::Spring {
                chassis, carrier, ..
            } => (
                Quat::from_axis_angle(Vec3::Y, FRAC_PI_2 + self.pitch_angle),
                [point(*chassis), point(*carrier)],
            ),
        };
        Some(CarrierPose {
            carrier: Frame::new(point(self.carrier_com), to_abs.rotation),
            wheel: point(self.carrier_wheel),
            joint: Frame::new(point(self.carrier_chassis), to_abs.rotation * axis),
            tensioner: ends,
        })
    }

    /// Target distance of a distance tensioner at time `t`, ramping linearly from
    /// `initial` (the assembled length) to the final distance, as
    /// DistanceIdlerFunction does. `None` for a spring tensioner.
    pub fn actuator_distance(&self, initial: f64, t: f64) -> Option<f64> {
        let Tensioner::Distance { time, distance, .. } = self.tensioner else {
            return None;
        };
        Some(if t < time {
            initial + (distance - initial) * (t / time)
        } else {
            distance
        })
    }

    /// Force of a spring tensioner at a length and a rate of length, in N.
    /// Positive force pushes the end points apart. `None` for a distance tensioner.
    pub fn tension(&self, length: f64, rate: f64) -> Option<f64> {
        let Tensioner::Spring {
            free_length,
            preload,
            spring,
            damper,
            ..
        } = &self.tensioner
        else {
            return None;
        };
        Some(preload - spring.at(length - free_length) - damper.at(rate))
    }

    /// Read a Chrono DistanceIdler or TranslationalIdler description. The idler
    /// wheel file name is not read.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_suspension(text)?;
        let distance = match fields.part()? {
            ("Idler", "DistanceIdler") => true,
            ("Idler", "TranslationalIdler") => false,
            _ => return None,
        };
        let carrier = fields.object("Carrier")?;
        let tensioner = fields.object("Tensioner")?;
        let tensioner = if distance {
            Tensioner::Distance {
                carrier: tensioner.vector("Location Carrier")?,
                arm: tensioner.vector("Location Arm")?,
                time: tensioner.number("Extension time")?,
                distance: tensioner.number("Extension distance")?,
            }
        } else {
            // A linear pair needs both coefficients, and a table pair both tables.
            let (spring, damper) = if tensioner.contains("Spring Coefficient") {
                (
                    RateLaw::Linear(tensioner.number("Spring Coefficient")?),
                    RateLaw::Linear(tensioner.number("Damping Coefficient")?),
                )
            } else {
                (
                    RateLaw::Curve(tensioner.pairs("Spring Curve Data")?.to_vec()),
                    RateLaw::Curve(tensioner.pairs("Damper Curve Data")?.to_vec()),
                )
            };
            Tensioner::Spring {
                chassis: tensioner.vector("Location Chassis")?,
                carrier: tensioner.vector("Location Carrier")?,
                free_length: tensioner.number("Free Length")?,
                preload: tensioner.number("Preload")?,
                spring,
                damper,
            }
        };
        let idler = Self {
            carrier_mass: carrier.number("Mass")?,
            carrier_inertia: carrier.vector("Inertia")?,
            carrier_vis_radius: carrier.number("Visualization Radius")?,
            pitch_angle: carrier.number("Pitch Angle")?,
            carrier_com: carrier.vector("COM")?,
            carrier_wheel: carrier.vector("Location Wheel")?,
            carrier_chassis: carrier.vector("Location Chassis")?,
            tensioner,
        };
        idler.valid().then_some(idler)
    }
}
