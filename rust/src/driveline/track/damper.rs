//! ChRotationalDamperSuspension and ChTranslationalDamperSuspension: trailing
//! arm placement, torsional spring and shock laws, and their JSON readers
//! (RotationalDamperSuspension and TranslationalDamperSuspension).
//! Coordinates are in metres and radians. Torque is in N·m, force in N.
//!
//! The arm lies along the line from the chassis pin to the wheel pin. Its
//! rotation about the suspension Y axis is the carrier angle. The torsional
//! spring gives `preload - k (angle - rest)`, and a curve replaces `k x` by an
//! interpolated table. A shock gives `-c v`, or minus a table of the rate.
use super::BushingData;
use crate::{
    functions::Interpolator,
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    vehicle_json::Object,
};
use core::f64::consts::FRAC_PI_2;

/// A linear coefficient or a table, evaluated at a displacement or a rate.
/// A table holds at least one point with distinct abscissas, in any order, and holds its
/// end values outside its range (ChFunctionInterp without extrapolation).
#[derive(Clone, Debug, PartialEq)]
pub enum RateLaw {
    Linear(f64),
    Curve(Vec<[f64; 2]>),
}

impl RateLaw {
    pub fn valid(&self) -> bool {
        match self {
            Self::Linear(c) => c.is_finite(),
            Self::Curve(points) => self.table().is_some() && !points.is_empty(),
        }
    }

    fn table(&self) -> Option<Interpolator> {
        match self {
            Self::Linear(_) => None,
            Self::Curve(points) => {
                Interpolator::new(points.iter().map(|&[x, y]| (x, y)).collect(), false)
            }
        }
    }

    /// The coefficient times `x`, or the table value at `x`.
    pub fn at(&self, x: f64) -> f64 {
        match self {
            Self::Linear(c) => c * x,
            Self::Curve(_) => self.table().map_or(f64::NAN, |table| table.sample(x)[0]),
        }
    }
}

/// The shock element of a damper suspension.
#[derive(Clone, Debug, PartialEq)]
pub enum Shock {
    /// A rotational damper between chassis and arm: torque `-law(rate)`.
    Rotational(RateLaw),
    /// A translational damper from a chassis point to an arm point: force
    /// `-law(rate)`. The points are in the suspension frame.
    Translational {
        chassis: Vec3,
        arm: Vec3,
        law: RateLaw,
    },
}

/// Parameters of one damper suspension, in the suspension frame.
#[derive(Clone, Debug, PartialEq)]
pub struct DamperSuspension {
    pub arm_mass: f64,
    /// Principal moments of the arm in kg·m².
    pub arm_inertia: Vec3,
    /// Radius used to draw the arm (GetArmVisRadius) in m.
    pub arm_radius: f64,
    /// Centre of mass of the arm.
    pub arm_com: Vec3,
    /// Pin between arm and chassis.
    pub arm_chassis: Vec3,
    /// Pin between arm and road wheel.
    pub arm_wheel: Vec3,
    /// Free angle of the torsional spring in rad.
    pub rest_angle: f64,
    /// Stiffness law of the torsional spring in N·m/rad.
    pub spring: RateLaw,
    /// Torque at the free angle in N·m.
    pub preload: f64,
    /// Optional damping of the torsional spring, in N·m·s/rad
    /// (translational suspension only).
    pub spring_damper: Option<f64>,
    pub shock: Shock,
    /// `getArmBushingData`: the bushing in place of the revolute joint between chassis and arm. The descriptions have
    /// none.
    pub arm_bushing: Option<BushingData>,
}

/// Placement of the arm for a given chassis and suspension location.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArmPose {
    /// Arm body frame: x along the pins, at the centre of mass.
    pub arm: Frame,
    /// World locations of the chassis and wheel pins.
    pub chassis_pin: Vec3,
    pub wheel_pin: Vec3,
    /// Frame of the revolute joint and the springs: z along the suspension Y axis.
    pub joint: Frame,
    /// World end points of a translational shock, chassis side first.
    pub shock: Option<[Vec3; 2]>,
}

impl ArmPose {
    /// Length of a translational shock in m, or zero.
    pub fn shock_length(&self) -> f64 {
        self.shock.map_or(0., |[c, a]| (a - c).norm())
    }
}

/// `ChTrackSuspension::ForceTorque`, the result of `ReportSuspensionForce` of an installed suspension. The shock
/// values are zero without a shock.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SuspensionForce {
    /// Torque of the torsional spring with its damper in N·m (`spring_ft`).
    pub spring_torque: f64,
    /// Angle of the torsional spring in rad (`spring_displ`) and its rate in rad/s (`spring_velocity`).
    pub spring_displacement: f64,
    pub spring_velocity: f64,
    /// Force in N of a translational shock, or torque in N·m of a rotational one (`shock_ft`).
    pub shock: f64,
    /// Length in m of a translational shock, or angle in rad of a rotational one (`shock_displ`), and its rate
    /// (`shock_velocity`).
    pub shock_displacement: f64,
    pub shock_velocity: f64,
}

/// The three torques and forces that ReportSuspensionForce sums.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DamperLoads {
    /// Torsional spring torque, plus the spring damper torque if present, in N·m.
    pub spring_torque: f64,
    /// Rotational shock torque in N·m, or the translational shock force in N.
    pub shock: f64,
}

impl DamperSuspension {
    /// `GetTemplateName` of ChTranslationalDamperSuspension and ChRotationalDamperSuspension.
    pub fn template_name(&self) -> &'static str {
        match self.shock {
            Shock::Translational { .. } => "TranslationalDamperSuspension",
            Shock::Rotational(_) => "RotationalDamperSuspension",
        }
    }

    pub fn valid(&self) -> bool {
        let points = [
            self.arm_com,
            self.arm_chassis,
            self.arm_wheel,
            self.arm_inertia,
        ];
        let shock_ok = match &self.shock {
            Shock::Rotational(law) => law.valid(),
            Shock::Translational { chassis, arm, law } => {
                chassis.is_finite() && arm.is_finite() && law.valid()
            }
        };
        points.iter().all(|p| p.is_finite())
            && self.arm_mass.is_finite()
            && self.arm_mass > 0.
            && self.arm_radius.is_finite()
            && self.arm_radius >= 0.
            && self.rest_angle.is_finite()
            && self.preload.is_finite()
            && self.spring.valid()
            && self.spring_damper.is_none_or(f64::is_finite)
            && self.arm_bushing.is_none_or(|b| b.valid())
            && shock_ok
    }

    /// Place the arm of a suspension at `location` in the chassis frame. A wheel
    /// pin on the suspension Y axis through the chassis pin, or a zero-length
    /// arm, has no arm direction, where Chrono normalises a zero vector. Returns
    /// `None` for those, and for invalid parameters or poses.
    pub fn arm_pose(&self, chassis: Frame, location: Vec3) -> Option<ArmPose> {
        self.arm_pose_with_basis(chassis, location, false)
            .map(|(pose, _)| pose)
    }

    pub(super) fn arm_pose_with_basis(
        &self,
        chassis: Frame,
        location: Vec3,
        full: bool,
    ) -> Option<(ArmPose, Matrix33)> {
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
        let (chassis_pin, wheel_pin) = (point(self.arm_chassis), point(self.arm_wheel));
        let y = to_abs.rotation.rotate(Vec3::Y);
        let along = wheel_pin - chassis_pin;
        let across = along.cross(y);
        // Chrono replaces a zero direction by the X axis and builds a skew basis.
        if !(along.norm() > 0. && across.norm() > 0.) {
            return None;
        }
        // ChVector3::Normalize scales by the reciprocal of the Euclidean
        // length. Keep scaled lengths for extreme coordinates.
        let unit = |v: Vec3| {
            let length = v.norm_squared().sqrt();
            if full && length.is_normal() {
                v * length.recip()
            } else {
                v / v.norm()
            }
        };
        let u = unit(along);
        let w = unit(u.cross(y));
        let v = w.cross(u);
        let basis = Matrix33::from_columns(u, v, w);
        let rotation = if full {
            basis.raw_quaternion()?
        } else {
            Quat::from_axes(u, v, w)
        };
        if ![u, v, w].iter().all(|a| a.is_finite()) || !rotation.is_finite() {
            return None;
        }
        let joint = Frame::new(
            chassis_pin,
            to_abs.rotation * Quat::from_axis_angle(Vec3::X, -FRAC_PI_2),
        );
        let shock = match &self.shock {
            Shock::Translational { chassis, arm, .. } => Some([point(*chassis), point(*arm)]),
            Shock::Rotational(_) => None,
        };
        Some((
            ArmPose {
                arm: Frame::new(point(self.arm_com), rotation),
                chassis_pin,
                wheel_pin,
                joint,
                shock,
            },
            basis,
        ))
    }

    /// Torque of the torsional spring at a carrier angle and rate, in N·m.
    /// Positive angles rotate about the joint axis, the suspension Y axis.
    pub fn spring_torque(&self, angle: f64) -> f64 {
        self.preload - self.spring.at(angle - self.rest_angle)
    }

    /// Spring and shock loads at a carrier angle, the rate of the angle and the
    /// rate of the shock length. A rotational shock uses the angle rate; a
    /// translational shock uses the length rate.
    pub fn loads(&self, angle: f64, angle_rate: f64, shock_rate: f64) -> DamperLoads {
        let damping = self.spring_damper.map_or(0., |c| -c * angle_rate);
        let shock = match &self.shock {
            Shock::Rotational(law) => -law.at(angle_rate),
            Shock::Translational { law, .. } => -law.at(shock_rate),
        };
        DamperLoads {
            spring_torque: self.spring_torque(angle) + damping,
            shock,
        }
    }

    /// Read a Chrono RotationalDamperSuspension or TranslationalDamperSuspension
    /// description. The road wheel file name is not read.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_suspension(text)?;
        let translational = match fields.part()? {
            ("TrackSuspension", "TranslationalDamperSuspension") => true,
            ("TrackSuspension", "RotationalDamperSuspension") => false,
            _ => return None,
        };
        let arm = fields.object("Suspension Arm")?;
        let spring = fields.object("Torsional Spring")?;
        let damper = fields.object("Damper")?;
        let law = |object: &Object, coefficient: &str| match object.number(coefficient) {
            Some(c) => Some(RateLaw::Linear(c)),
            None if object.contains(coefficient) => None,
            None => Some(RateLaw::Curve(object.pairs("Curve Data")?.to_vec())),
        };
        let shock = if translational {
            Shock::Translational {
                chassis: damper.vector("Location Chassis")?,
                arm: damper.vector("Location Arm")?,
                law: law(damper, "Damping Coefficient")?,
            }
        } else {
            Shock::Rotational(law(damper, "Damping Coefficient")?)
        };
        let spring_damper = match spring.number("Damping Coefficient") {
            Some(c) if translational => Some(c),
            Some(_) => None,
            None if spring.contains("Damping Coefficient") => return None,
            None => None,
        };
        let suspension = Self {
            arm_mass: arm.number("Mass")?,
            arm_inertia: arm.vector("Inertia")?,
            arm_radius: arm.number("Radius")?,
            arm_com: arm.vector("COM")?,
            arm_chassis: arm.vector("Location Chassis")?,
            arm_wheel: arm.vector("Location Wheel")?,
            rest_angle: spring.number("Free Angle")?,
            spring: law(spring, "Spring Constant")?,
            preload: spring.number_or("Preload", 0.)?,
            spring_damper,
            shock,
            arm_bushing: None,
        };
        suspension.valid().then_some(suspension)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LEFT: &str = include_str!(
        "../../../../data/vehicle/M113/suspension/M113_TranslationalDamperSuspension_Left.json"
    );

    #[test]
    fn reads_the_m113_translational_description() {
        let s = DamperSuspension::from_json(LEFT).unwrap();
        assert_eq!(s.arm_mass, 75.26);
        assert_eq!(s.spring, RateLaw::Linear(2.5e4));
        assert_eq!(s.preload, -1e4);
        assert_eq!(s.spring_damper, Some(500.));
        assert!(matches!(s.shock, Shock::Translational { .. }));
        assert!(DamperSuspension::from_json(&LEFT.replace(
            "TranslationalDamperSuspension",
            "RotationalDamperSuspension"
        ))
        .is_none_or(|s| matches!(s.shock, Shock::Rotational(_))));
    }
}
