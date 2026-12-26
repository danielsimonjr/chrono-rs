//! Two rigid anti-roll arms coupled by a rotational spring and damper,
//! following ChAntirollBarRSD. Each massless droplink is a distance rod.

use crate::{
    joints::{Joint, Mode},
    math::{Quat, Vec3},
    physics::{Body, System},
    vehicle_json::Object,
};

/// Chrono AntirollBarRSD properties in SI units, with X forward, Y left, Z up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AntirollBarSpec {
    /// Mass of each arm.
    pub mass: f64,
    pub inertia: Vec3,
    /// Lateral reach from the center pivot to one droplink.
    pub length: f64,
    /// Signed longitudinal offset to the droplinks.
    pub width: f64,
    /// Visualization radius only.
    pub radius: f64,
    /// Signed vertical offset from each arm to its suspension attachment.
    pub height: f64,
    /// Central spring rate in N m/rad.
    pub stiffness: f64,
    /// Central damping rate in N m s/rad.
    pub damping: f64,
}

/// Body and joint IDs for the installed bar.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AntirollBar {
    /// Arm bodies in left, right order.
    pub arms: [usize; 2],
    /// Left arm to chassis, then left arm to right arm.
    pub hinges: [usize; 2],
    /// Droplink distance joints in left, right order.
    pub droplinks: [usize; 2],
}

impl AntirollBar {
    /// ChAntirollBarRSD::InitializeInertiaProperties and
    /// UpdateInertiaProperties: the mass of both arms (kg), their composite
    /// center of mass (m) and inertia (kg·m²) in the subsystem frame, which
    /// sits at `location` in the chassis body frame with the chassis axes, as
    /// [AntirollBarSpec::install] places it. Pass the chassis and location
    /// given to install. Returns None for a missing body or a nonfinite
    /// location.
    pub fn inertia_properties(
        &self,
        world: &System,
        chassis: usize,
        location: Vec3,
    ) -> Option<crate::composite::MassProperties> {
        if !location.is_finite() {
            return None;
        }
        let frame = world.body(chassis)?.frame();
        let origin = crate::math::Frame {
            position: frame.transform_point(location),
            rotation: frame.rotation,
        };
        crate::wheeled::part_inertia(world, &self.arms, origin)
    }
}

impl AntirollBarSpec {
    pub fn from_json(text: &str) -> Option<Self> {
        let part = Object::parse_suspension(text)?;
        if part.part()? != ("Antirollbar", "AntirollBarRSD") {
            return None;
        }
        let arm = part.object("Arm")?;
        let rsd = part.object("RSD")?;
        let spec = Self {
            mass: arm.number("Mass")?,
            inertia: arm.vector("Inertia")?,
            length: arm.number("Length")?,
            width: arm.number("Width")?,
            radius: arm.number("Radius")?,
            height: part.object("Droplink")?.number("Height")?,
            stiffness: rsd.number("Spring Coefficient")?,
            damping: rsd.number("Damping Coefficient")?,
        };
        spec.valid().then_some(spec)
    }

    fn valid(&self) -> bool {
        [
            self.mass,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
            self.length,
            self.radius,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v > 0.)
            && self.width.is_normal()
            && self.height.is_normal()
            && [self.stiffness, self.damping]
                .into_iter()
                .all(|v| v.is_finite() && v >= 0.)
    }

    /// Mount at a chassis-local offset. Supply distinct left and right suspension
    /// bodies (lower arms for double wishbones, uprights for reduced ones).
    /// Failure leaves the entire system unchanged.
    pub fn install(
        &self,
        world: &mut System,
        chassis: usize,
        supports: [usize; 2],
        location: Vec3,
    ) -> Option<AntirollBar> {
        self.install_mounted(world, chassis, supports, location, Quat::IDENTITY)
    }

    /// [Self::install] on a chassis whose principal axes are turned: `axes`
    /// is the rotation of the vehicle axes in the body frame, `location` stays
    /// in body coordinates.
    pub(crate) fn install_mounted(
        &self,
        world: &mut System,
        chassis: usize,
        supports: [usize; 2],
        location: Vec3,
        axes: Quat,
    ) -> Option<AntirollBar> {
        if !self.valid()
            || !location.is_finite()
            || supports[0] == supports[1]
            || supports.contains(&chassis)
        {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        for id in supports {
            world.body(id)?.validate().ok()?;
        }
        let turned = |v: Vec3| {
            if axes == Quat::IDENTITY {
                v
            } else {
                axes.rotate(v)
            }
        };
        let point = |x, y, z| base.point_to_world(location + turned(Vec3::new(x, y, z)));
        let center = point(0., 0., 0.);
        let axis = base.direction_to_world(turned(-Vec3::Y));
        let mut trial = world.clone();
        let mut arms = [0; 2];
        for (i, side) in [1., -1.].into_iter().enumerate() {
            let position = point(0., side * self.length * 0.5, 0.);
            if position == center {
                return None;
            }
            let mut body = Body::new(self.mass, position).ok()?;
            body.orientation = base.frame().rotation;
            if axes != Quat::IDENTITY {
                body.orientation = body.orientation * axes;
            }
            body.inertia = self.inertia;
            if !base.fixed {
                body.velocity = base.velocity_at(position);
                body.angular_velocity = base.angular_velocity;
            }
            body.validate().ok()?;
            arms[i] = trial.add_body(body);
        }
        let [left, right] = arms;
        let bodies = trial.bodies();
        // ChAntirollBarRSD rotates the hinge frame by +90 degrees about X,
        // so the joint's local Z axis points along chassis -Y.
        let outer = Joint::revolute(left, chassis, bodies[left].position, axis, bodies)?;
        let inner = Joint::revolute(left, right, center, axis, bodies)?;
        let drop = |i: usize, y: f64| {
            // A large world offset can erase the longitudinal lever.
            let tip = point(self.width, y, 0.);
            if tip == point(0., y, 0.) {
                return None;
            }
            Joint::distance_at(
                arms[i],
                supports[i],
                tip,
                point(self.width, y, self.height),
                self.height.abs(),
                Mode::Rod,
                bodies,
            )
        };
        let joints = [outer, inner, drop(0, self.length)?, drop(1, -self.length)?];
        let first = trial.joints.len();
        trial.joints.extend(joints);
        trial
            .add_torsion(left, right, axis, self.stiffness, self.damping, 0.)
            .ok()?;
        *world = trial;
        Some(AntirollBar {
            arms,
            hinges: [first, first + 1],
            droplinks: [first + 2, first + 3],
        })
    }
}

#[cfg(test)]
mod tests;
