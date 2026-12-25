//! Chrono Balancer subchassis with two independently pivoting walking beams.
use crate::{
    axle::{pivot_matrix, PivotSpec},
    chassis::Chassis,
    composite::MassProperties,
    joints::{Joint, Mode},
    loads::Bushing,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    vehicle_json::Object,
};

/// Beam properties in SI units. Points and directions describe the left beam
/// in the subchassis frame, whose axes are aligned with the chassis reference.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BalancerSpec {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    pub size: Vec3,
    pub pin: Vec3,
    pub direction: Vec3,
    /// Symmetric pitch limit in radians, strictly between zero and pi.
    pub maximum_pitch: f64,
    /// Compliant pins in place of the hinges and stops (GetBushingData).
    pub bushing: Option<PivotSpec>,
}

/// Body and joint handles for each side, left first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Balancer {
    pub beams: [usize; 2],
    /// Kinematic pins and their pitch stops.
    pub hinges: Option<[usize; 2]>,
    pub limits: Option<[usize; 2]>,
    /// Compliant pins, queried by [System::bushing].
    pub bushings: Option<[usize; 2]>,
}

impl BalancerSpec {
    /// Read a Balancer. With Bushing Data the pins are compliant and the file
    /// needs no Maximum Pitch, which Balancer::Create then ignores.
    pub fn from_json(text: &str) -> Option<Self> {
        let part = Object::parse_suspension(text)?;
        if part.part()? != ("Subchassis", "Balancer")
            || !part.only_keys(&[
                "Name",
                "Type",
                "Template",
                "Output",
                "Beam",
                "Maximum Pitch",
            ])
        {
            return None;
        }
        let beam = part.object("Beam")?;
        if !beam.only_keys(&[
            "Mass",
            "COM",
            "Inertia",
            "Size",
            "Pin Location",
            "Pin Direction",
            "Bushing Data",
        ]) {
            return None;
        }
        let bushing = if beam.contains("Bushing Data") {
            Some(PivotSpec::from_object(beam.object("Bushing Data")?)?)
        } else {
            None
        };
        let spec = Self {
            mass: beam.number("Mass")?,
            com: beam.vector("COM")?,
            inertia: beam.vector("Inertia")?,
            size: beam.vector("Size")?,
            pin: beam.vector("Pin Location")?,
            direction: if beam.contains("Pin Direction") {
                beam.vector("Pin Direction")?
            } else {
                Vec3::Y
            },
            maximum_pitch: if bushing.is_some() {
                0.
            } else {
                part.number("Maximum Pitch")?
            },
            bushing,
        };
        spec.valid().then_some(spec)
    }

    // Coincident beam/chassis anchors at radius r separate by a chord
    // 2r sin(|pitch|/2). Its maximum enforces both stops on the hinge.
    fn limit_length(&self) -> f64 {
        self.size.x * (0.5 * self.maximum_pitch).sin()
    }

    pub fn valid(&self) -> bool {
        let length = self.limit_length();
        [
            self.mass,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
            self.size.x,
            self.size.y,
            self.size.z,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v > 0.)
            && self.com.is_finite()
            && self.pin.is_finite()
            && self.direction.is_finite()
            && self.direction.norm() >= f64::MIN_POSITIVE
            && match self.bushing {
                Some(pin) => pin.valid(),
                // Reject rounding to zero or a full diameter, which loses the stop.
                None => {
                    self.maximum_pitch > 0.
                        && self.maximum_pitch < std::f64::consts::PI
                        && length > 0.
                        && length < self.size.x
                }
            }
    }

    /// Mount both beams at a chassis reference offset, inheriting its motion.
    /// A failure on either side leaves the system unchanged.
    pub fn install(
        &self,
        world: &mut System,
        chassis: Chassis,
        location: Vec3,
    ) -> Option<Balancer> {
        self.install_with(world, chassis, location, false)
    }

    /// ChBalancer::Construct with `compiled_quirks`: the beams start at rest
    /// on a moving chassis, and the hinge axis carries the chassis rotation
    /// twice. ChBalancer.cpp transforms the pin direction to the absolute
    /// frame (line 58) and then multiplies the joint frame by the chassis
    /// rotation again (line 84), so a chassis yawed by 0.6 rad gets hinges
    /// yawed by 1.2 rad. With `false` the beams take the chassis velocity and
    /// the hinges the pin direction in chassis axes, as documented.
    pub fn install_with(
        &self,
        world: &mut System,
        chassis: Chassis,
        location: Vec3,
        compiled_quirks: bool,
    ) -> Option<Balancer> {
        if !self.valid()
            || !location.is_finite()
            || !chassis.reference.position.is_finite()
            || !chassis.reference.rotation.is_finite()
            || chassis.reference.rotation.norm() < f64::MIN_POSITIVE
        {
            return None;
        }
        let base = world.body(chassis.body)?;
        base.validate().ok()?;
        let frame = chassis.reference_frame(world)?;
        let axis = self.direction.normalized();
        let normal = if axis.z.abs() < 0.8 { Vec3::Z } else { Vec3::Y };
        let lever = axis.cross(normal).normalized() * (0.5 * self.size.x);
        let length = self.limit_length();
        let mut trial = world.clone();
        let mut add_side = |side: f64| {
            let mirror = |v: Vec3| Vec3::new(v.x, side * v.y, v.z);
            let center = frame.transform_point(location + mirror(self.com));
            let pivot = frame.transform_point(location + mirror(self.pin));
            let mut direction = frame.rotation.rotate(mirror(axis));
            if compiled_quirks {
                direction = frame.rotation.rotate(direction);
            }
            let mut arm = frame.rotation.rotate(mirror(lever));
            if compiled_quirks {
                arm = frame.rotation.rotate(arm);
            }
            let anchor = pivot + arm;
            if anchor == pivot {
                return None;
            }
            let mut body = Body::new(self.mass, center).ok()?;
            body.inertia = self.inertia;
            body.orientation = frame.rotation;
            if !base.fixed && !compiled_quirks {
                body.velocity = base.velocity_at(center);
                body.angular_velocity = base.angular_velocity;
            }
            body.validate().ok()?;
            let beam = trial.add_body(body);
            // ChJoint puts the hinge axis along Z (ChBalancer.cpp:97-99). The bushing matrices are isotropic in the
            // plane across it.
            let joint_frame = {
                let side = if direction.z.abs() < 0.8 {
                    Vec3::Z
                } else {
                    Vec3::Y
                };
                let v = side.cross(direction).normalized();
                let rotation = Quat::from_axes(v.cross(direction), v, direction);
                Frame::new(pivot, rotation)
            };
            if let Some(pin) = self.bushing {
                let mount = Bushing::new(
                    beam,
                    chassis.body,
                    joint_frame,
                    pivot_matrix(pin.stiffness),
                    pivot_matrix(pin.damping),
                    trial.bodies(),
                )?;
                return Some((beam, trial.add_bushing(mount)?, 0));
            }
            let hinge = Joint::lock_revolute(beam, chassis.body, joint_frame, trial.bodies())?;
            let limit = Joint::distance_at(
                beam,
                chassis.body,
                anchor,
                anchor,
                length,
                Mode::MaxDistance,
                trial.bodies(),
            )?;
            let first = trial.joints.len();
            trial.joints.extend([hinge, limit]);
            Some((beam, first, first + 1))
        };
        let sides = [add_side(1.)?, add_side(-1.)?];
        *world = trial;
        let [pins, limits] = [sides.map(|s| s.1), sides.map(|s| s.2)];
        let compliant = self.bushing.is_some();
        Some(Balancer {
            beams: sides.map(|s| s.0),
            hinges: (!compliant).then_some(pins),
            limits: (!compliant).then_some(limits),
            bushings: compliant.then_some(pins),
        })
    }
}

impl Balancer {
    /// Composite mass properties of both beams in the subchassis frame, as
    /// ChBalancer::InitializeInertiaProperties (mass in kg) and
    /// UpdateInertiaProperties compute them. The subchassis frame sits at
    /// `location` (m) in the chassis reference frame with the chassis axes;
    /// pass the chassis and location given to [BalancerSpec::install]. The
    /// center of mass is in m and the inertia about it in kg·m² in that
    /// frame. Returns None for a beam or chassis missing from `world`, a
    /// nonfinite location or a degenerate composite tensor.
    pub fn inertia_properties(
        &self,
        world: &System,
        chassis: Chassis,
        location: Vec3,
    ) -> Option<MassProperties> {
        if !location.is_finite() {
            return None;
        }
        let frame = chassis.reference_frame(world)?;
        let origin = Frame {
            position: frame.transform_point(location),
            rotation: frame.rotation,
        };
        super::part_inertia(world, &self.beams, origin)
    }
}

#[cfg(test)]
mod tests;
