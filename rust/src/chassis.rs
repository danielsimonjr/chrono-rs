//! Rigid chassis and rear chassis from Chrono vehicle part files.
//!
//! The body evolves in principal axes at its center of mass (COM). The
//! body's auxiliary reference frame (REF) places the collision geometry.
//! Driver and hitch mounts are stored in COM coordinates on the chassis
//! handle, which should be kept alongside a system checkpoint.
use crate::{
    composite::MassProperties,
    geometry::CollisionMesh,
    kinematics::MovingFrame,
    math::{Frame, Vec3},
    physics::{Material, System},
    surface::TriangleMesh,
};

mod connector;
pub use connector::{ConnectedChassis, ConnectorSpec};
pub(crate) mod json;
mod visual;
pub(crate) use json::material as contact_material;
pub use visual::ChassisShapes;

/// One resolved, zero-margin MESH in the chassis reference frame.
#[derive(Clone, Debug, PartialEq)]
pub struct ChassisContact {
    /// OBJ coordinates before applying the shape location.
    pub mesh: CollisionMesh,
    pub location: Vec3,
    pub material: Material,
}

impl ChassisContact {
    fn in_reference_frame(&self) -> Option<CollisionMesh> {
        if self.location == Vec3::ZERO {
            return Some(self.mesh.clone());
        }
        let vertices = self
            .mesh
            .vertices()
            .iter()
            .map(|&point| self.location + point)
            .collect();
        let surface = TriangleMesh::new(vertices, self.mesh.faces().to_vec()).ok()?;
        CollisionMesh::new(surface)
    }
}

/// Mass properties and mounts in the chassis reference frame. Clone a
/// specification to share its resolved mesh without copying the vertices.
#[derive(Clone, Debug, PartialEq)]
pub struct ChassisSpec {
    pub properties: MassProperties,
    /// Driver for a primary chassis.
    pub driver: Option<Frame>,
    /// Front connector for a rear chassis or trailer.
    pub front: Option<Vec3>,
    /// Rear connector, defaulting to the reference origin.
    pub rear: Vec3,
    /// The part describes contact geometry. Installing just its inertial
    /// properties requires [Self::install_without_contact] in this case.
    pub has_contact: bool,
    /// Set by [Self::from_json_with_parts] for a supported contact shape.
    /// [Self::from_json] leaves the geometry unresolved.
    pub contact: Option<ChassisContact>,
}

/// Fixed transforms in the body's local principal axes at its center of mass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chassis {
    pub body: usize,
    /// REF pose in COM coordinates at installation. Keeping this mount
    /// also supports checkpoints predating the body's auxiliary frame.
    pub reference: Frame,
    pub driver: Option<Frame>,
    pub front: Option<Vec3>,
    pub rear: Vec3,
}

impl Chassis {
    /// World pose of the original vehicle reference mount. It matches the
    /// body's collision frame unless its auxiliary attachment is changed
    /// after installation or the checkpoint predates auxiliary frames.
    pub fn reference_frame(&self, world: &System) -> Option<Frame> {
        Some(world.body(self.body)?.frame() * self.reference)
    }

    /// Reference pose, velocity and acceleration in world axes, including
    /// motion of the reference origin about the chassis center of mass.
    pub fn reference_moving_frame(&self, world: &System) -> Option<MovingFrame> {
        Some(
            world
                .body(self.body)?
                .moving_frame()
                .to_world(self.reference.into()),
        )
    }

    /// The body state for the `ChChassis` and `ChVehicle` queries of
    /// [crate::vehicle_core::ChassisKinematics]. As for `RigidChassis`, the COM
    /// frame has the orientation of the reference frame, whatever the
    /// principal axes of the body. `None` if the body is absent.
    pub fn kinematics(&self, world: &System) -> Option<crate::vehicle_core::ChassisKinematics> {
        let body = world.body(self.body)?.moving_frame();
        let reference = body.to_world(self.reference.into());
        let mut com = body;
        com.frame.rotation = reference.frame.rotation;
        Some(crate::vehicle_core::ChassisKinematics {
            com,
            reference_in_com: Frame::new(
                com.frame.inverse_transform_point(reference.frame.position),
                crate::math::Quat::IDENTITY,
            ),
        })
    }

    /// Driver pose, velocity and acceleration in world axes. Returns `None`
    /// for chassis without a driver mount or if the body is absent.
    pub fn driver_moving_frame(&self, world: &System) -> Option<MovingFrame> {
        Some(
            world
                .body(self.body)?
                .moving_frame()
                .to_world(self.driver?.into()),
        )
    }
}

fn valid(frame: Frame) -> bool {
    frame.position.is_finite()
        && frame.rotation.is_finite()
        && frame.rotation.norm() >= f64::MIN_POSITIVE
}

impl ChassisSpec {
    /// Place the reference frame in world coordinates. Speed is along its
    /// X axis in m/s and must be zero for a fixed chassis. Any requested
    /// contact shape must be resolved before installation. Mesh vertices
    /// include the shape location in REF. Use the installed body's
    /// [collision frame](crate::physics::Body::collision_frame) to bring
    /// them into world coordinates.
    pub fn install(
        &self,
        world: &mut System,
        frame: Frame,
        speed: f64,
        fixed: bool,
    ) -> Option<Chassis> {
        if self.has_contact != self.contact.is_some() {
            return None;
        }
        self.install_body(world, frame, speed, fixed, self.contact.as_ref())
    }

    /// Add the inertial body and mounts, explicitly omitting any collision
    /// geometry. A failed installation leaves the system unchanged.
    pub fn install_without_contact(
        &self,
        world: &mut System,
        frame: Frame,
        speed: f64,
        fixed: bool,
    ) -> Option<Chassis> {
        self.install_body(world, frame, speed, fixed, None)
    }

    fn install_body(
        &self,
        world: &mut System,
        frame: Frame,
        speed: f64,
        fixed: bool,
        contact: Option<&ChassisContact>,
    ) -> Option<Chassis> {
        if !valid(frame)
            || !speed.is_finite()
            || (fixed && speed != 0.)
            || self.driver.is_some() == self.front.is_some()
            || self.driver.is_some_and(|d| !valid(d))
        {
            return None;
        }
        let frame = Frame::new(frame.position, frame.rotation);
        let mut body = self.properties.principal_body()?;
        let local = body.frame();
        let reference = local.inverse();
        let driver = self
            .driver
            .map(|d| reference * Frame::new(d.position, d.rotation));
        let front = self.front.map(|p| reference.transform_point(p));
        let rear = reference.transform_point(self.rear);
        if !valid(reference)
            || driver.is_some_and(|d| !valid(d))
            || front.is_some_and(|p| !p.is_finite())
            || !rear.is_finite()
        {
            return None;
        }
        let pose = frame * local;
        body.position = pose.position;
        body.orientation = pose.rotation;
        body.reference_to_com = reference;
        body.velocity = frame.rotation.rotate(speed * Vec3::X);
        body.fixed = fixed;
        if let Some(contact) = contact {
            body.mesh = Some(contact.in_reference_frame()?);
            body.material = contact.material;
        }
        body.validate().ok()?;
        Some(Chassis {
            body: world.add_body(body),
            reference,
            driver,
            front,
            rear,
        })
    }
}

#[cfg(test)]
mod motion_tests {
    use super::*;
    use crate::math::Quat;
    use std::f64::consts::FRAC_PI_2;

    fn near(a: Vec3, b: Vec3) {
        assert!((a - b).norm() < 1e-12, "{a:?} vs {b:?}");
    }

    #[test]
    fn rotating_chassis_transports_reference_and_driver_about_mass_center() {
        let spec = ChassisSpec {
            properties: MassProperties {
                mass: 2.,
                com: Vec3::X,
                inertia: [[2., 0., 0.], [0., 3., 0.], [0., 0., 4.]],
            },
            driver: Some(Frame::new(
                Vec3::X + Vec3::Y,
                Quat::from_axis_angle(Vec3::Z, -FRAC_PI_2),
            )),
            front: None,
            rear: Vec3::ZERO,
            has_contact: false,
            contact: None,
        };
        let mut world = System::new(Vec3::ZERO);
        let pose = Frame::new(Vec3::Z, Quat::from_axis_angle(Vec3::Z, FRAC_PI_2));
        let chassis = spec.install(&mut world, pose, 5., false).unwrap();
        let body = world.body_mut(chassis.body).unwrap();
        body.angular_velocity = 2. * Vec3::Z;
        body.angular_acceleration = 3. * Vec3::Z;
        body.acceleration = Vec3::Z;

        // In world axes the reference origin is one metre along -Y from
        // the mass center, while the driver's offset is one metre along -X.
        let reference = chassis.reference_moving_frame(&world).unwrap();
        assert_eq!(
            reference,
            world.body(chassis.body).unwrap().reference_moving_frame()
        );
        let driver = chassis.driver_moving_frame(&world).unwrap();
        near(reference.frame.position, Vec3::Z);
        near(reference.frame.rotation.rotate(Vec3::X), Vec3::Y);
        near(reference.velocity, Vec3::new(2., 5., 0.));
        near(reference.acceleration, Vec3::new(3., 4., 1.));
        near(driver.frame.position, Vec3::new(-1., 1., 1.));
        near(driver.frame.rotation.rotate(Vec3::X), Vec3::X);
        near(driver.velocity, 3. * Vec3::Y);
        near(driver.acceleration, Vec3::new(4., -3., 1.));
        for mount in [reference, driver] {
            near(mount.angular_velocity, 2. * Vec3::Z);
            near(mount.angular_acceleration, 3. * Vec3::Z);
        }

        let rear = Chassis {
            driver: None,
            ..chassis
        };
        assert!(rear.driver_moving_frame(&world).is_none());
        let empty = System::new(Vec3::ZERO);
        assert!(chassis.reference_moving_frame(&empty).is_none());
        assert!(chassis.driver_moving_frame(&empty).is_none());
    }
}
