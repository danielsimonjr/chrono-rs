//! Rigid chassis and rear chassis from Chrono vehicle part files.
//!
//! The vehicle reference origin, the driver and the hitch points need
//! not coincide with the center of mass. A body always evolves in its
//! principal frame. Keep the relative frames with the body ID.
use crate::{
    composite::MassProperties,
    math::{Frame, Vec3},
    physics::System,
};

mod connector;
pub use connector::{ConnectedChassis, ConnectorSpec};
mod json;

/// Mass properties and mounts in the chassis reference frame.
#[derive(Clone, Copy, Debug, PartialEq)]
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
}

/// Fixed transforms in the body's local principal axes at its center of mass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chassis {
    pub body: usize,
    pub reference: Frame,
    pub driver: Option<Frame>,
    pub front: Option<Vec3>,
    pub rear: Vec3,
}

impl Chassis {
    /// Current pose of the vehicle reference frame in world coordinates.
    pub fn reference_frame(&self, world: &System) -> Option<Frame> {
        Some(world.body(self.body)?.frame() * self.reference)
    }
}

fn valid(frame: Frame) -> bool {
    frame.position.is_finite()
        && frame.rotation.is_finite()
        && frame.rotation.norm() >= f64::MIN_POSITIVE
}

impl ChassisSpec {
    /// Place the reference frame in world coordinates. Speed is along its
    /// X axis in m/s and must be zero for a fixed chassis. Reject contact
    /// geometry to avoid silently dropping collision shapes.
    pub fn install(
        &self,
        world: &mut System,
        frame: Frame,
        speed: f64,
        fixed: bool,
    ) -> Option<Chassis> {
        if self.has_contact {
            return None;
        }
        self.install_without_contact(world, frame, speed, fixed)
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
        body.velocity = frame.rotation.rotate(speed * Vec3::X);
        body.fixed = fixed;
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
