//! Wheels mounted on rigid spindle bodies, following ChWheel and ChForceElementTire.
//! The spindle owns all mass and rotational inertia. A fitted Fiala tire samples
//! rigid terrain and contributes a force and moment before each step.

use crate::{
    math::{Quat, Vec3},
    physics::{Body, System},
    terrain::Terrain,
};

mod checkpoint;
mod fiala;
mod json;
pub use fiala::FialaTire;

/// Rim properties from a Chrono Wheel file. The dimensions are for display
/// only and are both zero when the file omits visualization.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelSpec {
    pub mass: f64,
    pub inertia: Vec3,
    pub radius: f64,
    pub width: f64,
}

impl WheelSpec {
    pub fn valid(&self) -> bool {
        self.mass.is_finite()
            && self.mass > 0.
            && self.inertia.is_finite()
            && self.inertia.x > 0.
            && self.inertia.y > 0.
            && self.inertia.z > 0.
            && self.radius.is_finite()
            && self.width.is_finite()
            && ((self.radius == 0. && self.width == 0.) || (self.radius > 0. && self.width > 0.))
    }
}

/// Wheel-center kinematics and instantaneous terrain load in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelState {
    pub position: Vec3,
    pub orientation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    /// Spin in rad/s about the spindle's local Y axis.
    pub omega: f64,
    /// Tire penetration in metres, zero when clear of the road.
    pub depth: f64,
    pub force: Vec3,
    /// Tire moment about the wheel center, including the contact lever arm.
    pub moment: Vec3,
}

#[derive(Clone, Debug)]
pub(crate) struct Wheel {
    spindle: usize,
    offset: f64,
    road: Option<Terrain>,
    tire: Option<FialaTire>,
}

impl Wheel {
    fn state(&self, bodies: &[Body], terrain: &Terrain) -> Option<WheelState> {
        let body = bodies.get(self.spindle)?;
        body.validate().ok()?;
        let local = self.offset * Vec3::Y;
        let orientation = body.frame().rotation;
        let axle = orientation.rotate(Vec3::Y);
        let mut state = WheelState {
            position: body.point_to_world(local),
            orientation,
            velocity: if body.fixed {
                Vec3::ZERO
            } else {
                body.point_velocity(local)
            },
            angular_velocity: if body.fixed {
                Vec3::ZERO
            } else {
                body.angular_velocity
            },
            omega: 0.,
            depth: 0.,
            force: Vec3::ZERO,
            moment: Vec3::ZERO,
        };
        state.omega = state.angular_velocity.dot(axle);
        if !state.position.is_finite() || !state.velocity.is_finite() || !state.omega.is_finite() {
            return None;
        }
        if let Some(tire) = &self.tire {
            state.contact(tire, axle, self.road.as_ref().unwrap_or(terrain))?;
        }
        Some(state)
    }

    pub(crate) fn apply(&self, bodies: &mut [Body], terrain: &Terrain) -> Option<()> {
        if self.tire.is_some() {
            let state = self.state(bodies, terrain)?;
            let spindle = &mut bodies[self.spindle];
            spindle.apply_force_at(state.force, state.position);
            spindle.apply_torque(state.moment);
            spindle.validate().ok()?;
        }
        Some(())
    }
}

impl WheelState {
    // ChTire::DiscTerrainCollision1pt first samples below the lowest disc
    // point, then at the projection of the center onto the local road.
    fn contact(&mut self, tire: &FialaTire, axle: Vec3, terrain: &Terrain) -> Option<()> {
        let horizontal = axle.cross(Vec3::Z);
        if horizontal.norm() <= 1e-12 {
            return Some(());
        }
        let bottom = self.position + tire.radius * axle.cross(horizontal.normalized());
        let surface = terrain.sample(bottom.x, bottom.y)?;
        if self.position.z <= surface.height {
            return Some(());
        }
        // Chrono measures the projected radius before normalizing the
        // projected normal. Keep this order for cambered wheels.
        let projected = surface.normal - axle.dot(surface.normal) * axle;
        let scale = projected.norm();
        if scale <= 1e-12 {
            return Some(());
        }
        let direction = projected / scale;
        let distance = (self.position - surface.point).dot(direction);
        if !distance.is_finite() {
            return None;
        }
        let depth = tire.radius * scale.min(1.) - distance.abs();
        if depth <= 0. {
            return Some(());
        }
        let point = self.position - distance * direction;
        let patch = terrain.sample(point.x, point.y)?;
        let normal = patch.normal;
        let forward = axle.cross(normal);
        if forward.norm() <= 1e-12 {
            return Some(());
        }
        // Orthonormalize even when the spindle has nonzero camber.
        let forward = forward.normalized();
        let lateral = normal.cross(forward);
        let v = self.velocity;
        let mut velocity = Vec3::new(v.dot(forward), v.dot(lateral), v.dot(normal));
        // A stationary pivot can retain a tiny residual speed. Dividing by
        // it would turn solver noise into saturated longitudinal and lateral
        // slip. Use the stationary Fiala branch within the joint tolerance.
        if velocity.x.abs() <= crate::joints::VELOCITY_TOLERANCE {
            velocity.x = 0.;
        }
        let [fx, fy, fz, my, mz] =
            tire.contact_validated(depth, velocity, self.omega, patch.friction)?;
        self.depth = depth;
        self.force = forward * fx + lateral * fy + normal * fz;
        self.moment = lateral * my + normal * mz + (patch.point - self.position).cross(self.force);
        (self.force.is_finite() && self.moment.is_finite()).then_some(())
    }
}

impl System {
    /// Mount a wheel at a signed offset along spindle-local Y. Multiple
    /// wheels may share a spindle. Following ChWheel, add each component's
    /// diagonal inertia directly, without shifting the spindle center of mass.
    /// A fitted tire samples the shared terrain unless given a road override.
    pub fn add_wheel(
        &mut self,
        spindle: usize,
        spec: WheelSpec,
        offset: f64,
        tire: Option<FialaTire>,
    ) -> Option<usize> {
        if !spec.valid() || !offset.is_finite() || tire.as_ref().is_some_and(|t| !t.valid()) {
            return None;
        }
        let wheel = Wheel {
            spindle,
            offset,
            tire,
            road: None,
        };
        wheel.state(self.bodies(), &self.wheel_terrain)?;
        let (mass, inertia) = match &wheel.tire {
            Some(t) => (spec.mass + t.mass, spec.inertia + t.inertia),
            None => (spec.mass, spec.inertia),
        };
        self.body_mut(spindle)?.add_mass_properties(mass, inertia)?;
        let id = self.wheels.len();
        self.wheels.push(wheel);
        Some(id)
    }

    /// Shared rigid terrain. The default is Z=0 with friction coefficient 0.8.
    pub fn wheel_terrain(&self) -> &Terrain {
        &self.wheel_terrain
    }

    /// Add patches or replace the shared terrain between steps.
    pub fn wheel_terrain_mut(&mut self) -> &mut Terrain {
        &mut self.wheel_terrain
    }

    /// Override the terrain with a stationary plane for one tire.
    pub fn set_wheel_road(&mut self, id: usize, point: Vec3, normal: Vec3, friction: f64) -> bool {
        let Some(wheel) = self.wheels.get_mut(id) else {
            return false;
        };
        let mut road = Terrain::default();
        if wheel.tire.is_none() || road.add_plane(point, normal, friction).is_none() {
            return false;
        }
        wheel.road = Some(road);
        true
    }

    /// Clear the road override for a fitted tire.
    pub fn use_wheel_terrain(&mut self, id: usize) -> bool {
        let Some(wheel) = self.wheels.get_mut(id) else {
            return false;
        };
        if wheel.tire.is_none() {
            return false;
        }
        wheel.road = None;
        true
    }

    /// Evaluate the current state without accumulating loads or advancing time.
    pub fn wheel_state(&self, id: usize) -> Option<WheelState> {
        self.wheels
            .get(id)?
            .state(self.bodies(), &self.wheel_terrain)
    }
}
