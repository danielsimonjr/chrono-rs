//! Rigid suspension assemblies following ChRigidSuspension and ChRigidPinnedAxle.
//! The suspension frame is aligned with the chassis, X forward, Y left, Z up.
//! All dynamical state lives in the regular rigid and shaft systems.
use crate::{
    coupled::{Coupling, Couplings},
    joints::Joint,
    math::Vec3,
    physics::{Body, System},
    shaft::{checkpoint::Train, Shaft},
};

mod json;

/// Left spindle. The right spindle mirrors its center across the XZ plane.
/// Radius and width describe visualization only.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spindle {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    pub radius: f64,
    pub width: f64,
}

/// Axle tube with a longitudinal pivot. Both points use suspension coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tube {
    pub mass: f64,
    pub com: Vec3,
    pub inertia: Vec3,
    pub radius: f64,
    pub pin: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidAxleSpec {
    pub spindle: Spindle,
    /// Shaft inertia on each side in kg·m².
    pub axle_inertia: f64,
    /// Omit to attach the spindle hinges directly to the chassis.
    pub tube: Option<Tube>,
}

/// Component IDs in left, right order. Save these alongside the checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidAxle {
    pub spindles: [usize; 2],
    /// Revolute joint IDs for simple brakes.
    pub hubs: [usize; 2],
    /// Input IDs for a driveline or shaft brakes.
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    pub tube: Option<usize>,
    pub pin: Option<usize>,
    /// Separation of spindle centers in metres.
    pub track: f64,
}

fn positive(values: &[f64]) -> bool {
    values.iter().all(|&v| v.is_finite() && v > 0.)
}

impl RigidAxleSpec {
    pub fn valid(&self) -> bool {
        let s = self.spindle;
        s.com.is_finite()
            && positive(&[
                s.mass,
                s.radius,
                s.width,
                s.inertia.x,
                s.inertia.y,
                s.inertia.z,
                2. * s.com.y,
                self.axle_inertia,
            ])
            && self.tube.is_none_or(|t| {
                t.com.is_finite()
                    && t.pin.is_finite()
                    && positive(&[t.mass, t.radius, t.inertia.x, t.inertia.y, t.inertia.z])
            })
    }

    /// Assemble both sides atomically. Supply the suspension origin in chassis
    /// coordinates and the initial relative spins about local +Y in rad/s.
    /// New bodies inherit the chassis motion at their centers. Axle shafts
    /// follow the absolute spindle angular velocity projected onto local −Y.
    pub fn install(
        self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
    ) -> Option<RigidAxle> {
        if !self.valid() || !location.is_finite() || !spin.into_iter().all(f64::is_finite) {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        let rotation = base.frame().rotation;
        let axis = rotation.rotate(Vec3::Y);
        let component = |mass, inertia, center: Vec3, speed: f64| {
            let local = location + center;
            let mut body = Body::new(mass, base.point_to_world(local)).ok()?;
            body.inertia = inertia;
            body.orientation = rotation;
            if !base.fixed {
                body.velocity = base.point_velocity(local);
                body.angular_velocity = base.angular_velocity;
            }
            body.angular_velocity += speed * axis;
            body.validate().ok()?;
            Some(body)
        };

        // Build on a trial system so a bad transformed anchor on either
        // side cannot leave a partial assembly or consume any handles.
        let mut trial = world.clone();
        let (tube, pin) = if let Some(t) = self.tube {
            let id = trial.add_body(component(t.mass, t.inertia, t.com, 0.)?);
            let anchor = base.point_to_world(location + t.pin);
            let joint = Joint::revolute(
                id,
                chassis,
                anchor,
                rotation.rotate(Vec3::X),
                trial.bodies(),
            )?;
            let pin = trial.joints.len();
            trial.joints.push(joint);
            (Some(id), Some(pin))
        } else {
            (None, None)
        };

        let s = self.spindle;
        let mut add_side = |center, speed| {
            let body = component(s.mass, s.inertia, center, speed)?;
            let shaft = Shaft {
                inertia: self.axle_inertia,
                speed: -body.angular_velocity.dot(axis),
                angle: 0.,
                torque: 0.,
                fixed: false,
            };
            if !shaft.valid() {
                return None;
            }
            let point = body.position;
            let spindle = trial.add_body(body);
            let hub = trial.joints.len();
            let joint = Joint::revolute(
                tube.unwrap_or(chassis),
                spindle,
                point,
                -axis,
                trial.bodies(),
            )?;
            trial.joints.push(joint);
            Some((spindle, hub, shaft))
        };
        let (left, left_hub, left_shaft) = add_side(s.com, spin[0])?;
        let (right, right_hub, right_shaft) =
            add_side(Vec3::new(s.com.x, -s.com.y, s.com.z), spin[1])?;
        let first_shaft = train.shafts.len();
        let first_link = couplings.links.len();
        let ids = RigidAxle {
            spindles: [left, right],
            hubs: [left_hub, right_hub],
            shafts: [first_shaft, first_shaft + 1],
            couplings: [first_link, first_link + 1],
            tube,
            pin,
            track: 2. * s.com.y,
        };
        *world = trial;
        train.shafts.extend([left_shaft, right_shaft]);
        for (body, shaft) in ids.spindles.into_iter().zip(ids.shafts) {
            couplings.links.push(Coupling::Rotation {
                shaft,
                body,
                axis: -Vec3::Y,
            });
        }
        Some(ids)
    }
}
