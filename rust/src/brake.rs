//! Vehicle brakes on a rotating shaft or a rigid revolute hub.
//! For a shaft brake a clutch connects the axle to a shaft that rotates with the brake mount.
//! Both the clutch and the mount constraint participate in the coupled solve.
use crate::{
    coupled::{Coupling, Couplings},
    math::{Quat, Vec3},
    physics::System,
    shaft::{checkpoint::Train, Link, Shaft},
};

mod json;
mod simple;
pub use crate::drive::BrakeState;
pub use simple::{
    brake_lagged_command, brake_speed, brake_state, set_brake_lag, set_brake_lagged_command,
    set_brake_locking, set_brake_locking_with, set_brake_tie, set_braking, SimpleBrakeSpec,
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BrakeSpec {
    /// Brake shaft inertia in kg·m².
    pub inertia: f64,
    /// Clutch capacity at full application, in N·m.
    pub max_torque: f64,
    /// Track sprockets use local +Y. Wheel axles use local −Y.
    pub tracked: bool,
}

/// IDs in the coupled scene. Keep these alongside a checkpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShaftBrake {
    pub shaft: usize,
    pub clutch: usize,
    pub coupling: usize,
}

impl BrakeSpec {
    pub fn valid(self) -> bool {
        self.inertia.is_finite()
            && self.inertia > 0.
            && self.max_torque.is_finite()
            && self.max_torque > 0.
    }

    /// Install a released brake. Pass the suspension's brake body or the
    /// chassis for a wheel, and the chassis for a track sprocket.
    pub fn install(
        self,
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        body: usize,
        axle: usize,
    ) -> Option<ShaftBrake> {
        self.install_mounted(world, train, couplings, body, axle, Quat::IDENTITY)
    }

    /// Express the brake mount's Y axis in the body's principal inertia frame.
    pub(crate) fn install_mounted(
        self,
        world: &System,
        train: &mut Train,
        couplings: &mut Couplings,
        body: usize,
        axle: usize,
        reference: Quat,
    ) -> Option<ShaftBrake> {
        if !self.valid() || !train.shafts.get(axle)?.valid() {
            return None;
        }
        let mount = world.body(body)?;
        mount.validate().ok()?;
        let axis = if self.tracked { Vec3::Y } else { -Vec3::Y };
        let axis = if reference == Quat::IDENTITY {
            axis
        } else {
            reference.rotate(axis)
        };
        // Match the initial mount velocity even when installing on a
        // moving vehicle, so a released brake creates no locking impulse.
        let speed = if mount.fixed {
            0.
        } else {
            mount
                .angular_velocity
                .dot(mount.frame().rotation.rotate(axis))
        };
        if !speed.is_finite() {
            return None;
        }
        let shaft = train.shafts.len();
        let coupling = couplings.links.len();
        let clutch = train.links.len();
        train.shafts.push(Shaft {
            inertia: self.inertia,
            speed,
            angle: 0.,
            torque: 0.,
            fixed: false,
        });
        couplings
            .links
            .push(Coupling::Rotation { shaft, body, axis });
        train.links.push(Link::Clutch {
            a: shaft,
            b: axle,
            capacity: self.max_torque,
            modulation: 0.,
        });
        Some(ShaftBrake {
            shaft,
            clutch,
            coupling,
        })
    }
}

/// Current clutch capacity in N·m, including driver modulation.
pub fn clutch_limit(train: &Train, clutch: usize) -> Option<f64> {
    let (_, _, capacity, modulation) = train.links.get(clutch)?.clutch_parts()?;
    (capacity.is_finite() && capacity >= 0. && (0.0..=1.0).contains(&modulation))
        .then_some(capacity * modulation)
}

impl ShaftBrake {
    fn matches(&self, train: &Train) -> bool {
        train
            .links
            .get(self.clutch)
            .and_then(|link| link.clutch_parts())
            .is_some_and(|(a, b, _, _)| {
                a == self.shaft && a != b && a < train.shafts.len() && b < train.shafts.len()
            })
    }

    /// Set driver input from zero (released) to one (fully applied).
    pub fn set(&self, train: &mut Train, modulation: f64) -> bool {
        self.matches(train) && train.set_modulation(self.clutch, modulation)
    }

    /// Commanded limit, equivalent to Chrono's GetBrakeTorque.
    pub fn limit(&self, train: &Train) -> Option<f64> {
        if !self.matches(train) {
            return None;
        }
        clutch_limit(train, self.clutch)
    }

    /// Actual signed torque on the axle at the last successful step.
    /// A stationary wheel may require less than the commanded limit.
    pub fn axle_torque(&self, train: &Train) -> Option<f64> {
        let torque = -*train.reactions.get(self.clutch)?;
        (self.matches(train) && torque.is_finite()).then_some(torque)
    }
}
