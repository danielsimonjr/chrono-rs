//! In-process wheel rig following ChVehicleCosimDBPRigImposedSlip and the
//! Synchronize/Advance cycle of demo_VEH_Cosim_WheelRig.cpp. This prescribes
//! spindle motion at fixed height. There is no MPI transport or carrier solve.
use super::FialaTire;
use crate::{
    math::Vec3,
    terrain::{DiscContact, DiscMethod, Terrain},
};

/// Base speed at the end of the ramp.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SlipActuation {
    /// Forward speed in m/s. The wheel-rig demo limits imposed slip to 0.95.
    Linear(f64),
    /// Angular speed about the spindle's +Y axis, in rad/s.
    Angular(f64),
}

/// Prescribed left-endpoint spindle state and accumulated work in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigState {
    pub time: f64,
    pub center: Vec3,
    /// Unwrapped spin angle about +Y, in radians.
    pub angle: f64,
    /// Integrated work done on the spindle by the contact, in joules.
    pub work: f64,
}

/// One synchronized exchange. Wrenches are in world coordinates. The force
/// and moment on the spindle are reduced to its center, whereas the opposite
/// load on the terrain is reported at the contact point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigExchange {
    pub state: RigState,
    pub speed: f64,
    pub omega: f64,
    /// Nominal DBP rig slip, based on unloaded radius and target speeds.
    /// The Fiala tire internally uses instantaneous speed and loaded radius.
    pub slip: f64,
    pub contact: Option<DiscContact>,
    pub force: Vec3,
    pub moment: Vec3,
    pub terrain_force: Vec3,
    pub terrain_moment: Vec3,
    /// Contact power on the spindle in watts.
    pub power: f64,
    /// Same power evaluated at the moving tire patch. This is not work
    /// done on the stationary ground.
    pub patch_power: f64,
}

/// A prescribed spindle, a Fiala tire and a sampled road. Synchronize once
/// before each advance. A rejected operation leaves the pending load intact.
#[derive(Clone, Debug)]
pub struct SlipRig {
    tire: FialaTire,
    speed: f64,
    omega: f64,
    delay: f64,
    ramp: f64,
    state: RigState,
    pending: Option<RigExchange>,
}

impl SlipRig {
    /// Supply the initial wheel center, command, nominal slip and nonnegative
    /// delay and ramp durations in seconds. Speeds are zero through the delay.
    pub fn new(
        tire: FialaTire,
        center: Vec3,
        actuation: SlipActuation,
        slip: f64,
        delay: f64,
        ramp: f64,
    ) -> Option<Self> {
        if !tire.valid()
            || !center.is_finite()
            || !slip.is_finite()
            || delay < 0.
            || ramp < 0.
            || !(delay + ramp).is_finite()
        {
            return None;
        }
        let (speed, omega) = match actuation {
            SlipActuation::Linear(v) if slip <= 0.95 => (v, v / (tire.radius * (1. - slip))),
            SlipActuation::Linear(_) => return None,
            SlipActuation::Angular(w) => (w * tire.radius * (1. - slip), w),
        };
        if !speed.is_finite() || !omega.is_finite() || !(omega * tire.radius).is_finite() {
            return None;
        }
        Some(Self {
            tire,
            speed,
            omega,
            delay,
            ramp,
            state: RigState {
                time: 0.,
                center,
                angle: 0.,
                work: 0.,
            },
            pending: None,
        })
    }

    pub fn state(&self) -> RigState {
        self.state
    }

    /// Sample the spindle commands and terrain, then exchange equal and
    /// opposite tire loads. Later terrain changes affect only the next sample.
    pub fn synchronize(&mut self, terrain: &Terrain) -> Option<RigExchange> {
        if self.pending.is_some() {
            return None;
        }
        let state = self.state;
        let elapsed = state.time - self.delay;
        let command = |target: f64| {
            if elapsed <= 0. {
                0.
            } else if elapsed <= self.ramp {
                target * (elapsed / self.ramp)
            } else {
                target
            }
        };
        let speed = command(self.speed);
        let omega = command(self.omega);
        let slip = if self.omega.abs() > 1e-4 {
            1. - self.speed / (self.omega * self.tire.radius)
        } else {
            0.
        };
        let velocity = Vec3::X * speed;
        let spin = Vec3::Y * omega;
        let contact = terrain
            .disc_contact(
                state.center,
                Vec3::Y,
                self.tire.radius,
                self.tire.patch.width,
                DiscMethod::Single,
            )
            .ok()?;
        let (arm, force, couple) = if let Some(hit) = contact {
            let (force, couple) = self.tire.patch_wrench(
                hit,
                super::contact_axes(Vec3::Y, hit, DiscMethod::Single),
                velocity,
                omega,
            )?;
            (hit.point - state.center, force, couple)
        } else {
            (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO)
        };
        let moment = couple + arm.cross(force);
        let power = force.dot(velocity) + moment.dot(spin);
        let patch_power = force.dot(velocity + spin.cross(arm)) + couple.dot(spin);
        if !moment.is_finite() || ![slip, power, patch_power].into_iter().all(f64::is_finite) {
            return None;
        }
        let exchange = RigExchange {
            state,
            speed,
            omega,
            slip,
            contact,
            force,
            moment,
            terrain_force: -force,
            terrain_moment: -couple,
            power,
            patch_power,
        };
        self.pending = Some(exchange);
        Some(exchange)
    }

    /// Integrate the sampled velocity and power over a positive communication
    /// interval with a zero-order hold.
    pub fn advance(&mut self, dt: f64) -> Option<RigState> {
        let sample = self.pending?;
        let old = self.state;
        let state = RigState {
            time: old.time + dt,
            center: old.center + Vec3::X * (sample.speed * dt),
            angle: old.angle + sample.omega * dt,
            work: old.work + sample.power * dt,
        };
        if state.time <= old.time
            || !state.center.is_finite()
            || ![state.time, state.angle, state.work]
                .into_iter()
                .all(f64::is_finite)
        {
            return None;
        }
        self.state = state;
        self.pending = None;
        Some(state)
    }
}
