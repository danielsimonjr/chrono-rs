//! In-process wheel rig following ChVehicleCosimDBPRigImposedSlip and the
//! Synchronize/Advance cycle of demo_VEH_Cosim_WheelRig.cpp. Both prescribed-height
//! and vertically free rigs run in-process without an MPI transport.
use super::FialaTire;
use crate::{
    math::Vec3,
    terrain::{DiscContact, DiscMethod, Terrain},
    vehicle_cosim::{imposed_speeds, rig_slip, ImposedSlipActuation, RampToConstant},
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
            SlipActuation::Linear(v) if slip <= 0.95 => {
                imposed_speeds(ImposedSlipActuation::SetLinVel, v, slip, tire.radius)
            }
            SlipActuation::Linear(_) => return None,
            SlipActuation::Angular(w) => {
                imposed_speeds(ImposedSlipActuation::SetAngVel, w, slip, tire.radius)
            }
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
        let (speed, omega) = self.commands(self.state.time);
        let sample = self.sample(terrain, self.state, speed, omega, 0.)?;
        self.pending = Some(sample);
        Some(sample)
    }

    // The motor functions of ChVehicleCosimDBPRigImposedSlip.
    fn commands(&self, time: f64) -> (f64, f64) {
        let command = |target| RampToConstant::new(target, self.delay, self.ramp).value(time);
        (command(self.speed), command(self.omega))
    }

    fn sample(
        &self,
        terrain: &Terrain,
        state: RigState,
        speed: f64,
        omega: f64,
        heave: f64,
    ) -> Option<RigExchange> {
        let slip = rig_slip(self.speed, self.omega, self.tire.radius);
        let velocity = Vec3::new(speed, 0., heave);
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

/// Independently subcycled nodes of an in-process imposed-slip rig.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigParticipant {
    Chassis,
    Tire,
    Terrain,
}

/// SI quantities. The chassis clock is `spindle.time`. The sampled tire work
/// and terrain impulse follow their own clocks. Applied work (`spindle.work`)
/// uses actual end-of-substep velocities and the applied generalized loads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarrierState {
    pub spindle: RigState,
    pub speed: f64,
    pub vertical_speed: f64,
    pub omega: f64,
    /// ChVehicleCosimDBPRigImposedSlip::GetDBP, positive in traction.
    pub drawbar_pull: f64,
    /// Drive torque about world +Y.
    pub motor_torque: f64,
    pub tire_time: f64,
    pub terrain_time: f64,
    pub tire_work: f64,
    pub terrain_impulse: Vec3,
    /// None when all three participants are ready to exchange again.
    pub deadline: Option<f64>,
}

/// Planar ChVehicleCosimRigNode with a freely sliding vertical carriage,
/// imposed +X translation and +Y spin. The horizontal slider adds 10 kg
/// to the drive inertia only. Bearings constrain all other coordinates.
#[derive(Clone, Debug)]
pub struct CarrierRig {
    command: SlipRig,
    mass: f64,
    inertia: f64,
    gravity: f64,
    state: CarrierState,
    sample: Option<RigExchange>,
    cached: Option<RigExchange>,
}

impl CarrierRig {
    /// Start from an unused command profile. Supply the supported mass
    /// (including wheel and tire), spindle inertia about +Y and signed gravity Z.
    pub fn new(command: SlipRig, mass: f64, inertia: f64, gravity: f64) -> Option<Self> {
        if command.pending.is_some()
            || command.state.time != 0.
            || mass <= 0.
            || inertia <= 0.
            || ![mass, inertia, gravity].into_iter().all(f64::is_finite)
        {
            return None;
        }
        let state = CarrierState {
            spindle: command.state,
            speed: 0.,
            vertical_speed: 0.,
            omega: 0.,
            drawbar_pull: 0.,
            motor_torque: 0.,
            tire_time: 0.,
            terrain_time: 0.,
            tire_work: 0.,
            terrain_impulse: Vec3::ZERO,
            deadline: None,
        };
        Some(Self {
            command,
            mass,
            inertia,
            gravity,
            state,
            sample: None,
            cached: None,
        })
    }

    pub fn state(&self) -> CarrierState {
        self.state
    }

    /// Exchange once at a common time. Changes to the road take effect only
    /// at the next exchange. The Fiala and rigid-road laws are memoryless.
    pub fn synchronize(&mut self, terrain: &Terrain, interval: f64) -> Option<RigExchange> {
        let s = self.state;
        let end = s.spindle.time + interval;
        if s.deadline.is_some() || !end.is_finite() || end <= s.spindle.time {
            return None;
        }
        let sample = self
            .command
            .sample(terrain, s.spindle, s.speed, s.omega, s.vertical_speed)?;
        self.sample = Some(sample);
        self.state.deadline = Some(end);
        Some(sample)
    }

    /// Each participant must reach the end of the exchange before another
    /// begins. Reject oversteps, stalled clocks and invalid updates atomically.
    pub fn advance(&mut self, participant: RigParticipant, dt: f64) -> Option<CarrierState> {
        let sample = self.sample?;
        let mut s = self.state;
        let end = s.deadline?;
        let time = match participant {
            RigParticipant::Chassis => s.spindle.time,
            RigParticipant::Tire => s.tire_time,
            RigParticipant::Terrain => s.terrain_time,
        };
        let mut next = time + dt;
        if time >= end || !next.is_finite() || next <= time {
            return None;
        }
        // Snap a final substep within rounding error of the communication boundary.
        if (next - end).abs() <= 4. * f64::EPSILON * end {
            next = end;
        }
        if next > end {
            return None;
        }
        let h = next - time;
        match participant {
            RigParticipant::Tire => {
                s.tire_work += h * sample.patch_power;
                if !s.tire_work.is_finite() {
                    return None;
                }
                s.tire_time = next;
            }
            RigParticipant::Terrain => {
                s.terrain_impulse += sample.terrain_force * h;
                if !s.terrain_impulse.is_finite() {
                    return None;
                }
                s.terrain_time = next;
            }
            RigParticipant::Chassis => {
                // Chrono's ChLoadContainer updates after the solve. At a new
                // exchange the first substep sees the previous force, still
                // applied at its original world-space point.
                let applied = self.cached.unwrap_or(sample);
                let old = s.spindle;
                let arm = applied.state.center - old.center;
                let torque = applied.moment.y + arm.cross(applied.force).y;
                let (speed, omega) = self.command.commands(time);
                // Only the horizontal carrier starts with the target speed.
                let startup = if time == 0. {
                    10. * self.command.speed
                } else {
                    0.
                };
                s.drawbar_pull =
                    applied.force.x + ((self.mass + 10.) * (s.speed - speed) + startup) / h;
                s.motor_torque = self.inertia * (omega - s.omega) / h - torque;
                s.speed = speed;
                s.omega = omega;
                s.vertical_speed += h * (applied.force.z / self.mass + self.gravity);
                let v = Vec3::new(speed, 0., s.vertical_speed);
                s.spindle = RigState {
                    time: next,
                    center: old.center + v * h,
                    angle: old.angle + h * omega,
                    work: old.work + h * (v.dot(applied.force) + torque * omega),
                };
                if !s.spindle.center.is_finite()
                    || ![
                        s.spindle.angle,
                        s.spindle.work,
                        s.drawbar_pull,
                        s.motor_torque,
                        s.vertical_speed,
                    ]
                    .into_iter()
                    .all(f64::is_finite)
                {
                    return None;
                }
                self.cached = Some(sample);
            }
        }
        if s.spindle.time == end && s.tire_time == end && s.terrain_time == end {
            s.deadline = None;
            self.sample = None;
        }
        self.state = s;
        Some(s)
    }
}
