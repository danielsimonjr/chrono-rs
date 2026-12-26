//! A restart of [WheeledVehicle::synchronize] and [WheeledVehicle::advance] from a recorded state, as a replay of the
//! compiled vehicle restarts from each row of its table: the motion of the bodies, the shaft angles and speeds, the
//! tire histories, the brake commands, the transmission, the throttle of the last Synchronize and the steering
//! ChFunctionSetpoint. The configuration (parts, joints, couplings, terrain, solver) stays as installed.
use super::WheeledVehicle;
use crate::{
    joints::Joint,
    math::{Quat, Vec3},
    physics::System,
    shaft::{checkpoint::Train, SetpointState},
};

/// The motion of one body: COM position (m), rotation, COM velocity (m/s) and angular velocity in world axes (rad/s).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyMotion {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
}

/// The history of a TMeasy tire: the Dahl tread deflections `brx`, `bry` (m) and, for a wheel with the one-step force
/// lag, the force and moment of the last Advance in contact axes (`m_tireforce` of ChForceElementTire: N, N·m).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TireHistory {
    pub bristles: [f64; 2],
    pub lagged: Option<[Vec3; 2]>,
}

/// The state of a synced vehicle between Advance and the next Synchronize that the configuration does not hold.
#[derive(Clone, Debug, PartialEq)]
pub struct VehicleState {
    /// Bodies of the vehicle ([WheeledVehicle::body_range]) with their motion; the others keep theirs.
    pub bodies: Vec<(usize, BodyMotion)>,
    /// Shafts of the train with their angle (rad) and speed (rad/s).
    pub shafts: Vec<(usize, [f64; 2])>,
    /// One history for each wheel of the vehicle, in the order of its wheels, then for each outside wheel of an axle
    /// with twin wheels, left then right. Empty keeps the tires as they are, as
    /// a vehicle whose tires live elsewhere (the bypass tires of a co-simulation) needs.
    pub tires: Vec<TireHistory>,
    /// The braking input of the last Synchronize of each brake, in the order of the brakes (`GetBrakeTorque`
    /// over the largest torque; any input for a wheel without a brake): the brakes take it as their command and, with [WheeledVehicle::set_brake_lag], as
    /// the command that the next step applies. Empty keeps the brakes as they are.
    pub brakes: Vec<f64>,
    /// Gear of the automatic transmission: -1 reverse, 0 neutral, forward gears from 1. A vehicle with a simple
    /// powertrain or without one takes the state of its powertrain from
    /// [WheeledVehicle::set_simple_powertrain_state]; this gear, the shift time, the output torque and the throttle
    /// are 0 for it.
    pub gear: i32,
    /// Seconds since the last gear shift (`time - m_last_time_gearshift` of ChAutomaticTransmissionShafts).
    pub shift_elapsed: f64,
    /// `ChPowertrainAssembly::GetOutputTorque` of the last step (N·m), which the next Synchronize applies to the
    /// driveshaft.
    pub output_torque: f64,
    /// Throttle of the last Synchronize, from which `ChEngineShafts::GetOutputMotorshaftTorque` of the next one is
    /// evaluated (ChPowertrainAssembly::Synchronize reads it before setting the new throttle).
    pub throttle: f64,
    /// The ChFunctionSetpoint of the first steering motor or the displacement of a rack
    /// ([crate::drive::Drive::set_setpoint]), or None for a steering without one and for a rack whose next step takes
    /// the present input. [WheeledVehicle::set_steering_setpoint] sets those of the other steerings.
    pub steering: Option<SetpointState>,
}

/// Largest count of bodies, shafts or tires of [VehicleState::from_values]: more than any vehicle of the port has,
/// and few enough that one call stays far below the Wasm memory limit.
pub const MAX_RESTART_ITEMS: usize = 4096;

impl VehicleState {
    /// The state from the flat values of the Wasm boundary: the body count, then per body its ID, position,
    /// rotation (w, x, y, z), velocity and angular velocity; the shaft count, then per shaft its ID, angle and speed;
    /// the tire count, then per tire `brx`, `bry`, a lag flag (0 or 1) and the lagged force and moment; the brake
    /// count and the command of each brake; then gear,
    /// shift elapsed time, output torque, throttle, a steering flag (0 or 1) and the steering setpoint value, rate,
    /// clock, `last_x`, an update flag (0 or 1) and the updated value. None for a count above [MAX_RESTART_ITEMS], an
    /// ID or a flag that is not a whole number in range, or values of another length.
    pub fn from_values(values: &[f64]) -> Option<Self> {
        let mut at: usize = 0;
        let mut next = |n: usize| -> Option<&[f64]> {
            let slice = values.get(at..at.checked_add(n)?)?;
            at += n;
            Some(slice)
        };
        let whole = |x: f64, max: usize| -> Option<usize> {
            (x.fract() == 0. && x >= 0. && x <= max as f64).then_some(x as usize)
        };
        let flag = |x: f64| -> Option<bool> { (x == 0. || x == 1.).then_some(x == 1.) };
        let v = |s: &[f64], i: usize| Vec3::new(s[i], s[i + 1], s[i + 2]);
        let nb = whole(next(1)?[0], MAX_RESTART_ITEMS)?;
        let mut bodies = Vec::with_capacity(nb);
        for _ in 0..nb {
            let s = next(14)?;
            bodies.push((
                whole(s[0], usize::MAX >> 12)?,
                BodyMotion {
                    position: v(s, 1),
                    rotation: Quat::new(s[4], s[5], s[6], s[7]),
                    velocity: v(s, 8),
                    angular_velocity: v(s, 11),
                },
            ));
        }
        let ns = whole(next(1)?[0], MAX_RESTART_ITEMS)?;
        let mut shafts = Vec::with_capacity(ns);
        for _ in 0..ns {
            let s = next(3)?;
            shafts.push((whole(s[0], usize::MAX >> 12)?, [s[1], s[2]]));
        }
        let nt = whole(next(1)?[0], MAX_RESTART_ITEMS)?;
        let mut tires = Vec::with_capacity(nt);
        for _ in 0..nt {
            let s = next(9)?;
            tires.push(TireHistory {
                bristles: [s[0], s[1]],
                lagged: flag(s[2])?.then(|| [v(s, 3), v(s, 6)]),
            });
        }
        let nk = whole(next(1)?[0], MAX_RESTART_ITEMS)?;
        let brakes = next(nk)?.to_vec();
        let s = next(11)?;
        let gear = s[0];
        if gear.fract() != 0. || gear.abs() > f64::from(i32::MAX) {
            return None;
        }
        let steering = flag(s[4])?.then_some(SetpointState {
            value: s[5],
            rate: s[6],
            clock: s[7],
            last_x: s[8],
            updated: flag(s[9])?.then_some(s[10]),
        });
        let state = Self {
            bodies,
            shafts,
            tires,
            brakes,
            gear: gear as i32,
            shift_elapsed: s[1],
            output_torque: s[2],
            throttle: s[3],
            steering,
        };
        (at == values.len()).then_some(state)
    }
}

impl WheeledVehicle {
    /// Write a recorded state into the world and the train, as a restart from it needs: the motion of the listed
    /// bodies, the angle and speed of the listed shafts, the tire histories
    /// ([System::set_tmeasy_history]), the brake commands, the gear, the time since the last shift and the output
    /// torque of the automatic
    /// transmission, the throttle of the last Synchronize and the steering setpoint. Returns None, with both systems
    /// unchanged, for a body outside the vehicle, a shaft outside the train, a tire count other than zero or the wheel
    /// count,
    /// a brake count other than zero or the brake count, a brake command outside [0, 1],
    /// a value that is not finite, a rotation that is not a unit quaternion to 1e-6, a gear that the transmission does
    /// not have, a negative time since the shift, a throttle outside [0, 1], a transmission state other than 0 for a
    /// vehicle without a shaft powertrain or a
    /// steering state that its steering does not take.
    pub fn restart_from(
        &mut self,
        world: &mut System,
        train: &mut Train,
        state: &VehicleState,
    ) -> Option<()> {
        let range = self.body_range();
        let wheels: Vec<usize> = self.wheels().chain(self.outer_wheels()).collect();
        if !(state.tires.is_empty() || state.tires.len() == wheels.len())
            || !(state.shift_elapsed.is_finite() && state.shift_elapsed >= 0.)
            || !state.output_torque.is_finite()
            || !(0.0..=1.).contains(&state.throttle)
        {
            return None;
        }
        let mut scene = world.clone();
        for &(id, m) in &state.bodies {
            let norm = m.rotation.norm();
            if !range.contains(&id)
                || !(m.position.is_finite()
                    && m.velocity.is_finite()
                    && m.angular_velocity.is_finite()
                    && (norm - 1.).abs() <= 1e-6)
            {
                return None;
            }
            let body = scene.body_mut(id)?;
            body.position = m.position;
            body.orientation = m.rotation;
            body.velocity = m.velocity;
            body.angular_velocity = m.angular_velocity;
        }
        for (&wheel, tire) in wheels.iter().zip(&state.tires) {
            if !scene.set_tmeasy_history(wheel, tire.bristles, tire.lagged) {
                return None;
            }
        }
        let mut shafts = train.clone();
        if !state.brakes.is_empty() {
            let commands = &state.brakes;
            (commands.len() == 2 * self.axle_count()).then_some(())?;
            commands
                .iter()
                .all(|c| (0.0..=1.).contains(c))
                .then_some(())?;
            self.command_brakes(&mut scene, &mut shafts, commands)?;
            for (id, &command) in self.hub_brake_ids().zip(commands) {
                let Some(id) = id else { continue };
                let Some(Joint::Drive(drive)) = scene.joints.get_mut(id) else {
                    return None;
                };
                if drive.stale_residual() && !drive.set_brake_lagged_command(Some(command)) {
                    return None;
                }
            }
        }
        // The inputs that a rack and the chassis loads hold belong to the motion before the restart. The
        // setpoint of a rack gives the input of its last step.
        for steering in self.steerings() {
            if let Some(Joint::Drive(drive)) = scene.joints.get_mut(steering.actuator()) {
                drive.forget_rack_input();
            }
        }
        match (
            state.steering,
            scene.joints.get_mut(self.car.steering.actuator()),
        ) {
            (None, _) => {}
            (Some(setpoint), Some(Joint::Drive(drive))) => {
                drive.set_setpoint(setpoint).then_some(())?
            }
            _ => return None,
        }
        for &(id, [angle, speed]) in &state.shafts {
            let shaft = shafts.shafts.get_mut(id)?;
            if !(angle.is_finite() && speed.is_finite()) {
                return None;
            }
            (shaft.angle, shaft.speed) = (angle, speed);
        }
        let torques = match &self.power {
            Some(power) => {
                let gearbox = shafts.transmissions.get_mut(power.transmission)?;
                let gears = i32::try_from(gearbox.forward.len()).ok()?;
                if !(-1..=gears).contains(&state.gear) {
                    return None;
                }
                gearbox.gear = state.gear;
                gearbox.elapsed = state.shift_elapsed;
                gearbox.output_torque = state.output_torque;
                shafts.engines.get_mut(power.engine)?.throttle = state.throttle;
                // The recorded state is one at the end of a step: its torques are those of the last update
                // ([Self::set_powertrain_lag]).
                Some(power.element_torques(&shafts)?)
            }
            None => {
                let idle = [state.shift_elapsed, state.output_torque, state.throttle];
                if state.gear != 0 || idle != [0.; 3] {
                    return None;
                }
                None
            }
        };
        *world = scene;
        *train = shafts;
        self.last_update = torques;
        self.forget_loads();
        Some(())
    }
}
