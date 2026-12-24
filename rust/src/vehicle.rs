//! Planar HMMWV with four spinning wheels. Parameters follow the chassis,
//! reduced suspension, wheels, Fiala tires, simple brakes, simple engine,
//! CVT and simple driveline in src/chrono_models/vehicle/hmmwv.
//!
//! Ackermann steering and static axle loads are the default. Enabling the
//! optional suspension adds heave, pitch, roll and four vertical wheel DOFs.
//! Aerodynamics and reverse gears are omitted. Each contact samples its own road friction.
//! All wheel arrays use front left, front right, rear left, rear right order.

use crate::functions::sine_step;
use crate::math::Vec3;
use crate::powertrain::{Cvt, DriveMode, Driveline, SimpleEngine};
use crate::suspension::Suspension;
use crate::tire::Fiala;

const WHEELBASE: f64 = 3.378;
const HALF_TRACK: f64 = 35.815 * 0.0254;
pub(crate) const CORNER_MASS: f64 = 18.8 + 37.6 + (60.0 + 35.0) * 0.45359237;
const MASS: f64 = 2086.52 + 4.0 * CORNER_MASS;
pub(crate) const CG: f64 = 0.056 * 2086.52 / MASS;
const FRONT: f64 = WHEELBASE * 0.5 - CG;
const REAR: f64 = WHEELBASE * 0.5 + CG;
const YAW_INERTIA: f64 = 3570.20
    + 2086.52 * (0.056 - CG) * (0.056 - CG)
    + 2.0 * CORNER_MASS * (FRONT * FRONT + REAR * REAR + 2.0 * HALF_TRACK * HALF_TRACK)
    + 4.0 * (0.4634 + 3.84 + 1.0 + 5.0);
const SPIN_INERTIA: f64 = 0.6243 + 6.69 + 1.0 + 0.4;
const FINAL_RATIO: f64 = 0.25;
pub(crate) const OFFSETS: [Vec3; 4] = [
    Vec3::new(FRONT, HALF_TRACK, 0.0),
    Vec3::new(FRONT, -HALF_TRACK, 0.0),
    Vec3::new(-REAR, HALF_TRACK, 0.0),
    Vec3::new(-REAR, -HALF_TRACK, 0.0),
];

pub(crate) fn load(i: usize) -> f64 {
    let arm = if i < 2 { REAR } else { FRONT };
    MASS * 9.81 * arm / (2.0 * WHEELBASE)
}

pub(crate) fn radius(i: usize) -> f64 {
    0.47 - load(i) / 580000.0
}

fn rotate(v: Vec3, angle: f64) -> Vec3 {
    let (s, c) = angle.sin_cos();
    Vec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    InvalidState,
    InvalidInput,
    InvalidStep,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidState => "invalid planar vehicle state",
            Self::InvalidInput => "invalid steering, throttle, braking or wheel friction",
            Self::InvalidStep => "time step must advance time by at most one second",
        })
    }
}
impl std::error::Error for Error {}

#[derive(Clone, Debug)]
pub struct Vehicle {
    /// World coordinates in meters. Vertical motion follows the sprung body.
    pub position: Vec3,
    /// Center-of-mass velocity expressed in body axes (x forward, y left).
    pub velocity: Vec3,
    /// Inertial acceleration expressed in body axes, in m/s².
    pub acceleration: Vec3,
    /// Counterclockwise heading in radians from world +X.
    pub yaw: f64,
    pub yaw_rate: f64,
    /// Positive spin corresponds to rolling forward, in rad/s.
    pub wheel_speeds: [f64; 4],
    pub time: f64,
    pub suspension: Option<Suspension>,
    engine: SimpleEngine,
    cvt: Cvt,
    driveline: Driveline,
}

impl Default for Vehicle {
    fn default() -> Self {
        Self::new(Vec3::ZERO, 0.0, 0.0).unwrap()
    }
}

impl Vehicle {
    /// Start in straight-line free rolling at a signed longitudinal speed (m/s).
    pub fn new(position: Vec3, yaw: f64, speed: f64) -> Result<Self, Error> {
        let start = 2.0 / (0.2 * 0.42);
        let vehicle = Self {
            position,
            yaw,
            velocity: Vec3::X * speed,
            acceleration: Vec3::ZERO,
            yaw_rate: 0.0,
            wheel_speeds: std::array::from_fn(|i| speed / radius(i)),
            time: 0.0,
            suspension: None,
            engine: SimpleEngine::new(330.0, 110000.0, 10000.0).unwrap(),
            cvt: Cvt::new(start, 0.1708, 10.0 * start, 1.5361, 0.8).unwrap(),
            driveline: Driveline::new(0.5, [FINAL_RATIO; 2], [2.0; 2]).unwrap(),
        };
        vehicle.validate()?;
        Ok(vehicle)
    }

    fn validate(&self) -> Result<(), Error> {
        if !self.position.is_finite()
            || !self.velocity.is_finite()
            || (self.suspension.is_none() && self.velocity.z != 0.0)
            || !self.acceleration.is_finite()
            || !self.yaw.is_finite()
            || !self.yaw_rate.is_finite()
            || !self.wheel_speeds.iter().all(|w| w.is_finite())
            || !self.time.is_finite()
        {
            return Err(Error::InvalidState);
        }
        Ok(())
    }

    pub fn speed(&self) -> f64 {
        crate::math::hypot(self.velocity.x, self.velocity.y)
    }

    /// Activate vertical dynamics at static equilibrium relative to the supplied
    /// four road heights. Re-enabling resets suspension travel and vertical rates.
    pub fn enable_suspension(&mut self, heights: [f64; 4]) -> Result<(), Error> {
        self.suspension = Some(Suspension::new(heights)?);
        self.velocity.z = 0.0;
        self.acceleration.z = 0.0;
        Ok(())
    }

    /// Return to the static axle model at the current vehicle elevation.
    pub fn disable_suspension(&mut self) {
        self.suspension = None;
        self.velocity.z = 0.0;
        self.acceleration.z = 0.0;
    }

    /// Wheel centers in world coordinates. Static mode uses vehicle elevation.
    pub fn wheel_positions(&self) -> [Vec3; 4] {
        std::array::from_fn(|i| {
            let mut p = self.position + rotate(OFFSETS[i], self.yaw);
            if let Some(s) = &self.suspension {
                p.z = s.wheel_heights[i];
            }
            p
        })
    }

    /// Advance up to one second with constant driver inputs and road friction.
    /// Steering is in `[-1,1]` with positive left. Throttle and braking are in
    /// `[0,1]`. Road friction must be finite and nonnegative and is capped at 1
    /// for the Fiala tire. Errors leave the state unchanged.
    pub fn step(&mut self, dt: f64, inputs: [f64; 3], friction: [f64; 4]) -> Result<(), Error> {
        let heights = self.suspension.as_ref().map_or([0.0; 4], |s| s.road);
        self.step_on_terrain(dt, inputs, friction, heights)
    }

    /// Hold the road height at each contact over the step. Elevations are
    /// ignored until vertical dynamics are enabled with `enable_suspension`.
    pub fn step_on_terrain(
        &mut self,
        dt: f64,
        inputs: [f64; 3],
        friction: [f64; 4],
        heights: [f64; 4],
    ) -> Result<(), Error> {
        let end = self.time + dt;
        if !end.is_finite() || end <= self.time || dt > 1.0 {
            return Err(Error::InvalidStep);
        }
        if !(-1.0..=1.0).contains(&inputs[0])
            || !inputs[1..].iter().all(|v| (0.0..=1.0).contains(v))
            || friction.iter().any(|&v| !v.is_finite() || v < 0.0)
        {
            return Err(Error::InvalidInput);
        }
        self.validate()?;
        let friction = friction.map(|mu| mu.min(1.0));
        // Short substeps resolve the stiff slip/spin coupling even near rest.
        let steps = (dt / 0.00025).ceil() as usize;
        let h = dt / steps as f64;
        let mut next = self.clone();
        if let Some(s) = &mut next.suspension {
            if !heights.iter().all(|h| h.is_finite()) {
                return Err(Error::InvalidInput);
            }
            s.update_loads(heights)?;
        }
        let tangent = (inputs[0] * 30.23_f64.to_radians()).tan();
        let steering = OFFSETS.map(|r| {
            if r.x > 0.0 {
                (WHEELBASE * tangent).atan2(WHEELBASE - r.y * tangent)
            } else {
                0.0
            }
        });
        for _ in 0..steps {
            next.advance(h, steering, inputs[1], inputs[2], friction)?;
        }
        next.time = end;
        *self = next;
        Ok(())
    }

    fn advance(
        &mut self,
        dt: f64,
        steering: [f64; 4],
        throttle: f64,
        braking: f64,
        friction: [f64; 4],
    ) -> Result<(), Error> {
        // Use wheel speed divided by the reduction ratio for power consistency
        // with spindle_torques, which also divides torque by this ratio.
        let shaft = self.wheel_speeds.iter().sum::<f64>() / (4.0 * FINAL_RATIO);
        let drive = self
            .cvt
            .drive(&self.engine, shaft, throttle, DriveMode::Forward);
        let torques = self
            .driveline
            .spindle_torques(drive.shaft_torque, self.wheel_speeds)
            .unwrap_or([0.0; 4]);
        let mut total = Vec3::ZERO;
        let mut moment = 0.0;
        for (i, r) in OFFSETS.into_iter().enumerate() {
            let velocity = self.velocity + Vec3::Z.cross(r) * self.yaw_rate;
            let local = rotate(velocity, -steering[i]);
            let omega = self.wheel_speeds[i];
            let (normal, rolling_radius) = match &self.suspension {
                Some(s) => (s.normal_loads[i], s.rolling_radius(i)),
                None => (load(i), radius(i)),
            };
            let [fx, fy, mz] = patch(local, omega * rolling_radius, normal, friction[i]);
            let force = rotate(Vec3::new(fx, fy, 0.0), steering[i]);
            total += force;
            moment += r.cross(force).z + mz;
            let rolling = sine_step(local.x.abs(), 0.125, 0.0, 0.5, 1.0)[0] * 0.015 * normal;
            let free = omega + dt * (torques[i] - fx * rolling_radius) / SPIN_INERTIA;
            // Resist impending spin without allowing the brake to reverse it.
            let reduction = dt * (4000.0 * braking + rolling) / SPIN_INERTIA;
            self.wheel_speeds[i] = free.signum() * (free.abs() - reduction).max(0.0);
        }
        self.acceleration = total / MASS;
        if let Some(s) = &mut self.suspension {
            self.acceleration.z = s.advance(dt, total)?;
        }
        self.yaw_rate += dt * moment / YAW_INERTIA;
        let delta = dt * self.yaw_rate;
        let mut advanced = self.velocity + self.acceleration * dt;
        if let Some(s) = &self.suspension {
            advanced.z = s.heave_rate;
        }
        self.position += rotate(advanced, self.yaw) * dt;
        self.velocity = rotate(advanced, -delta);
        self.yaw += delta;
        self.validate()
    }
}

fn patch(velocity: Vec3, ground_speed: f64, load: f64, mu: f64) -> [f64; 3] {
    if mu == 0.0 {
        return [0.0; 3];
    }
    // Regularize contact slip at standstill. Scale the effective load so
    // Fiala's transition thresholds also respond to local road friction.
    let denominator = velocity.x.abs().max(1.5);
    let kappa = (ground_speed - velocity.x) / denominator;
    let alpha = velocity.y.atan2(denominator);
    let tire = Fiala::HMMWV;
    let [fx, fy, mz] = tire.patch_forces(kappa, alpha, load * mu / tire.mu_0, tire.mu_0);
    let demand = crate::math::hypot(fx, fy);
    let scale = if demand > 0.0 {
        (mu * load / demand).min(1.0)
    } else {
        1.0
    };
    [fx * scale, fy * scale, mz * scale]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn launches_from_rest_and_brakes_without_reversing() {
        let mut v = Vehicle::default();
        v.step(1.0, [0.0, 1.0, 0.0], [0.8; 4]).unwrap();
        assert!(v.speed() > 3.0 && v.speed() < 6.0);
        assert!(v.position.x > 1.0);
        assert_eq!(v.yaw, 0.0);
        assert!(v.wheel_speeds.iter().all(|&w| w > 0.0));
        let initial = v.position.x;
        for _ in 0..3 {
            v.step(1., [0., 0., 1.], [0.8; 4]).unwrap();
            assert!(v.velocity.x >= 0.);
        }
        assert!(v.position.x > initial && v.speed() < 1e-7);
        assert_eq!(v.wheel_speeds, [0.; 4]);
        assert_eq!(v.time, 4.);
    }

    #[test]
    fn steering_left_and_right_give_mirrored_trajectories() {
        let mut left = Vehicle::new(Vec3::ZERO, 0., 8.).unwrap();
        let mut right = left.clone();
        left.step(1., [0.3, 0., 0.], [0.8; 4]).unwrap();
        right.step(1., [-0.3, 0., 0.], [0.8; 4]).unwrap();
        assert!(left.position.y > 0.5 && left.yaw > 0.1);
        assert!((left.position.y + right.position.y).abs() < 1e-8);
        assert!((left.yaw + right.yaw).abs() < 1e-8);
        assert!(left.wheel_speeds[0] < left.wheel_speeds[1]);
    }

    #[test]
    fn split_friction_braking_yaws_toward_high_grip_side() {
        let mut v = Vehicle::new(Vec3::ZERO, 0., 10.).unwrap();
        v.step(0.2, [0., 0., 1.], [0.8, 0.1, 0.8, 0.1]).unwrap();
        assert!(v.yaw_rate > 0.1 && v.acceleration.x < 0.);
        let mut ice = Vehicle::default();
        ice.step(0.2, [0., 1., 0.], [0.; 4]).unwrap();
        assert!(ice.wheel_speeds[0] > 0.);
        assert_eq!(ice.speed(), 0.);
    }

    #[test]
    fn world_heading_and_failed_inputs() {
        let p = Vec3::new(4., 7., 3.);
        let mut v = Vehicle::new(p, std::f64::consts::FRAC_PI_2, 5.).unwrap();
        let [fl, fr, rl, _] = v.wheel_positions();
        assert!(fl.x < fr.x && fl.y > rl.y);
        assert_eq!(
            v.step(0.01, [0., 1., 0.], [f64::NAN; 4]),
            Err(Error::InvalidInput)
        );
        assert_eq!(v.step(-0.01, [0.; 3], [0.8; 4]), Err(Error::InvalidStep));
        assert_eq!(v.position, p);
        assert_eq!(v.time, 0.);
        v.step(0.2, [0.; 3], [0.8; 4]).unwrap();
        assert!((v.position.y - 8.).abs() < 0.02);
        assert_eq!(v.position.z, p.z);
    }
}
