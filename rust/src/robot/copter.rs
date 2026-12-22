//! Multirotor following `Copter<nop>` and `Little_Hexy`
//! (`src/chrono_models/robot/copters`).
//!
//! A chassis carries `n` propellers. Each propeller is a rigid body on a
//! revolute joint with a speed motor about the axis `up`. The sign of the axis
//! follows the `clockwise` flag. Control inputs are fractions in [-1, 1] of the
//! maximum propeller speed. `update` applies, for each propeller with speed
//! `rps` in rev/s, a thrust of `Ct rho rps^2 Dp^4` along `up` and a back
//! torque of `Cp rho rps^2 Dp^5 / 2 pi` about `up` (`-up` when counterclockwise)
//! in the propeller frame, plus a linear drag `0.5 Cd S rho v^2` on the chassis
//! against its velocity. A load that `update` computes acts from the next step,
//! as a `ChForce` of the C++ does. The air data follow the standard lapse rate of
//! 6.5 K per km.
//!
//! The C++ class does not update the air density with altitude: `rho` stays at
//! its initial 1.225 kg/m^3 while temperature and pressure change.
//! `SetGroundAirDensity` ignores its argument and assigns `rho0 = rho`.
//! Here the density is also constant, as compiled, and `set_ground_air_density`
//! stores its argument as documented. The C++ never attaches the drag force to
//! the chassis (`Copter.h:258-261`), so its drag is computed and does not act;
//! here it acts unless `set_compiled_quirks(true)`. Units are SI. Propeller speeds are in rad/s
//! in the motors and in rev/s in the thrust law.
//!
//! The C++ propeller motor is a `ChLinkMotorRotationSpeed`: six mate rows and
//! a hidden one-degree variable of unit mass whose "velocity" state `aux_dt`
//! is the motor angle, integrated as `aux_dt += h * speed` each step. The rz
//! row holds the propeller at that angle (residual `C / h`, rate term
//! `-speed / 2` on the half-angle quaternion component), so angle drift is
//! corrected. Here the motor is the same joint, `Joint::rotation_speed`.

use crate::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_6, TAU};
use std::fmt;

const SOLVER_SWEEPS: usize = 2000;

/// Reason a copter cannot be built or advanced.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CopterError {
    /// A pose, mass, inertia or coefficient is invalid.
    Spec,
    /// The time step is not positive and finite, or the step failed.
    Step,
}

impl fmt::Display for CopterError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CopterError::Spec => f.write_str("the copter description is invalid"),
            CopterError::Step => f.write_str("the time step failed"),
        }
    }
}

impl std::error::Error for CopterError {}

/// Propeller data of `SetPropellerData`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Propeller {
    /// Mass in kg.
    pub mass: f64,
    /// Principal inertia in kg m^2.
    pub inertia: Vec3,
    /// Diameter in m.
    pub diameter: f64,
    /// Thrust coefficient.
    pub thrust_coeff: f64,
    /// Power coefficient.
    pub power_coeff: f64,
    /// Maximum speed in rev/min.
    pub max_rpm: f64,
}

/// Description of a multirotor.
#[derive(Clone, Debug, PartialEq)]
pub struct CopterSpec {
    /// Chassis mass in kg.
    pub chassis_mass: f64,
    /// Chassis principal inertia in kg m^2.
    pub chassis_inertia: Vec3,
    /// Propeller data shared by all propellers.
    pub propeller: Propeller,
    /// Propeller positions relative to the chassis center of mass in m.
    pub positions: Vec<Vec3>,
    /// True for a clockwise propeller.
    pub clockwise: Vec<bool>,
    /// True when the vertical axis is z, false for y.
    pub z_up: bool,
}

impl CopterSpec {
    /// `Little_Hexy`: six propellers on a circle of 0.762 m at 0.279 m height.
    pub fn little_hexy() -> CopterSpec {
        CopterSpec {
            chassis_mass: 13.83457,
            chassis_inertia: Vec3::new(1.264, 1.277, 1.541),
            propeller: Propeller {
                mass: 0.126,
                inertia: Vec3::new(0.004739, 0.004739, 0.004739),
                diameter: 0.6718,
                thrust_coeff: 0.0587,
                power_coeff: 0.018734,
                max_rpm: 4468.,
            },
            positions: (0..6)
                .map(|i| {
                    let angle = i as f64 * FRAC_PI_3 + FRAC_PI_6;
                    Vec3::new(angle.cos() * 0.762, angle.sin() * 0.762, 0.279)
                })
                .collect(),
            clockwise: [false, true, false, true, false, true].to_vec(),
            z_up: true,
        }
    }
}

/// Multirotor in a rigid-body system.
#[derive(Clone, Debug)]
pub struct Copter {
    system: System,
    spec: CopterSpec,
    up: Vec3,
    // Joint index of each speed motor, initial motor frame rotation of each propeller.
    motors: Vec<usize>,
    rotations: Vec<Quat>,
    fraction: Vec<f64>,
    thrust: Vec<f64>,
    torque: Vec<f64>,
    drag: f64,
    drag_direction: Vec3,
    // Loads that act in the next step, as the `ChForce` objects of the C++:
    // force and torque of each propeller, and the chassis drag force.
    baked: Vec<(Vec3, Vec3)>,
    baked_drag: Vec3,
    rho: f64,
    rho0: f64,
    pressure: f64,
    pressure0: f64,
    altitude: f64,
    altitude0: f64,
    temp: f64,
    temp0: f64,
    h0: f64,
    cd: f64,
    surface: f64,
    compiled_quirks: bool,
}

impl Copter {
    /// Builds the copter with the chassis at `position`. The solver is
    /// `ChSolverPSOR` with 2000 sweeps and tolerance zero.
    pub fn new(spec: CopterSpec, position: Vec3, gravity: Vec3) -> Result<Copter, CopterError> {
        let p = spec.propeller;
        let n = spec.positions.len();
        let valid = n > 0
            && spec.clockwise.len() == n
            && position.is_finite()
            && gravity.is_finite()
            && [spec.chassis_mass, p.mass, p.diameter, p.max_rpm]
                .iter()
                .all(|v| v.is_finite() && *v > 0.)
            && [spec.chassis_inertia, p.inertia]
                .iter()
                .all(|i| i.is_finite() && i.x > 0. && i.y > 0. && i.z > 0.)
            && p.thrust_coeff.is_finite()
            && p.power_coeff.is_finite()
            && spec.positions.iter().all(|v| v.is_finite());
        if !valid {
            return Err(CopterError::Spec);
        }
        let up = if spec.z_up { Vec3::Z } else { Vec3::Y };
        let mut system = System::new(gravity);
        let settings = ChronoPsor {
            max_iterations: SOLVER_SWEEPS,
            tolerance: 0.,
            ..Default::default()
        };
        if !system.set_nsc(Some(Nsc::default())) || !system.set_chrono_psor_settings(settings) {
            return Err(CopterError::Spec);
        }
        system.joint_solver = Solver::ChronoPsor;
        let mut chassis = Body::new(spec.chassis_mass, position).map_err(|_| CopterError::Spec)?;
        chassis.inertia = spec.chassis_inertia;
        system.add_body(chassis);
        let mut joints = Vec::with_capacity(2 * n);
        let mut motors = Vec::with_capacity(n);
        let mut rotations = Vec::with_capacity(n);
        let flip = Quat::from_axis_angle(Vec3::X, std::f64::consts::PI);
        // Q_ROTATE_Y_TO_Z turns the y axis into the z axis.
        let y_to_z = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        for (i, offset) in spec.positions.iter().enumerate() {
            let at = position + *offset;
            let mut prop = Body::new(p.mass, at).map_err(|_| CopterError::Spec)?;
            prop.inertia = p.inertia;
            system.add_body(prop);
            let mut rotation = if spec.z_up { Quat::IDENTITY } else { y_to_z };
            if spec.clockwise[i] {
                rotation = flip * rotation;
            }
            let frame = Frame::new(at, rotation);
            let bodies = system.bodies();
            let prop_id = i + 1;
            joints.push(
                Joint::rotation_speed(prop_id, 0, frame, 0., 0., bodies)
                    .ok_or(CopterError::Spec)?,
            );
            motors.push(joints.len() - 1);
            rotations.push(rotation);
        }
        system.joints = joints;
        let h0 = position.dot(up);
        Ok(Copter {
            system,
            up,
            motors,
            rotations,
            fraction: vec![0.; n],
            thrust: vec![0.; n],
            torque: vec![0.; n],
            drag: 0.,
            drag_direction: Vec3::ZERO,
            baked: vec![(Vec3::ZERO, Vec3::ZERO); n],
            baked_drag: Vec3::ZERO,
            rho: 1.225,
            rho0: 1.225,
            pressure: 101325.,
            pressure0: 101325.,
            altitude: 0.,
            altitude0: 0.,
            temp: 298.,
            temp0: 298.,
            h0,
            compiled_quirks: false,
            cd: 0.,
            surface: 0.,
            spec,
        })
    }

    /// `Little_Hexy` with its chassis at `position`.
    pub fn little_hexy(position: Vec3, gravity: Vec3) -> Result<Copter, CopterError> {
        Copter::new(CopterSpec::little_hexy(), position, gravity)
    }

    /// Number of propellers.
    pub fn propellers(&self) -> usize {
        self.spec.positions.len()
    }

    /// Chassis (index 0) and propeller bodies.
    pub fn bodies(&self) -> &[Body] {
        self.system.bodies()
    }

    /// World frame of the motor axis of propeller `i`, at its center.
    pub fn motor_frame(&self, i: usize) -> Option<Frame> {
        let prop = self.system.body(i + 1)?;
        let q = prop.orientation;
        // The motor frame is the initial one, carried by the propeller.
        let rotation = q * self.initial_rotation(i)?;
        Some(Frame::new(prop.position, rotation))
    }

    fn initial_rotation(&self, i: usize) -> Option<Quat> {
        self.rotations.get(i).copied()
    }

    /// `SetLinearDragCoeff` and `SetLinearDragSurf`.
    pub fn set_linear_drag(&mut self, coefficient: f64, surface: f64) -> bool {
        if !(coefficient.is_finite() && surface.is_finite()) {
            return false;
        }
        self.cd = coefficient;
        self.surface = surface;
        true
    }

    /// `SetInitAltitude`.
    pub fn set_init_altitude(&mut self, altitude: f64) {
        self.altitude0 = altitude;
    }

    /// `SetGroundTemperature` in K.
    pub fn set_ground_temperature(&mut self, temperature: f64) {
        self.temp0 = temperature;
    }

    /// `SetTemperature` in K.
    pub fn set_temperature(&mut self, temperature: f64) {
        self.temp = temperature;
    }

    /// `SetGroundPressure` in Pa.
    pub fn set_ground_pressure(&mut self, pressure: f64) {
        self.pressure0 = pressure;
    }

    /// `SetGroundAirDensity` in kg/m^3, stored as documented. The thrust
    /// law keeps using the density `air_density`, which never changes.
    pub fn set_ground_air_density(&mut self, density: f64) {
        self.rho0 = density;
    }

    /// Fraction of the maximum speed of each propeller.
    pub fn fractions(&self) -> &[f64] {
        &self.fraction
    }

    fn command(&mut self, inputs: &[f64], incremental: bool) -> Result<(), CopterError> {
        if inputs.len() != self.propellers() || !inputs.iter().all(|v| v.is_finite()) {
            return Err(CopterError::Spec);
        }
        let rps_max = self.spec.propeller.max_rpm / 60.;
        for (i, input) in inputs.iter().enumerate() {
            let base = if incremental { self.fraction[i] } else { 0. };
            self.fraction[i] = (base + input).clamp(-1., 1.);
            let speed = self.fraction[i] * rps_max * TAU;
            if let Some(motor) = self.system.joints.get_mut(self.motors[i]) {
                motor.set_rotation_speed(speed);
            }
        }
        Ok(())
    }

    /// `ControlIncremental`: adds the inputs to the fractions, clamped to [-1, 1].
    /// Rejects a wrong length or a non-finite input and changes nothing.
    pub fn control_incremental(&mut self, inputs: &[f64]) -> Result<(), CopterError> {
        self.command(inputs, true)
    }

    /// `ControlAbsolute`: sets the fractions, clamped to [-1, 1].
    /// Rejects a wrong length or a non-finite input and changes nothing.
    pub fn control_absolute(&mut self, inputs: &[f64]) -> Result<(), CopterError> {
        self.command(inputs, false)
    }

    /// Measured speed of motor `i` in rad/s, as `GetMotorAngleDt`.
    pub fn motor_speed(&self, i: usize) -> Option<f64> {
        self.system
            .joints
            .get(*self.motors.get(i)?)?
            .rotation_speed_rate(self.system.bodies())
    }

    /// Thrust magnitudes in N, back torque magnitudes in N m and the drag
    /// magnitude in N of the last `update`.
    pub fn loads(&self) -> (&[f64], &[f64], f64) {
        (&self.thrust, &self.torque, self.drag)
    }

    /// `GetAltitude`, `GetTemperature`, `GetAirPressure` and `GetAirDensity`.
    pub fn air(&self) -> [f64; 4] {
        [self.altitude, self.temp, self.pressure, self.rho]
    }

    /// `GetGroundAirDensity`.
    pub fn ground_air_density(&self) -> f64 {
        self.rho0
    }

    /// `Update`: sets thrusts, back torques and drag from the current speeds
    /// and refreshes the air data. Call it before each `step`.
    pub fn update(&mut self) {
        let rates: Vec<f64> = (0..self.propellers())
            .map(|i| self.motor_speed(i).unwrap_or(0.))
            .collect();
        let chassis = &self.system.bodies()[0];
        let (velocity, position) = (chassis.velocity, chassis.position);
        self.update_with(&rates, velocity, position);
    }

    /// The laws of `update` for given motor speeds in rad/s, chassis velocity
    /// and chassis position, as closed-form functions of that state. A wrong
    /// number of speeds changes nothing.
    pub fn update_with(&mut self, rates: &[f64], velocity: Vec3, position: Vec3) {
        if rates.len() != self.propellers() {
            return;
        }
        let (rho, dp) = (self.rho, self.spec.propeller.diameter);
        let (ct, cp) = (
            self.spec.propeller.thrust_coeff,
            self.spec.propeller.power_coeff,
        );
        for (i, rate) in rates.iter().enumerate() {
            let rps = rate / TAU;
            self.thrust[i] = ct * rho * rps.powi(2) * dp.powi(4);
            self.torque[i] = (1. / TAU) * cp * rho * rps.powi(2) * dp.powi(5);
        }
        self.drag = 0.5 * self.cd * self.surface * rho * velocity.dot(velocity);
        let speed = velocity.norm();
        self.drag_direction = if speed > 0. {
            -velocity / speed
        } else {
            Vec3::ZERO
        };
        self.altitude = self.altitude0 + position.dot(self.up) - self.h0;
        self.temp = self.temp0 - 6.5 * (self.altitude / 1000.);
        self.pressure = self.pressure0 * (self.temp0 / self.temp).powf(-5.255877);
    }

    /// Advances the copter by `dt` seconds. As in the C++, where a `ChForce`
    /// takes its value when the system updates after a step, the loads that
    /// `update` computes act from the next step: the first step after a command
    /// has the previous loads. Rejects a step that is not positive and finite
    /// and keeps the state.
    pub fn step(&mut self, dt: f64) -> Result<(), CopterError> {
        if !(dt.is_finite() && dt > 0.) {
            return Err(CopterError::Step);
        }
        for (i, &(force, torque)) in self.baked.iter().enumerate() {
            if let Some(prop) = self.system.body_mut(i + 1) {
                prop.apply_force(force);
                prop.apply_torque(torque);
            }
        }
        if let Some(chassis) = self.system.body_mut(0).filter(|_| !self.compiled_quirks) {
            chassis.apply_force(self.baked_drag);
        }
        self.system.step(dt).map_err(|_| CopterError::Step)?;
        for i in 0..self.propellers() {
            let q = self.system.bodies()[i + 1].orientation;
            let torque_dir = if self.spec.clockwise[i] {
                self.up
            } else {
                -self.up
            };
            self.baked[i] = (
                q.rotate(self.up) * self.thrust[i],
                q.rotate(torque_dir) * self.torque[i],
            );
        }
        self.baked_drag = self.drag_direction * self.drag;
        Ok(())
    }

    /// With `true`, the drag acts as compiled: never. `Copter.h:258-261` builds the `ChForce` of the linear drag and
    /// `Update` sets its magnitude and direction, but nothing calls `chassis->AddForce(lin_drag)`, so the force is
    /// reported and not applied. The default `false` applies it to the chassis, as `SetLinearDragCoeff` documents.
    pub fn set_compiled_quirks(&mut self, compiled: bool) {
        self.compiled_quirks = compiled;
    }

    /// Simulation time in seconds.
    pub fn time(&self) -> f64 {
        self.system.time()
    }
}
