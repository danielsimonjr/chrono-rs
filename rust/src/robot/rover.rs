//! Drivers and links shared by the Curiosity and Viper rovers of
//! `src/chrono_models/robot/{curiosity,viper}`.
//!
//! [`RoverControl`] is the driver of `CuriosityDriver` and `ViperDriver` with
//! the `Update` of the rover classes: the speed driver (`CuriositySpeedDriver`,
//! `ViperSpeedDriver`), direct control (`ViperDirectControl` and the base
//! driver) and DC motor control (`CuriosityDCMotorControl`,
//! `ViperDCMotorControl`). Speeds are in rad/s, angles in radians, torques in
//! N m and times in seconds.

use crate::{
    math::{Frame, Vec3},
    setpoint::Setpoint,
};
use std::f64::consts::PI;

/// Link kind of a rover assembly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkKind {
    /// `ChLinkLockRevolute`, free about frame Z.
    Revolute,
    /// `ChLinkUniversal`, free about frame X and Y.
    Universal,
    /// `ChLinkMotorRotationSpeed` about frame Z.
    SpeedMotor,
    /// `ChLinkMotorRotationAngle` about frame Z.
    AngleMotor,
    /// `ChLinkTSDA` between two world points.
    Spring,
}

/// Link between two bodies of a rover.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Link {
    /// Link kind.
    pub kind: LinkKind,
    /// C++ body 1 index.
    pub first: usize,
    /// C++ body 2 index.
    pub second: usize,
    /// World frame 1 of the link. For a spring, the position is the point on
    /// body 1 and the rotation is the identity.
    pub frame: Frame,
    /// For a spring, the point on body 2 in the world; else the frame origin.
    pub end: Vec3,
}

impl Link {
    pub(crate) fn at(kind: LinkKind, first: usize, second: usize, frame: Frame) -> Link {
        Link {
            kind,
            first,
            second,
            frame,
            end: frame.position,
        }
    }

    /// Rest length of a spring in meters, the distance of the two points at
    /// assembly as `ChLinkTSDA::Initialize` sets it; zero for other links.
    pub fn rest_length(&self) -> f64 {
        (self.end - self.frame.position).norm()
    }
}

/// Drive mode of a rover driver.
#[derive(Clone, Debug, PartialEq)]
pub enum DriveMode {
    /// Speeds set directly, as `ViperDirectControl` or the base driver.
    Direct,
    /// `SpeedDriver`: the speed rises linearly from zero over `ramp` seconds.
    Speed {
        /// Ramp time in s, not negative.
        ramp: f64,
        /// Final speed in rad/s.
        speed: f64,
    },
    /// `DCMotorControl`: torque from the speed of each drive shaft.
    DcMotor {
        /// Stall torque of each motor in N m. The C++ default is 300.
        stall_torque: Vec<f64>,
        /// No-load speed of each motor in rad/s, positive. The C++ default is pi.
        no_load_speed: Vec<f64>,
    },
}

/// Commands of one `Update` call of a rover.
#[derive(Clone, Debug, PartialEq)]
pub struct RoverCommand {
    /// Value, first and second time derivative of each drive motor function
    /// (`ChFunctionSetpoint`). Empty under DC motor control, which has no
    /// speed motors.
    pub drive: Vec<[f64; 3]>,
    /// Steering motor angles after the limit, in the order of the steering
    /// motors: left front, right front, left back, right back.
    pub steer: [f64; 4],
    /// Lift motor angles (Viper only, zeros for Curiosity).
    pub lift: [f64; 4],
    /// Load applied to each drive shaft in N m; zeros outside DC motor control.
    pub shaft_load: Vec<f64>,
}

/// Torque of `DCMotorControl::Update` at the motor speed `speed` (the
/// negative shaft speed): zero above the no-load speed, the stall torque at
/// negative speed, and the linear torque-speed line in between.
pub fn dc_motor_torque(stall_torque: f64, no_load_speed: f64, speed: f64) -> f64 {
    if speed > no_load_speed {
        0.
    } else if speed < 0. {
        stall_torque
    } else {
        stall_torque * ((no_load_speed - speed) / no_load_speed)
    }
}

/// Driver and motor functions of a rover.
#[derive(Clone, Debug, PartialEq)]
pub struct RoverControl {
    mode: DriveMode,
    max_steer: f64,
    drive_speeds: Vec<f64>,
    steer_angles: [f64; 4],
    lift_angles: [f64; 4],
    setpoints: Vec<Setpoint>,
}

/// Wheel count and steering limit of Curiosity: six wheels and 85 degrees.
pub(crate) const CURIOSITY: (usize, f64) = (6, 85. * PI / 180.);
/// Wheel count and steering limit of Viper: four wheels and 30 degrees.
pub(crate) const VIPER: (usize, f64) = (4, PI / 6.);

impl RoverControl {
    /// Driver of `wheels` drive motors and steering limit `max_steer`.
    /// Returns `None` for an invalid mode: a ramp that is negative or not
    /// finite, a speed that is not finite, per-wheel lists of the wrong
    /// length, a stall torque that is not finite or a no-load speed that is
    /// not positive and finite.
    pub(crate) fn new((wheels, max_steer): (usize, f64), mode: DriveMode) -> Option<RoverControl> {
        let valid = match &mode {
            DriveMode::Direct => true,
            DriveMode::Speed { ramp, speed } => {
                ramp.is_finite() && *ramp >= 0. && speed.is_finite()
            }
            DriveMode::DcMotor {
                stall_torque,
                no_load_speed,
            } => {
                stall_torque.len() == wheels
                    && no_load_speed.len() == wheels
                    && stall_torque.iter().all(|t| t.is_finite())
                    && no_load_speed.iter().all(|s| s.is_finite() && *s > 0.)
            }
        };
        valid.then(|| RoverControl {
            mode,
            max_steer,
            drive_speeds: vec![0.; wheels],
            steer_angles: [0.; 4],
            lift_angles: [0.; 4],
            setpoints: vec![Setpoint::default(); wheels],
        })
    }

    /// DC motor control with the C++ defaults: 300 N m stall torque and pi
    /// rad/s no-load speed on every motor.
    pub(crate) fn dc_motor_defaults(wheels: usize) -> DriveMode {
        DriveMode::DcMotor {
            stall_torque: vec![300.; wheels],
            no_load_speed: vec![PI; wheels],
        }
    }

    /// Drive mode.
    pub fn mode(&self) -> &DriveMode {
        &self.mode
    }

    /// `SetDriver` with a driver that sets the speeds directly, in place of a
    /// speed driver. Returns false and changes nothing under DC motor control:
    /// the rover has no speed motors then, and the C++ `Update` writes to motor
    /// functions that do not exist.
    pub fn set_direct(&mut self) -> bool {
        let speed = self.speed_motors();
        if speed {
            self.mode = DriveMode::Direct;
        }
        speed
    }

    /// Whether the drive motors are speed motors (`DriveMotorType::SPEED`).
    pub fn speed_motors(&self) -> bool {
        !matches!(self.mode, DriveMode::DcMotor { .. })
    }

    /// `SetMotorStallTorque`. Returns false and changes nothing outside DC
    /// motor control, for a wheel out of range or a torque that is not finite.
    pub fn set_stall_torque(&mut self, torque: f64, wheel: usize) -> bool {
        match &mut self.mode {
            DriveMode::DcMotor { stall_torque, .. } if torque.is_finite() => {
                stall_torque.get_mut(wheel).map(|t| *t = torque).is_some()
            }
            _ => false,
        }
    }

    /// `SetMotorNoLoadSpeed`. Returns false and changes nothing outside DC
    /// motor control, for a wheel out of range or a speed that is not
    /// positive and finite. At zero the C++ torque line divides zero by zero.
    pub fn set_no_load_speed(&mut self, speed: f64, wheel: usize) -> bool {
        match &mut self.mode {
            DriveMode::DcMotor { no_load_speed, .. } if speed.is_finite() && speed > 0. => {
                no_load_speed.get_mut(wheel).map(|s| *s = speed).is_some()
            }
            _ => false,
        }
    }

    /// `SetDriveSpeeds` of the base driver. Returns false and changes nothing
    /// for a list of the wrong length or a speed that is not finite. A speed
    /// driver overwrites the speeds at the next update.
    pub fn set_drive_speeds(&mut self, speeds: &[f64]) -> bool {
        if speeds.len() != self.drive_speeds.len() || !speeds.iter().all(|s| s.is_finite()) {
            return false;
        }
        self.drive_speeds.copy_from_slice(speeds);
        true
    }

    /// Steering angle of all four steered wheels. Returns false and changes
    /// nothing for an angle that is not finite.
    pub fn set_steering(&mut self, angle: f64) -> bool {
        angle.is_finite() && {
            self.steer_angles = [angle; 4];
            true
        }
    }

    /// `SetSteeringAngles`: left front, right front, left back and right back.
    /// Returns false and changes nothing for an angle that is not finite.
    pub fn set_steering_angles(&mut self, angles: [f64; 4]) -> bool {
        angles.iter().all(|a| a.is_finite()) && {
            self.steer_angles = angles;
            true
        }
    }

    /// Steering angle of steered wheel `slot` (left front, right front, left
    /// back, right back).
    pub(crate) fn set_steering_slot(&mut self, angle: f64, slot: usize) -> bool {
        angle.is_finite()
            && self
                .steer_angles
                .get_mut(slot)
                .map(|a| *a = angle)
                .is_some()
    }

    /// Lift angle of all four lift motors.
    pub(crate) fn set_lifting(&mut self, angle: f64) -> bool {
        angle.is_finite() && {
            self.lift_angles = [angle; 4];
            true
        }
    }

    /// Lift angle of one lift motor.
    pub(crate) fn set_lifting_slot(&mut self, angle: f64, slot: usize) -> bool {
        angle.is_finite() && self.lift_angles.get_mut(slot).map(|a| *a = angle).is_some()
    }

    /// Current drive speeds in rad/s.
    pub fn drive_speeds(&self) -> &[f64] {
        &self.drive_speeds
    }

    /// `Update` of the rover at simulation time `time` with the current
    /// speed of each drive shaft in rad/s (`ChShaft::GetPosDt`), read only
    /// under DC motor control. Returns `None` and changes nothing for a time
    /// or shaft speed that is not finite, a list of the wrong length, or a
    /// drive speed or setpoint derivative that is not finite (a zero ramp at
    /// a negative time, or two times too close), where the C++ stores the
    /// infinite value.
    pub fn update(&mut self, time: f64, shaft_speeds: &[f64]) -> Option<RoverCommand> {
        let wheels = self.drive_speeds.len();
        if !time.is_finite()
            || shaft_speeds.len() != wheels
            || !shaft_speeds.iter().all(|s| s.is_finite())
        {
            return None;
        }
        let mut shaft_load = vec![0.; wheels];
        let mut speeds = self.drive_speeds.clone();
        match &self.mode {
            DriveMode::Direct => {}
            DriveMode::Speed { ramp, speed } => {
                let value = if time < *ramp {
                    speed * (time / ramp)
                } else {
                    *speed
                };
                speeds.fill(value);
            }
            DriveMode::DcMotor {
                stall_torque,
                no_load_speed,
            } => {
                for (i, load) in shaft_load.iter_mut().enumerate() {
                    *load = -dc_motor_torque(stall_torque[i], no_load_speed[i], -shaft_speeds[i]);
                }
            }
        }
        let mut drive = Vec::new();
        if self.speed_motors() {
            let mut next = self.setpoints.clone();
            for (setpoint, speed) in next.iter_mut().zip(&speeds) {
                if !setpoint.set(*speed, time) {
                    return None;
                }
                drive.push(setpoint.sample(time)?);
            }
            self.setpoints = next;
        }
        self.drive_speeds = speeds;
        Some(RoverCommand {
            drive,
            steer: self
                .steer_angles
                .map(|a| a.clamp(-self.max_steer, self.max_steer)),
            lift: self.lift_angles,
            shaft_load,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dc_motor_line_has_three_branches() {
        assert_eq!(dc_motor_torque(300., PI, 4.), 0.);
        assert_eq!(dc_motor_torque(300., PI, -0.5), 300.);
        assert_eq!(dc_motor_torque(300., PI, 0.), 300.);
        assert!((dc_motor_torque(300., PI, PI / 2.) - 150.).abs() < 1e-12);
        assert_eq!(dc_motor_torque(300., PI, PI), 0.);
    }

    #[test]
    fn invalid_input_is_rejected_without_change() {
        assert!(RoverControl::new(
            VIPER,
            DriveMode::Speed {
                ramp: -1.,
                speed: 1.
            }
        )
        .is_none());
        assert!(RoverControl::new(
            VIPER,
            DriveMode::Speed {
                ramp: 1.,
                speed: f64::NAN
            }
        )
        .is_none());
        let bad = DriveMode::DcMotor {
            stall_torque: vec![300.; 4],
            no_load_speed: vec![0.; 4],
        };
        assert!(RoverControl::new(VIPER, bad).is_none());
        let mut control = RoverControl::new(VIPER, RoverControl::dc_motor_defaults(4)).unwrap();
        let before = control.clone();
        assert!(!control.set_no_load_speed(0., 1));
        assert!(!control.set_stall_torque(f64::INFINITY, 1));
        assert!(!control.set_stall_torque(1., 4));
        assert!(!control.set_steering(f64::NAN));
        assert!(!control.set_drive_speeds(&[1.; 3]));
        assert!(control.update(f64::NAN, &[0.; 4]).is_none());
        assert!(control.update(0., &[0.; 3]).is_none());
        assert_eq!(control, before);
        let mut speed = RoverControl::new(VIPER, DriveMode::Direct).unwrap();
        assert!(!speed.set_stall_torque(1., 0));
    }

    #[test]
    fn rejected_update_leaves_the_driver_unchanged() {
        // A zero ramp at a negative time gives an infinite speed, as the C++
        // `speed * (time / ramp)` does; the update is rejected.
        let mut control = RoverControl::new(
            VIPER,
            DriveMode::Speed {
                ramp: 0.,
                speed: 1.,
            },
        )
        .unwrap();
        let before = control.clone();
        assert!(control.update(-1., &[0.; 4]).is_none());
        assert_eq!(control, before);
    }

    #[test]
    fn speed_driver_ramps_and_setpoint_differences() {
        let mut control = RoverControl::new(
            CURIOSITY,
            DriveMode::Speed {
                ramp: 0.5,
                speed: 2.,
            },
        )
        .unwrap();
        let first = control.update(0.25, &[0.; 6]).unwrap();
        assert_eq!(first.drive[0], [1., 4., 16.]);
        let second = control.update(1., &[0.; 6]).unwrap();
        assert_eq!(second.drive[5], [2., 4. / 3., (4. / 3. - 4.) / 0.75]);
        assert!(control.set_steering(3.));
        assert_eq!(
            control.update(1., &[0.; 6]).unwrap().steer,
            [85. * PI / 180.; 4]
        );
    }
}
