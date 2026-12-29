// Copyright (c) 2014, 2023, 2024 projectchrono.org. BSD license, see LICENSE.
//! Algebraic and shaft models from `src/chrono_vehicle`: ChEngineSimple,
//! ChAutomaticTransmissionSimpleCVT, ChPowertrainAssembly and ChSimpleDriveline.
//! Speeds are in rad/s, torques in N·m and powers in W.

mod configured;
mod engine;
mod queries;
mod shafts;
pub use configured::{ConfiguredPowertrain, TransmissionModel};
pub use engine::{EngineMap, EngineModel};
pub use queries::{ConverterQueries, EngineTemplate, PowertrainQueries, TransmissionTemplate};
#[cfg(target_arch = "wasm32")]
pub(crate) use shafts::shaft_controls;
pub(crate) use shafts::Mixed;
pub use shafts::{ShaftPowertrain, ShaftPowertrainAssembly, ShaftPowertrainSpec, ShaftTorques};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimpleEngine {
    max_torque: f64,
    max_power: f64,
    max_speed: f64,
}

impl SimpleEngine {
    /// All three limits must be positive and finite.
    pub fn new(max_torque: f64, max_power: f64, max_speed: f64) -> Option<Self> {
        [max_torque, max_power, max_speed]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.0)
            .then_some(Self {
                max_torque,
                max_power,
                max_speed,
            })
    }

    /// `ChEngineSimple::GetMaxTorque` in N·m.
    pub fn max_torque(&self) -> f64 {
        self.max_torque
    }

    /// `ChEngineSimple::GetMaxPower` in W.
    pub fn max_power(&self) -> f64 {
        self.max_power
    }

    /// `ChEngineSimple::GetMaxSpeed` in rad/s.
    pub fn max_speed(&self) -> f64 {
        self.max_speed
    }

    /// Constant torque below the power limit, then constant power until cutoff.
    /// Throttle is a fraction, applied without clamping as in ChEngineSimple.
    pub fn torque(&self, motor_speed: f64, throttle: f64) -> f64 {
        if !motor_speed.is_finite() || !throttle.is_finite() {
            return f64::NAN;
        }
        let limit = if motor_speed >= self.max_speed {
            0.0
        } else if motor_speed <= self.max_power / self.max_torque {
            self.max_torque
        } else {
            self.max_power / motor_speed
        };
        throttle * limit
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveMode {
    Forward,
    Neutral,
    Reverse,
}

#[derive(Debug, Clone, Copy)]
pub struct DriveOutput {
    pub ratio: f64,
    pub motor_speed: f64,
    pub motor_torque: f64,
    pub shaft_torque: f64,
}

/// Continuously variable transmission. Ratio is shaft speed / motor speed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cvt {
    speed_start: f64,
    ratio_start: f64,
    speed_end: f64,
    ratio_end: f64,
    efficiency: f64,
}

impl Cvt {
    /// ChAutomaticTransmissionSimpleCVT requires positive start speed, at least
    /// a tenfold speed range, positive nondecreasing ratios and 80–100% efficiency.
    pub fn new(
        speed_start: f64,
        ratio_start: f64,
        speed_end: f64,
        ratio_end: f64,
        efficiency: f64,
    ) -> Option<Self> {
        if ![speed_start, ratio_start, speed_end, ratio_end, efficiency]
            .into_iter()
            .all(f64::is_finite)
            || speed_start <= 0.0
            || speed_end < 10.0 * speed_start
            || ratio_start <= 0.0
            || ratio_end < ratio_start
            || !(0.8..=1.0).contains(&efficiency)
        {
            return None;
        }
        Some(Self {
            speed_start,
            ratio_start,
            speed_end,
            ratio_end,
            efficiency,
        })
    }

    /// `m_efficiency` of `ChAutomaticTransmissionSimpleCVT::SetOperationRange`.
    pub fn efficiency(&self) -> f64 {
        self.efficiency
    }

    /// `m_cvt_gear_ratios` of `SetOperationRange`: the ratio held 100 rad/s
    /// before the start speed and after the end speed, linear between.
    pub fn ratio_map(&self) -> [[f64; 2]; 4] {
        [
            [-100., self.ratio_start],
            [self.speed_start, self.ratio_start],
            [self.speed_end, self.ratio_end],
            [self.speed_end + 100., self.ratio_end],
        ]
    }

    /// The CVT ratio, shaft speed over motor speed, at a driveshaft speed in rad/s.
    pub fn ratio(&self, shaft_speed: f64) -> f64 {
        let speed = shaft_speed.abs();
        if speed <= self.speed_start {
            return self.ratio_start;
        }
        if speed >= self.speed_end {
            return self.ratio_end;
        }
        let t = (speed - self.speed_start) / (self.speed_end - self.speed_start);
        self.ratio_start + t * (self.ratio_end - self.ratio_start)
    }

    fn shaft_torque(&self, motor_torque: f64, ratio: f64, mode: DriveMode) -> f64 {
        let sign = match mode {
            DriveMode::Forward => 1.0,
            DriveMode::Neutral => 0.0,
            DriveMode::Reverse => -1.0,
        };
        sign * self.efficiency * motor_torque / ratio
    }

    /// Evaluate the current operating point without inter-component delay.
    /// For Chrono's staggered updates, use [Powertrain::synchronize].
    pub fn drive(
        &self,
        engine: &SimpleEngine,
        shaft_speed: f64,
        throttle: f64,
        mode: DriveMode,
    ) -> DriveOutput {
        let ratio = self.ratio(shaft_speed);
        let motor_speed = shaft_speed.abs() / ratio;
        let motor_torque = engine.torque(motor_speed, throttle);
        DriveOutput {
            ratio,
            motor_speed,
            motor_torque,
            shaft_torque: self.shaft_torque(motor_torque, ratio, mode),
        }
    }
}

/// ChPowertrainAssembly passes each component the other component's previous
/// output at synchronization. Initially both cached quantities are zero.
#[derive(Debug, Clone)]
pub struct Powertrain {
    engine: SimpleEngine,
    cvt: Cvt,
    motor_speed: f64,
    motor_torque: f64,
}

impl Powertrain {
    pub fn new(engine: SimpleEngine, cvt: Cvt) -> Self {
        Self {
            engine,
            cvt,
            motor_speed: 0.0,
            motor_torque: 0.0,
        }
    }

    /// Update both components, rejecting non-finite output without changing state.
    pub fn synchronize(
        &mut self,
        shaft_speed: f64,
        throttle: f64,
        mode: DriveMode,
    ) -> Option<DriveOutput> {
        let ratio = self.cvt.ratio(shaft_speed);
        let motor_speed = shaft_speed.abs() / ratio;
        let motor_torque = self.engine.torque(self.motor_speed, throttle);
        let shaft_torque = self.cvt.shaft_torque(self.motor_torque, ratio, mode);
        if ![motor_speed, motor_torque, shaft_torque]
            .into_iter()
            .all(f64::is_finite)
        {
            return None;
        }
        self.motor_speed = motor_speed;
        self.motor_torque = motor_torque;
        Some(DriveOutput {
            ratio,
            motor_speed,
            motor_torque,
            shaft_torque,
        })
    }
}

/// Left and right spindle torques for a Torsen limited-slip differential.
/// Bias ramps from 1 to max_bias over a speed difference of 0.25 to 0.5 rad/s.
pub fn differential_split(
    torque: f64,
    max_bias: f64,
    left_speed: f64,
    right_speed: f64,
) -> [f64; 2] {
    if max_bias < 1.0
        || ![torque, max_bias, left_speed, right_speed]
            .into_iter()
            .all(f64::is_finite)
    {
        return [f64::NAN; 2];
    }
    let t = (4.0 * (left_speed - right_speed).abs() - 1.0).clamp(0.0, 1.0);
    let bias = 1.0 + t * (max_bias - 1.0);
    let slow = (bias / (1.0 + bias)) * torque;
    let fast = torque - slow;
    if left_speed.abs() < right_speed.abs() {
        [slow, fast]
    } else {
        [fast, slow]
    }
}

/// Front/rear torque split and two axle differentials. Wheel arrays use
/// front left, front right, rear left, rear right order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Driveline {
    front_fraction: f64,
    ratios: [f64; 2],
    biases: [f64; 2],
}

impl Driveline {
    /// Conical gear ratios and maximum biases are ordered front, rear.
    pub fn new(front_fraction: f64, ratios: [f64; 2], biases: [f64; 2]) -> Option<Self> {
        if !(0.0..=1.0).contains(&front_fraction)
            || ratios.iter().any(|&v| !v.is_finite() || v <= 0.0)
            || biases.iter().any(|&v| !v.is_finite() || v < 1.0)
        {
            return None;
        }
        Some(Self {
            front_fraction,
            ratios,
            biases,
        })
    }

    /// Front torque fraction, conical gear ratios and maximum biases.
    /// The two arrays are in front, rear order.
    pub fn parameters(&self) -> (f64, [f64; 2], [f64; 2]) {
        (self.front_fraction, self.ratios, self.biases)
    }

    pub fn shaft_speed(&self, [fl, fr, rl, rr]: [f64; 4]) -> f64 {
        self.front_fraction * self.ratios[0] * (0.5 * fl + 0.5 * fr)
            + (1.0 - self.front_fraction) * self.ratios[1] * (0.5 * rl + 0.5 * rr)
    }

    /// Returns no load update below ChSimpleDriveline's 20 N·m threshold.
    pub fn spindle_torques(&self, shaft_torque: f64, speeds: [f64; 4]) -> Option<[f64; 4]> {
        (shaft_torque.abs() >= 20.0).then(|| self.split_torque(shaft_torque, speeds))?
    }

    /// The torque split of [Self::spindle_torques] without the threshold.
    pub(crate) fn split_torque(
        &self,
        shaft_torque: f64,
        [fl, fr, rl, rr]: [f64; 4],
    ) -> Option<[f64; 4]> {
        let front = self.front_fraction * shaft_torque;
        let rear = shaft_torque - front;
        let [a, b] = differential_split(front / self.ratios[0], self.biases[0], fl, fr);
        let [c, d] = differential_split(rear / self.ratios[1], self.biases[1], rl, rr);
        let torques = [a, b, c, d];
        torques.into_iter().all(f64::is_finite).then_some(torques)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn engine_power_and_speed_limits() {
        let engine = SimpleEngine::new(100., 10000., 300.).unwrap();
        assert_eq!(engine.torque(0., 0.5), 50.);
        assert_eq!(engine.torque(100., 1.), 100.);
        assert_eq!(engine.torque(200., 0.5), 25.);
        assert_eq!(engine.torque(300., 1.), 0.);
        assert!(SimpleEngine::new(100., f64::NAN, 300.).is_none());
    }

    #[test]
    fn hmmwv_cvt() {
        // Parameters from data/vehicle/hmmwv/powertrain/HMMWV_*.json.
        let engine = SimpleEngine::new(330., 110000., 10000.).unwrap();
        let cvt = Cvt::new(23.8, 0.1708, 238., 1.5361, 0.8).unwrap();
        assert_eq!(cvt.ratio(0.), 0.1708);
        assert!((cvt.ratio(-130.9) - 0.85345).abs() < 1e-12);
        assert_eq!(cvt.ratio(300.), 1.5361);
        let drive = cvt.drive(&engine, 130.9, 0.5, DriveMode::Forward);
        assert_eq!(drive.motor_torque, 165.);
        assert!(
            (drive.shaft_torque * 130.9 - 0.8 * drive.motor_torque * drive.motor_speed).abs()
                < 1e-10
        );
        assert_eq!(
            cvt.drive(&engine, -130.9, 0.5, DriveMode::Reverse)
                .shaft_torque,
            -drive.shaft_torque
        );
        assert_eq!(
            cvt.drive(&engine, 130.9, 0.5, DriveMode::Neutral)
                .shaft_torque,
            0.
        );
        assert!(Cvt::new(1., 0.5, 9., 1., 0.9).is_none());
        assert!(Cvt::new(1., 0.5, 10., 1., 0.7).is_none());
    }

    #[test]
    fn assembly_reads_previous_outputs() {
        let mut assembly = Powertrain::new(
            SimpleEngine::new(100., 10000., 300.).unwrap(),
            Cvt::new(1., 0.5, 10., 0.5, 1.).unwrap(),
        );
        let sync =
            |system: &mut Powertrain| system.synchronize(100., 1., DriveMode::Forward).unwrap();
        assert_eq!(sync(&mut assembly).shaft_torque, 0.);
        assert!(assembly
            .synchronize(f64::NAN, 0., DriveMode::Neutral)
            .is_none());
        assert_eq!(sync(&mut assembly).shaft_torque, 200.);
        assert_eq!(sync(&mut assembly).shaft_torque, 100.);
    }

    #[test]
    fn differential_bias_and_driveline() {
        assert_eq!(differential_split(120., 3., 0., 0.25), [60., 60.]);
        assert_eq!(differential_split(120., 3., 0., 0.375), [80., 40.]);
        assert_eq!(differential_split(-120., 3., -0.5, 0.), [-30., -90.]);
        let driveline = Driveline::new(0.5, [0.25; 2], [2.; 2]).unwrap();
        let wheels = [4., 4., 7., 9.];
        assert_eq!(driveline.shaft_speed(wheels), 1.5);
        assert_eq!(
            driveline.spindle_torques(60., wheels),
            Some([60., 60., 80., 40.])
        );
        assert_eq!(driveline.spindle_torques(19., wheels), None);
    }
}
