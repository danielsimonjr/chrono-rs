//! FMI 2.0 Co-Simulation subset of Chrono's FMU_WheeledVehicle.
//!
//! A fixed-housing HMMWV 4WD dynamometer, with a spinning spindle and rim
//! on each half shaft. Only the axial wheel loads and speeds are exposed.
//! The optional native adapter in `rust/fmi2` packages this same component.
//! This module does not load third-party FMUs.
use crate::{
    coupled::Couplings,
    driveline::Driveline4WD,
    math::Vec3,
    physics::{Body, System},
    shaft::{checkpoint::Train, Shaft},
};

/// Real value references are the zero-based indices into this table.
/// The first variable is a fixed parameter, the next five are inputs,
/// and the final five are outputs. Units are s, N·m, and rad/s respectively.
pub const VARIABLES: [&str; 11] = [
    "step_size",
    "driveshaft_torque",
    "wheel_FL.moment.y",
    "wheel_FR.moment.y",
    "wheel_RL.moment.y",
    "wheel_RR.moment.y",
    "driveshaft_speed",
    "wheel_FL.ang_vel.y",
    "wheel_FR.ang_vel.y",
    "wheel_RL.ang_vel.y",
    "wheel_RR.ang_vel.y",
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Instantiated,
    Initialization,
    Step,
    Terminated,
}

#[derive(Clone, Debug)]
struct Assembly {
    system: System,
    train: Train,
    links: Couplings,
    drive: usize,
}

impl Assembly {
    fn new() -> Option<Self> {
        let mut system = System::new(Vec3::ZERO);
        let mut body = Body::new(1., Vec3::ZERO).ok()?;
        body.fixed = true;
        let housing = system.add_body(body);
        // Exact axial reduction of the fixed-housing HMMWV_Vehicle_4WD
        // suspension shafts, spindles and bare HMMWV_Wheel rims.
        let wheel = Shaft {
            inertia: 0.4 + 0.07352 + 0.6243,
            angle: 0.,
            speed: 0.,
            torque: 0.,
            fixed: false,
        };
        let mut train = Train {
            shafts: vec![wheel; 4],
            ..Train::default()
        };
        let mut links = Couplings::default();
        let drive =
            Driveline4WD::hmmwv(&system, &mut train, &mut links, housing, [0, 1, 2, 3])?.drive;
        Some(Self {
            system,
            train,
            links,
            drive,
        })
    }
}

/// One isolated component. Invalid operations return `None` without committing
/// any changes. Call reset to reuse a terminated component.
#[derive(Clone, Debug)]
pub struct VehicleDrive {
    phase: Phase,
    time: f64,
    stop: Option<f64>,
    configured: bool,
    values: [f64; 6],
    assembly: Option<Assembly>,
}

impl Default for VehicleDrive {
    fn default() -> Self {
        Self::instantiate()
    }
}

impl VehicleDrive {
    pub fn instantiate() -> Self {
        Self {
            phase: Phase::Instantiated,
            time: 0.,
            stop: None,
            configured: false,
            values: [1e-3, 0., 0., 0., 0., 0.],
            assembly: None,
        }
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Optional experiment window in seconds. Omission starts at time zero.
    pub fn setup_experiment(&mut self, start: f64, stop: Option<f64>) -> Option<()> {
        if self.phase != Phase::Instantiated
            || self.configured
            || !start.is_finite()
            || stop.is_some_and(|end| !end.is_finite() || end <= start)
        {
            return None;
        }
        self.configured = true;
        self.time = start;
        self.stop = stop;
        Some(())
    }

    pub fn enter_initialization_mode(&mut self) -> Option<()> {
        (self.phase == Phase::Instantiated).then_some(())?;
        self.phase = Phase::Initialization;
        Some(())
    }

    pub fn exit_initialization_mode(&mut self) -> Option<()> {
        (self.phase == Phase::Initialization).then_some(())?;
        self.assembly = Some(Assembly::new()?);
        self.phase = Phase::Step;
        Some(())
    }

    pub fn get_real(&self, reference: u32) -> Option<f64> {
        match reference {
            0..=5 => Some(self.values[reference as usize]),
            6..=10 => Some(self.assembly.as_ref().map_or(0., |a| {
                if reference == 6 {
                    a.train.shafts[a.drive].speed
                } else {
                    // Suspension shafts turn about -Y, wheel outputs about +Y.
                    -a.train.shafts[(reference - 7) as usize].speed
                }
            })),
            _ => None,
        }
    }

    /// Set one batch of parameter/input values. Inputs persist across steps.
    pub fn set_real(&mut self, batch: &[(u32, f64)]) -> Option<()> {
        if self.phase == Phase::Terminated {
            return None;
        }
        let mut values = self.values;
        for &(reference, value) in batch {
            if !value.is_finite() || (reference == 0 && (value <= 0. || self.phase == Phase::Step))
            {
                return None;
            }
            *values.get_mut(reference as usize)? = value;
        }
        self.values = values;
        Some(())
    }

    /// Hold the torques over a communication interval. The last internal step
    /// may be shorter than step_size. Limit each request to 4096 substeps.
    pub fn do_step(&mut self, current: f64, interval: f64) -> Option<()> {
        // Permit host clock rounding (e.g. i * dt versus repeated addition),
        // but never let a large time origin hide a skipped communication step.
        let close = |a: f64, b: f64| {
            let roundoff = 8. * f64::EPSILON * a.abs().max(b.abs()).max(1.);
            (a - b).abs() <= roundoff.min(interval * 1e-6)
        };
        let end = current + interval;
        if self.phase != Phase::Step
            || !end.is_finite()
            || !close(current, self.time)
            || interval > 4096. * self.values[0]
            || interval <= 0.
            || end <= current
            || end <= self.time
            || self
                .stop
                .is_some_and(|stop| self.time >= stop || (end > stop && !close(end, stop)))
        {
            return None;
        }
        let mut a = self.assembly.clone()?;
        a.train.shafts[a.drive].torque = self.values[1];
        for (shaft, moment) in a.train.shafts[..4].iter_mut().zip(&self.values[2..]) {
            shaft.torque = -moment;
        }
        for i in 0..4096 {
            let remaining = interval - i as f64 * self.values[0];
            let h = remaining.min(self.values[0]);
            a.links.step(&mut a.system, &mut a.train, h).ok()?;
            if remaining - h <= 8. * f64::EPSILON * interval {
                self.assembly = Some(a);
                self.time = self.stop.map_or(end, |stop| stop.min(end));
                return Some(());
            }
        }
        None
    }

    pub fn terminate(&mut self) -> Option<()> {
        (self.phase == Phase::Step).then_some(())?;
        self.phase = Phase::Terminated;
        Some(())
    }

    pub fn reset(&mut self) {
        *self = Self::instantiate();
    }
}
