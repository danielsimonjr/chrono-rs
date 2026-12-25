//! FMI 2.0 Co-Simulation subset of Chrono's FMU_WheeledVehicle.
//!
//! A fixed-housing HMMWV 4WD dynamometer or a free rolling rig with
//! steering knuckles and full wheel loads. The optional native adapter in
//! `rust/fmi2` packages either model.
//! This module does not load third-party FMUs.
use crate::{
    coupled::Couplings,
    driveline::Driveline4WD,
    math::Vec3,
    physics::{Body, System},
    shaft::{checkpoint::Train, Shaft},
};

pub mod driver;
pub mod powertrain;
pub mod tire;
pub mod units;
mod vehicle;
pub mod vehicle_ptrain;
pub mod vehicle_units;
pub use vehicle::vehicle_variables;
use vehicle::Rig;

/// Dynamometer Real value references are the zero-based indices into this table.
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
    rig: Option<Rig>,
}

impl Assembly {
    fn new(mobile: bool) -> Option<Self> {
        let mut system = System::new(if mobile { Vec3::Z * -9.81 } else { Vec3::ZERO });
        // The generator solves with ChSolverPSOR and 500 iterations.
        system.set_chrono_psor_settings(crate::solver::ChronoPsor {
            max_iterations: 500,
            ..Default::default()
        });
        let body = if mobile {
            Rig::chassis()?
        } else {
            let mut body = Body::new(1., Vec3::ZERO).ok()?;
            body.fixed = true;
            body
        };
        let housing = system.add_body(body);
        // Exact axial reduction of the fixed-housing HMMWV_Vehicle_4WD
        // suspension shafts, spindles and bare HMMWV_Wheel rims.
        let wheel = Shaft {
            inertia: if mobile { 0.4 } else { 0.4 + 0.07352 + 0.6243 },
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
        let rig = if mobile {
            Some(Rig::install(&mut system, &train, &mut links, housing)?)
        } else {
            None
        };
        let drive =
            Driveline4WD::hmmwv(&system, &mut train, &mut links, housing, [0, 1, 2, 3])?.drive;
        Some(Self {
            system,
            train,
            links,
            drive,
            rig,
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
    mobile: bool,
    values: [f64; 39],
    assembly: Option<Assembly>,
}

impl Default for VehicleDrive {
    fn default() -> Self {
        Self::instantiate()
    }
}

impl VehicleDrive {
    /// Fixed dynamometer with references in [VARIABLES].
    pub fn instantiate() -> Self {
        Self::new(false)
    }

    /// Free rolling 4WD rig with references in [vehicle_variables].
    /// Steering in `[-1, 1]` commands ±40 N·m on each front kingpin.
    /// The rigid bearing mounts have no suspension travel. Tires and road
    /// are external, supplying world-space loads at communication points.
    pub fn instantiate_vehicle() -> Self {
        Self::new(true)
    }

    /// `is_cosimulation_available` of FMU_Dynamometer and FMU_WheeledVehicle:
    /// both units are co-simulation units.
    pub fn is_cosimulation_available(&self) -> bool {
        true
    }

    /// `is_modelexchange_available`: false, as FMU_WheeledVehicle.h:70
    /// advertises; neither unit has a model-exchange interface.
    pub fn is_modelexchange_available(&self) -> bool {
        false
    }

    fn new(mobile: bool) -> Self {
        let mut values = [0.; 39];
        values[0] = 1e-3;
        Self {
            phase: Phase::Instantiated,
            time: 0.,
            stop: None,
            configured: false,
            mobile,
            values,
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
        self.assembly = Some(Assembly::new(self.mobile)?);
        self.phase = Phase::Step;
        Some(())
    }

    pub fn get_real(&self, reference: u32) -> Option<f64> {
        if self.mobile {
            let index = reference as usize;
            return self
                .values
                .get(index)
                .copied()
                .or_else(|| Rig::output(self.assembly.as_ref(), index));
        }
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
            if !value.is_finite()
                || (!self.mobile && reference >= 6)
                || (self.mobile && reference == 2 && value.abs() > 1.)
                || (reference == 0 && (value <= 0. || self.phase == Phase::Step))
            {
                return None;
            }
            *values.get_mut(reference as usize)? = value;
        }
        self.values = values;
        Some(())
    }

    /// Hold the inputs over a communication interval. The last internal step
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
        if let Some(rig) = &a.rig {
            rig.apply(&mut a.system, &self.values)?;
        } else {
            for (shaft, moment) in a.train.shafts[..4].iter_mut().zip(&self.values[2..]) {
                shaft.torque = -moment;
            }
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
        *self = Self::new(self.mobile);
    }
}
