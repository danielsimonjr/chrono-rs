//! Parts of the FED-alpha model (chrono_models/vehicle/feda) whose values
//! depend on an option of the class, beyond the fixed descriptions of the
//! tables.
//!
//! `FEDA_Pac02Tire` (ChPac02Tire) loads one of four TIR files of
//! `data/vehicle/feda/tires` in `SetMFParams`, by the inflation pressure that
//! `ChTire::SetPressure` stored (0 Pa unless set; the `FEDA` wrapper sets
//! 60 psi). The constructor argument `pressure_level` (default 2) is not used
//! by the C++ class: the file follows the pressure only. [pac02_json] gives
//! the description with the file of a pressure; the table holds the one of
//! the constructor default, 0 Pa.
//!
//! `FEDA_DoubleWishboneFront` and `FEDA_DoubleWishboneRear` take the ride height, which sets the pressure of the air
//! spring, and the damper mode: [suspension_json].
//!
//! [FedaVehicle] is `FEDA_Vehicle`.
use super::{
    cars::{brake_class, CarSpec},
    BrakeType,
};
use crate::{
    json::Value,
    links::{LinkTsda, TsdaForce, TsdaOde, TsdaSample},
    math::Vec3,
    shaft::lookup,
};
use std::sync::Arc;

/// The TIR files of `FEDA_Pac02Tire` by `data/vehicle` path, for 40, 60, 70
/// and 95 psi.
pub const PAC02_TIR: [&str; 4] = [
    "feda/tires/335_65R22_5_G275MSA_40psi.tir",
    "feda/tires/335_65R22_5_G275MSA_60psi.tir",
    "feda/tires/335_65R22_5_G275MSA_70psi.tir",
    "feda/tires/335_65R22_5_G275MSA_95psi.tir",
];

/// Conversion of `FEDA_Pac02Tire::SetMFParams` from kPa to psi.
pub const KPA_TO_PSI: f64 = 0.145038;

/// The psi bounds below which `FEDA_Pac02Tire::SetMFParams` takes the 40,
/// 60 and 70 psi file; at or above the last one it takes the 95 psi file.
pub const PAC02_PRESSURE_LIMITS: [f64; 3] = [50., 65., 82.5];

/// The tire pressure of the `FEDA` wrapper, `60 * 6894.76` Pa.
pub const WRAPPER_TIRE_PRESSURE: f64 = 60. * 6894.76;

/// Index in [PAC02_TIR] of the file that `FEDA_Pac02Tire::SetMFParams`
/// loads for an inflation `pressure` in Pa: the pressure in psi,
/// `(pressure / 1000) * 0.145038`, below 50 gives the 40 psi file, below 65
/// the 60 psi file, below 82.5 the 70 psi file, else the 95 psi file. A
/// negative pressure takes the 40 psi file, as in C++. `None` for a pressure
/// that is not finite (the C++ comparisons would all fail and load the 95
/// psi file).
pub fn pac02_file(pressure: f64) -> Option<usize> {
    if !pressure.is_finite() {
        return None;
    }
    let psi = (pressure / 1000.) * KPA_TO_PSI;
    Some(
        PAC02_PRESSURE_LIMITS
            .iter()
            .position(|&limit| psi < limit)
            .unwrap_or(PAC02_TIR.len() - 1),
    )
}

/// The description of `FEDA_Pac02Tire` in the schema of the Pac02Tire
/// template, with the TIR file that the class loads at the inflation
/// `pressure` in Pa ([pac02_file]); read it with
/// [crate::wheel::Pac02Tire::from_json_with] and [super::tir]. `None` for a
/// pressure that is not finite.
///
/// The 70 psi file (65 to 82.5 psi) ends its `[DEFLECTION_LOAD_CURVE]` with a
/// blank line, which `ChPac02Tire::LoadVerticalTable` passes to `std::stod`
/// (ChPac02Tire.cpp:1451-1478): the compiled class throws
/// `std::invalid_argument` in `Initialize`. The port reader skips the blank
/// line, and refuses the file with `compiled_quirks` as the class does.
pub fn pac02_json(pressure: f64) -> Option<String> {
    let file = PAC02_TIR[pac02_file(pressure)?];
    super::render("FEDA_Pac02Tire", false, |r| {
        (r.path == "TIR Specification File").then(|| format!("\"{file}\""))
    })
}

/// The axle of a FED-alpha double wishbone: `FEDA_DoubleWishboneFront` or `FEDA_DoubleWishboneRear`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axle {
    Front,
    Rear,
}

impl Axle {
    /// The C++ class of the axle.
    pub fn class(self) -> &'static str {
        match self {
            Self::Front => "FEDA_DoubleWishboneFront",
            Self::Rear => "FEDA_DoubleWishboneRear",
        }
    }
}

/// The constant `psi2pascal` of FEDA_DoubleWishbone.cpp, in Pa/psi.
pub const PSI_TO_PASCAL: f64 = 6894.7572932;

/// `m_air_pressure`: the pressure in psi of the front and the rear air springs at the rest length for the ride heights
/// 0 (low), 1 (on road) and 2 (obstacle crossing).
pub const AIR_PRESSURE: [[f64; 3]; 2] = [[18., 41.5, 110.], [41., 72., 150.]];

/// Coefficient in N·s/m, for both strokes, and degressivity in s/m in compression and in extension of the passive
/// shocks of the damper modes 2 (low damping) and 3 (high damping).
pub const PASSIVE_SHOCK: [[f64; 3]; 2] = [[38097.1, 2.45786, 2.83566], [160650., 11.579, 7.46883]];

// FEDA_ShockODE uses the measured tables, including their outer points, on both axles.
const HF: &[[f64; 2]] = &[
    [-5.0, -93494.0202],
    [-0.33, -10335.0],
    [-0.22, -8376.0],
    [-0.13, -5789.0],
    [-0.05, -2672.0],
    [-0.02, -654.0],
    [0.0, 0.0],
    [0.02, 652.0],
    [0.05, 1649.0],
    [0.13, 2975.0],
    [0.22, 4718.0],
    [0.33, 7496.0],
    [5.0, 62719.72222],
];
const LF: &[[f64; 2]] = &[
    [-5.0, -92405.19192],
    [-1.0, -22292.06061],
    [-0.33, -10548.0],
    [-0.22, -8620.0],
    [-0.13, -6669.0],
    [-0.05, -2935.0],
    [-0.02, -986.0],
    [0.0, 0.0],
    [0.02, 766.0],
    [0.05, 3621.0],
    [0.13, 12628.0],
    [0.22, 14045.0],
    [0.33, 15444.0],
    [5.0, 74851.94949],
];

struct Shock;

impl TsdaForce for Shock {
    fn evaluate(&self, sample: &TsdaSample) -> f64 {
        -sample.states[1]
    }
}

impl TsdaOde for Shock {
    fn initial_conditions(&self, _: &LinkTsda) -> Vec<f64> {
        vec![0., 0.]
    }

    fn rhs(&self, sample: &TsdaSample) -> Vec<f64> {
        let velocity = sample.velocity;
        let delayed = sample.states[0];
        let mut force = lookup(HF, velocity);
        // Extension alone adds the low frequency force. Its input can still be negative after a reversal.
        if velocity > 0. {
            force += lookup(LF, velocity.min(delayed));
        }
        vec![
            (velocity - delayed) / 0.04,
            (force - sample.states[1]) / 0.001,
        ]
    }
}

pub(crate) fn shock_link() -> Option<LinkTsda> {
    let mut link = LinkTsda::new();
    let shock = Arc::new(Shock);
    link.register_force_functor(Some(shock.clone()));
    link.register_ode(shock).then_some(link)
}

/// The description of `FEDA_DoubleWishboneFront` or `FEDA_DoubleWishboneRear` for the constructor arguments
/// `ride_height`, which the class clamps to 0 to 2, and `damper_mode`: 2 and 3 are the passive shocks of
/// [PASSIVE_SHOCK]. The table holds the arguments (2, 2), the defaults of the rear class.
///
/// Mode 1 installs the frequency selective shock via [crate::physics::System::set_spring_ode].
/// A mode outside 1 to 3 has no force functor in the class and returns None here.
pub fn suspension_json(axle: Axle, ride_height: i32, damper_mode: i32) -> Option<String> {
    if damper_mode == 1 {
        // Replace the passive law, keeping the two mount points.
        let Value::Object(mut fields) = Value::parse(&suspension_json(axle, ride_height, 2)?)?
        else {
            return None;
        };
        let (_, Value::Object(shock)) = fields.iter_mut().find(|(key, _)| key == "Shock")? else {
            return None;
        };
        shock.retain(|(key, _)| key.starts_with("Location "));
        shock.push(("FEDA Shock ODE".into(), Value::Bool(true)));
        let mut text = String::new();
        Value::Object(fields).write(&mut text);
        return Some(text);
    }
    let index = usize::try_from(damper_mode).ok()?.checked_sub(2)?;
    let [coefficient, compression, expansion] = *PASSIVE_SHOCK.get(index)?;
    let pressure = AIR_PRESSURE[axle as usize][ride_height.clamp(0, 2) as usize] * PSI_TO_PASCAL;
    super::render(axle.class(), false, |r| {
        let value = match r.path {
            "Spring|Air Spring Pressure" => pressure,
            "Shock|Damping Coefficient" => coefficient,
            "Shock|Degressivity Compression" => compression,
            "Shock|Degressivity Expansion" => expansion,
            _ => return None,
        };
        Some(format!("{value:?}"))
    })
}

/// `FEDA_Vehicle`: the FED-alpha with double wishbones on both axles, a Pitman arm steering, an anti-roll bar in front and
/// a 4WD shaft driveline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FedaVehicle {
    /// `brake_type`.
    pub brake: BrakeType,
    /// `damperMode`: 1, 2 or 3, see [suspension_json].
    pub damper_mode: i32,
    /// `fixed`: the chassis is fixed to the ground.
    pub fixed: bool,
    /// Keep the ride height of the constructor after [Self::set_ride_height]. `FEDA_Vehicle::SetRideHeight`
    /// (FEDA_Vehicle.h:79) stores a value that only the constructor reads (FEDA_Vehicle.cpp:73-76), so the compiled
    /// setter has no effect. The vehicle also starts as the compiled `Initialize`: [CarSpec::install].
    pub compiled_quirks: bool,
    built: i32,
    ride_height: i32,
}

impl Default for FedaVehicle {
    /// The default arguments of the constructor: simple brakes, ride height 1, damper mode 2.
    fn default() -> Self {
        Self::new(BrakeType::Simple, 1, 2)
    }
}

impl FedaVehicle {
    /// The constructor: `ride_height` is clamped to 0 (low), 1 (on road) or 2 (obstacle crossing).
    pub fn new(brake: BrakeType, ride_height: i32, damper_mode: i32) -> Self {
        let ride_height = ride_height.clamp(0, 2);
        Self {
            brake,
            damper_mode,
            fixed: false,
            compiled_quirks: false,
            built: ride_height,
            ride_height,
        }
    }

    /// `SetRideHeight`, clamped to 0 to 2, for the next [Self::spec].
    pub fn set_ride_height(&mut self, ride_height: i32) {
        self.ride_height = ride_height.clamp(0, 2);
    }

    /// The ride height that [Self::spec] builds.
    pub fn ride_height(&self) -> i32 {
        if self.compiled_quirks {
            self.built
        } else {
            self.ride_height
        }
    }

    /// The vehicle with its parts. None for a damper mode that [suspension_json] refuses.
    pub fn spec(&self) -> Option<CarSpec> {
        let brake = brake_class("FEDA", self.brake);
        let manifest = super::render("FEDA_Vehicle", false, |r| {
            r.path
                .ends_with("Brake Input File")
                .then(|| format!("\"{brake}\""))
        })?;
        let mut files = super::owned_files("FEDA_Vehicle")?;
        files.insert(brake.clone(), super::json(&brake)?);
        for axle in [Axle::Front, Axle::Rear] {
            let text = suspension_json(axle, self.ride_height(), self.damper_mode)?;
            files.insert(axle.class().to_owned(), text);
        }
        CarSpec::new(manifest, files, self.fixed, self.compiled_quirks)
    }

    /// `LogHardpointLocations`: the left hardpoints in m of the front, then of the rear suspension by their
    /// `ChDoubleWishbone::PointId` names, in the frame of the suspension. None as [Self::spec].
    pub fn hardpoint_locations(&self) -> Option<[Vec<(&'static str, Vec3)>; 2]> {
        let spec = self.spec()?;
        let points = |axle| {
            spec.suspension(axle)?
                .hardpoint_locations(Vec3::ZERO, false)
        };
        Some([points(0)?, points(1)?])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn files_follow_the_pressure() {
        let psi = 1000. / KPA_TO_PSI;
        assert_eq!(pac02_file(0.), Some(0));
        assert_eq!(pac02_file(-1.), Some(0));
        assert_eq!(pac02_file(49.9 * psi), Some(0));
        assert_eq!(pac02_file(50.1 * psi), Some(1));
        assert_eq!(pac02_file(WRAPPER_TIRE_PRESSURE), Some(1));
        assert_eq!(pac02_file(70. * psi), Some(2));
        assert_eq!(pac02_file(82.6 * psi), Some(3));
        assert_eq!(pac02_file(f64::MAX), Some(3));
        assert_eq!(pac02_file(f64::NAN), None);
        assert_eq!(pac02_file(f64::INFINITY), None);
        assert_eq!(pac02_json(f64::NAN), None);
        let text = pac02_json(WRAPPER_TIRE_PRESSURE).unwrap();
        assert!(text.contains(PAC02_TIR[1]) && !text.contains(PAC02_TIR[0]));
        // The table holds the class default, 0 Pa.
        assert_eq!(
            pac02_json(0.).unwrap(),
            super::super::json("FEDA_Pac02Tire").unwrap()
        );
        for file in PAC02_TIR {
            assert!(super::super::tir(file).is_some());
        }
    }
}
