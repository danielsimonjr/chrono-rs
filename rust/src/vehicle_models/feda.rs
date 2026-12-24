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
/// `std::invalid_argument` in `Initialize`. The port reader refuses the file
/// as well, so the description of such a pressure does not build a tire.
pub fn pac02_json(pressure: f64) -> Option<String> {
    let file = PAC02_TIR[pac02_file(pressure)?];
    super::render("FEDA_Pac02Tire", false, |r| {
        (r.path == "TIR Specification File").then(|| format!("\"{file}\""))
    })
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
