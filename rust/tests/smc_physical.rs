//! Replay ChContactForcePhysicalSMC::CalculateForceTorque from `smc-physical.csv` (src/tests/rust/smc-physical.sh):
//! both laws, the None and OneStep models, the slip threshold edge and floor, the damping clamp, the Coulomb cap,
//! float rounding of the composite, and every rejection in the order of the C++ checks.
use chrono_rs::{
    math::Vec3,
    physics::{
        contact_material::CompositeSmc, physical_smc_force, PhysicalSmcError, PhysicalSmcLaw,
        PhysicalSmcSettings, TangentialModel,
    },
};

/// The law is closed-form and evaluated in the C++ operation order, so the results agree to rounding: 1e-11
/// relative to the larger of 1 N and the force (the composite allows forces up to 1e35 N).
const TOLERANCE: f64 = 1e-11;

/// A C++ stream value; `-nan` is the sign of a NaN that the comparison ignores.
fn number(x: &str) -> f64 {
    x.parse().unwrap_or_else(|_| {
        assert!(x.ends_with("nan"), "{x}");
        f64::NAN
    })
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("smc-physical.csv")
        .lines()
        .map(|line| line.split(',').map(number).collect())
        .collect()
}

pub fn evaluate(row: &[f64]) -> Option<Result<Vec3, PhysicalSmcError>> {
    let law = match row[0] as i32 {
        0 => PhysicalSmcLaw::Hooke,
        1 => PhysicalSmcLaw::Hertz,
        _ => return None,
    };
    let tangential = [
        TangentialModel::None,
        TangentialModel::OneStep,
        TangentialModel::MultiStep,
    ][row[1] as usize];
    let settings = PhysicalSmcSettings {
        tangential,
        slip_threshold: row[2],
        step: row[3],
    };
    let c = &row[4..14];
    // The values assigned to the float members of ChContactMaterialCompositeSMC.
    let c = c.iter().map(|&x| x as f32).collect::<Vec<_>>();
    let composite = CompositeSmc {
        kn: c[0],
        gn: c[1],
        kt: c[2],
        gt: c[3],
        mu_eff: c[4],
        adhesion_eff: c[5],
        adhesion_mult_dmt_eff: c[6],
        adhesion_s_perko_eff: c[7],
        mu_roll_eff: c[8],
        mu_spin_eff: c[9],
        ..CompositeSmc::default()
    };
    let v = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
    Some(physical_smc_force(
        law,
        settings,
        &composite,
        v(15),
        v(18),
        v(21),
        row[14],
    ))
}

#[test]
fn replay_compiled_law() {
    let rows = rows();
    assert_eq!(rows.len(), 322);
    let (mut worst, mut forces, mut statuses) = (0f64, 0, [0; 8]);
    for row in &rows {
        assert_eq!(row.len(), 31);
        let status = row[24] as usize;
        statuses[status] += 1;
        let expected = Vec3::new(row[25], row[26], row[27]);
        assert_eq!(
            [row[28], row[29], row[30]],
            [0.; 3],
            "the torque is always zero"
        );
        let code = match evaluate(row) {
            None => 7,
            Some(Err(PhysicalSmcError::Friction)) => 1,
            Some(Err(PhysicalSmcError::NormalStiffness)) => 2,
            Some(Err(PhysicalSmcError::NormalDamping)) => 3,
            Some(Err(PhysicalSmcError::TangentialStiffness)) => 4,
            Some(Err(PhysicalSmcError::TangentialDamping)) => 5,
            Some(Err(PhysicalSmcError::Unsupported)) => 6,
            Some(Err(PhysicalSmcError::NotFinite)) => {
                // C++ has no finiteness check: a NaN overlap passes `delta <= 0`; std::max(0, NaN) gives a zero
                // normal force for Hooke and √NaN makes it NaN for Hertz. Rust rejects the input.
                assert!(row[14].is_nan() && status == 0, "{row:?}");
                continue;
            }
            Some(Ok(force)) => {
                forces += 1;
                let error = (force - expected).norm() / expected.norm().max(1.);
                assert!(error <= TOLERANCE, "{row:?}: {force:?}");
                worst = worst.max(error);
                0
            }
        };
        assert_eq!(code, status, "{row:?}");
    }
    // Every branch is present: forces, zero forces, each rejection.
    assert!(statuses.iter().all(|&n| n > 0), "{statuses:?}");
    assert!(
        rows.iter()
            .filter(|r| r[24] == 0. && r[25..28].iter().all(|&x| x == 0.))
            .count()
            > 20
    );
    assert!(
        rows.iter().filter(|r| r[24] == 0. && r[25] != 0.).count() > 20,
        "tangential forces present"
    );
    println!("{forces} forces, largest relative error {worst:e}");
}

#[test]
fn coulomb_cap_and_threshold_branches_are_exercised() {
    // The capped friction equals mu times the normal force; the threshold rows switch friction on and off.
    let rows = rows();
    let capped = rows.iter().filter(|r| {
        let f = Vec3::new(r[25], r[26], r[27]);
        let n = Vec3::new(r[15], r[16], r[17]);
        let normal = f.dot(n) / n.norm_squared();
        let tangential = (f - n * normal).norm();
        r[24] == 0.
            && normal > 0.
            && (tangential - f64::from(r[8] as f32) * normal * n.norm()).abs()
                < 1e-9 * normal.max(1.)
            && tangential > 0.
    });
    assert!(capped.count() >= 4);
    let edge: Vec<_> = rows
        .iter()
        .filter(|r| r[2] == 0.5 || r[2] == 0.5000000001)
        .collect();
    assert_eq!(edge.len(), 4);
    assert!(edge.iter().all(|r| (r[2] == 0.5) == (r[25] != 0.)));
}

#[test]
fn one_tangential_model_for_the_physical_law_and_the_cosimulation_terrain() {
    // ChSystemSMC::TangentialDisplacementModel has one Rust type: the co-simulation terrain re-exports it.
    let terrain = chrono_rs::vehicle_cosim::RigidTerrain::default();
    let model: TangentialModel = terrain.tangential;
    assert_eq!(model, TangentialModel::OneStep);
}
