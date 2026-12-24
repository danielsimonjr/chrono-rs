//! WebAssembly access to the ChContactForcePhysicalSMC law of `crate::physics::physical_smc_force`.
use super::geometry::{DATA, INPUT};
use crate::{
    math::Vec3,
    physics::{
        contact_material::CompositeSmc, physical_smc_force, PhysicalSmcError, PhysicalSmcLaw,
        PhysicalSmcSettings, TangentialModel,
    },
};

/// Input: 22 f64 values: slip threshold, step, kn, gn, kt, gt, mu, adhesion, DMT, Perko, rolling, spinning, delta,
/// normal xyz, vel1 xyz, vel2 xyz. `law` is 0 Hooke or 1 Hertz, `model` 0 None, 1 OneStep or 2 MultiStep. Output: the
/// force xyz on object 2 in N. Returns 3, or the negative error code: -1 mu, -2 kn, -3 gn, -4 kt, -5 gt, -6 an
/// unsupported option, -7 an unsupported law or model code or input length, -8 an input that is not finite.
#[no_mangle]
pub extern "C" fn physical_smc_force_evaluate(law: u32, model: u32) -> i32 {
    let values: Vec<f64> = INPUT.with_borrow(|bytes| {
        if bytes.len() != 22 * 8 {
            return Vec::new();
        }
        bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| f64::from_le_bytes(*c))
            .collect()
    });
    let law = match law {
        0 => PhysicalSmcLaw::Hooke,
        1 => PhysicalSmcLaw::Hertz,
        _ => return -7,
    };
    let tangential = match model {
        0 => TangentialModel::None,
        1 => TangentialModel::OneStep,
        2 => TangentialModel::MultiStep,
        _ => return -7,
    };
    let [threshold, step, kn, gn, kt, gt, mu, adhesion, adhesion_dmt, adhesion_perko, rolling, spinning, delta, ref v @ ..] =
        values[..]
    else {
        return -7;
    };
    let vec = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
    let settings = PhysicalSmcSettings {
        tangential,
        slip_threshold: threshold,
        step,
    };
    // The float members of ChContactMaterialCompositeSMC take the values as C++ assigns them.
    let composite = CompositeSmc {
        kn: kn as f32,
        gn: gn as f32,
        kt: kt as f32,
        gt: gt as f32,
        mu_eff: mu as f32,
        adhesion_eff: adhesion as f32,
        adhesion_mult_dmt_eff: adhesion_dmt as f32,
        adhesion_s_perko_eff: adhesion_perko as f32,
        mu_roll_eff: rolling as f32,
        mu_spin_eff: spinning as f32,
        ..CompositeSmc::default()
    };
    match physical_smc_force(law, settings, &composite, vec(0), vec(3), vec(6), delta) {
        Ok(f) => DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([f.x, f.y, f.z]);
            3
        }),
        Err(e) => match e {
            PhysicalSmcError::Friction => -1,
            PhysicalSmcError::NormalStiffness => -2,
            PhysicalSmcError::NormalDamping => -3,
            PhysicalSmcError::TangentialStiffness => -4,
            PhysicalSmcError::TangentialDamping => -5,
            PhysicalSmcError::Unsupported => -6,
            PhysicalSmcError::NotFinite => -8,
        },
    }
}
