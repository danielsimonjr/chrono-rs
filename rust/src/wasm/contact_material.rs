//! Surface contact materials and their pair composites, independent of the
//! live rigid system.
use super::geometry::DATA;
use crate::physics::contact_material::{
    CombineLaw, CompositeNsc, CompositeSmc, CompositionLaws, ContactMaterial, ContactMaterialData,
    ContactMaterialNsc, ContactMaterialSmc, ContactMethod, SurfaceFriction,
};

pub(super) fn method(code: u32) -> Option<ContactMethod> {
    match code {
        0 => Some(ContactMethod::Nsc),
        1 => Some(ContactMethod::Smc),
        _ => None,
    }
}

// Every value must survive the conversion to single precision unchanged in
// kind: a finite double that overflows a float is rejected.
pub(super) fn floats<const N: usize>(values: &[f64]) -> Option<[f32; N]> {
    let values: &[f64; N] = values.try_into().ok()?;
    let out = values.map(|v| v as f32);
    out.iter().all(|v| v.is_finite()).then_some(out)
}

fn friction(v: &[f32]) -> SurfaceFriction {
    SurfaceFriction {
        static_friction: v[0],
        sliding_friction: v[1],
        rolling_friction: v[2],
        spinning_friction: v[3],
        restitution: v[4],
    }
}

pub(super) fn nsc(values: &[f64]) -> Option<ContactMaterialNsc> {
    let v = floats::<11>(values)?;
    Some(ContactMaterialNsc {
        friction: friction(&v),
        cohesion: v[5],
        dampingf: v[6],
        compliance: v[7],
        compliance_t: v[8],
        compliance_rolling: v[9],
        compliance_spinning: v[10],
    })
}

pub(super) fn smc(values: &[f64]) -> Option<ContactMaterialSmc> {
    let v = floats::<14>(values)?;
    Some(ContactMaterialSmc {
        friction: friction(&v),
        young_modulus: v[5],
        poisson_ratio: v[6],
        constant_adhesion: v[7],
        adhesion_mult_dmt: v[8],
        adhesion_s_perko: v[9],
        kn: v[10],
        kt: v[11],
        gn: v[12],
        gt: v[13],
    })
}

/// The composite of the 11 members in declaration order.
pub(super) fn composite_nsc(values: &[f64]) -> Option<CompositeNsc> {
    let [fixed, slide, roll, spin, cr, cohesion, dampingf, c, ct, cr_roll, cr_spin] =
        floats(values)?;
    Some(CompositeNsc {
        static_friction: fixed,
        sliding_friction: slide,
        rolling_friction: roll,
        spinning_friction: spin,
        restitution: cr,
        cohesion,
        dampingf,
        compliance: c,
        compliance_t: ct,
        compliance_rolling: cr_roll,
        compliance_spinning: cr_spin,
    })
}

/// The composite of the 13 members in declaration order.
pub(super) fn composite_smc(values: &[f64]) -> Option<CompositeSmc> {
    let [e, g, mu, roll, spin, cr, adhesion, dmt, perko, kn, kt, gn, gt] = floats(values)?;
    Some(CompositeSmc {
        e_eff: e,
        g_eff: g,
        mu_eff: mu,
        mu_roll_eff: roll,
        mu_spin_eff: spin,
        cr_eff: cr,
        adhesion_eff: adhesion,
        adhesion_mult_dmt_eff: dmt,
        adhesion_s_perko_eff: perko,
        kn,
        kt,
        gn,
        gt,
    })
}

fn friction_values(f: &SurfaceFriction) -> [f32; 5] {
    [
        f.static_friction,
        f.sliding_friction,
        f.rolling_friction,
        f.spinning_friction,
        f.restitution,
    ]
}

pub(super) fn material_values(material: &ContactMaterial) -> Vec<f32> {
    match material {
        ContactMaterial::Nsc(m) => {
            let mut out = friction_values(&m.friction).to_vec();
            out.extend([
                m.cohesion,
                m.dampingf,
                m.compliance,
                m.compliance_t,
                m.compliance_rolling,
                m.compliance_spinning,
            ]);
            out
        }
        ContactMaterial::Smc(m) => {
            let mut out = friction_values(&m.friction).to_vec();
            out.extend([
                m.young_modulus,
                m.poisson_ratio,
                m.constant_adhesion,
                m.adhesion_mult_dmt,
                m.adhesion_s_perko,
                m.kn,
                m.kt,
                m.gn,
                m.gt,
            ]);
            out
        }
    }
}

fn replace(data: &mut Vec<f64>, values: &[f32]) -> i32 {
    data.clear();
    data.extend(values.iter().map(|&v| f64::from(v)));
    data.len() as i32
}

fn combine(data: &[f64], code: u32) -> Option<Vec<f32>> {
    let width = match method(code)? {
        ContactMethod::Nsc => 11,
        ContactMethod::Smc => 14,
    };
    if data.len() != 8 + 2 * width {
        return None;
    }
    let mut laws = [CombineLaw::Min; 8];
    for (law, &c) in laws.iter_mut().zip(&data[..8]) {
        *law = CombineLaw::from_code(c)?;
    }
    let laws = CompositionLaws(laws);
    let (a, b) = data[8..].split_at(width);
    Some(match method(code)? {
        ContactMethod::Nsc => CompositeNsc::new(&laws, &nsc(a)?, &nsc(b)?)?
            .values()
            .to_vec(),
        ContactMethod::Smc => CompositeSmc::new(&laws, &smc(a)?, &smc(b)?)?
            .values()
            .to_vec(),
    })
}

/// Read eight law codes (0 min, 1 max, 2 sum, 3 mean) for friction,
/// cohesion, restitution, damping, compliance, adhesion multiplier,
/// stiffness and damping coefficient, then two NSC materials of 11 values
/// (method 0) or two SMC materials of 14 values (method 1). Return the 11
/// or 13 composite members. Invalid input returns -1 and keeps the input.
#[no_mangle]
pub extern "C" fn contact_material_composite(method: u32) -> i32 {
    DATA.with_borrow_mut(|data| match combine(data, method) {
        Some(values) => replace(data, &values),
        None => -1,
    })
}

/// Write the 11 NSC or 14 SMC values of `DefaultMaterial`, or return -1.
#[no_mangle]
pub extern "C" fn contact_material_default(code: u32) -> i32 {
    let Some(method) = method(code) else {
        return -1;
    };
    let values = material_values(&ContactMaterial::default_material(method));
    DATA.with_borrow_mut(|data| replace(data, &values))
}

/// `GetContactMethod` of `DefaultMaterial(code)` (kind 0) or of `CreateMaterial(code)` from the default data (kind
/// 1): 0 for NSC, 1 for SMC, or -1.
#[no_mangle]
pub extern "C" fn contact_material_method(kind: u32, code: u32) -> i32 {
    let Some(method) = method(code) else {
        return -1;
    };
    let material = match kind {
        0 => ContactMaterial::default_material(method),
        1 => match ContactMaterialData::default().create_material(method) {
            Some(m) => m,
            None => return -1,
        },
        _ => return -1,
    };
    i32::from(material.method() == ContactMethod::Smc)
}

/// Write the 11 members of `ChContactMaterialCompositeNSC()` (code 0) or the 13 of `ChContactMaterialCompositeSMC()`
/// (code 1), all zero, or return -1.
#[no_mangle]
pub extern "C" fn contact_material_composite_default(code: u32) -> i32 {
    let values = match method(code) {
        Some(ContactMethod::Nsc) => CompositeNsc::default().values().to_vec(),
        Some(ContactMethod::Smc) => CompositeSmc::default().values().to_vec(),
        None => return -1,
    };
    DATA.with_borrow_mut(|data| replace(data, &values))
}

/// Read the eight `ChContactMaterialData` values mu, cr, Y, nu, kn, gn, kt
/// and gt, or none for the defaults, and write the material that
/// `CreateMaterial` makes. Invalid input returns -1 and keeps the input.
#[no_mangle]
pub extern "C" fn contact_material_create(code: u32) -> i32 {
    DATA.with_borrow_mut(|data| {
        let created = (|| {
            let d = if data.is_empty() {
                ContactMaterialData::default()
            } else {
                let [mu, cr, young, poisson, kn, gn, kt, gt] = floats::<8>(data)?;
                ContactMaterialData {
                    mu,
                    cr,
                    young,
                    poisson,
                    kn,
                    gn,
                    kt,
                    gt,
                }
            };
            d.create_material(method(code)?)
        })();
        match created {
            Some(m) => replace(data, &material_values(&m)),
            None => -1,
        }
    })
}
