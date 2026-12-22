//! WebAssembly access to `crate::fea::rotutils` (ChRotUtils.h). Results go to the shared output buffer; a count of zero
//! means non-finite input.
use super::geometry::DATA;
use crate::{fea::rotutils, math::Vec3};

fn publish(values: &[f64]) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend_from_slice(values);
        data.len()
    })
}

/// All functions at the rotation vector `phi` (rad), 90 values: RotCo with counts 1 to 6 (21), CoeffCStar, CoeffEStar
/// (2), Rot, DRot, RotAndDRot (two matrices), DRot_IT, DRot_I (row-major, 9 each), VecRot(Rot(phi)) and Elle(phi, a).
#[no_mangle]
pub extern "C" fn rotutils_evaluate(px: f64, py: f64, pz: f64, ax: f64, ay: f64, az: f64) -> usize {
    let (phi, a) = (Vec3::new(px, py, pz), Vec3::new(ax, ay, az));
    if !phi.is_finite() || !a.is_finite() {
        return 0;
    }
    let mut out = Vec::with_capacity(90);
    for count in 1..=6 {
        let Some(c) = rotutils::coefficients(count, phi) else {
            return 0;
        };
        out.extend_from_slice(&c[..count]);
    }
    out.push(rotutils::coefficient_c_star(phi));
    out.extend(rotutils::coefficients_e_star(phi));
    let (p, g) = rotutils::rot_and_drot(phi);
    let matrices = [
        rotutils::rot(phi),
        rotutils::drot(phi),
        p,
        g,
        rotutils::drot_inverse_transpose(phi),
        rotutils::drot_inverse(phi),
    ];
    for m in matrices {
        out.extend(m.iter().flatten());
    }
    let back = rotutils::vec_rot(&rotutils::rot(phi));
    out.extend([back.x, back.y, back.z]);
    out.extend(rotutils::elle(phi, a).iter().flatten());
    publish(&out)
}

/// `VecRot` of a row-major 3×3 matrix: 3 values.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn rotutils_vec_rot(
    m00: f64,
    m01: f64,
    m02: f64,
    m10: f64,
    m11: f64,
    m12: f64,
    m20: f64,
    m21: f64,
    m22: f64,
) -> usize {
    let m = [[m00, m01, m02], [m10, m11, m12], [m20, m21, m22]];
    if !m.iter().flatten().all(|x| x.is_finite()) {
        return 0;
    }
    let v = rotutils::vec_rot(&m);
    publish(&[v.x, v.y, v.z])
}
