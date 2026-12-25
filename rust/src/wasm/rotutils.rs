//! WebAssembly access to `crate::fea::rotutils` (ChRotUtils.h) and `crate::fea::corotation` (ChMatrixCorotation.h).
//! Results go to the shared output buffer; a count of zero
//! means invalid input.
use super::geometry::DATA;
use crate::{
    fea::{
        corotation::{self, Block},
        rotutils,
    },
    math::Vec3,
    matrix::{DenseMatrix, StorageOrder},
};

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

/// `SerCoeff` (6 x 9, row major), `SerTrunc` (6) and `SerThrsh` (6).
#[no_mangle]
pub extern "C" fn rotutils_series() -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(rotutils::SERIES.as_flattened());
        data.extend(rotutils::TRUNCATION.map(|n| n as f64));
        data.extend(rotutils::THRESHOLD);
        data.len()
    })
}

/// `ChMatrixCorotation`. Input in the shared buffer: K (`rows` x `cols`, row
/// major), then `count` rotations of 9 values (row major). Mode 0 is
/// `ComputeCK` and 1 `ComputeKCt` with one shared rotation (`count` 1); 2
/// and 3 are the overloads with one rotation per block. At most
/// `MAX_ENTRIES` entries of K and `MAX_SIZE / 3` rotations. Output: the
/// result, row major; 0 for invalid input.
#[no_mangle]
pub extern "C" fn fea_corotation(
    mode: u32,
    rows: usize,
    cols: usize,
    blocks: usize,
    count: usize,
) -> usize {
    DATA.with_borrow_mut(|data| {
        let result = (|| {
            let n = rows.checked_mul(cols)?;
            if n > corotation::MAX_ENTRIES
                || count > corotation::MAX_SIZE / 3
                || data.len() != n.checked_add(count.checked_mul(9)?)?
            {
                return None;
            }
            let k = DenseMatrix::new(rows, cols, data[..n].to_vec(), StorageOrder::RowMajor)?;
            let rotations: Vec<Block> = data[n..]
                .as_chunks::<9>()
                .0
                .iter()
                .map(|r| [[r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]])
                .collect();
            match (mode, rotations.as_slice()) {
                (0, [r]) => corotation::compute_ck(&k, r, blocks),
                (1, [r]) => corotation::compute_kct(&k, r, blocks),
                (2, list) => corotation::compute_ck_blocks(&k, list, blocks),
                (3, list) => corotation::compute_kct_blocks(&k, list, blocks),
                _ => None,
            }
        })();
        data.clear();
        match result {
            Some(m) if !m.values().is_empty() => {
                data.extend(m.values());
                data.len()
            }
            _ => 0,
        }
    })
}
