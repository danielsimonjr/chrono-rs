use super::geometry::DATA;
use crate::tensor::Tensor;

fn matrix(data: &[f64]) -> Option<[[f64; 3]; 3]> {
    let (rows, tail) = data.as_chunks::<3>();
    if !tail.is_empty() {
        return None;
    }
    rows.try_into().ok()
}

fn query(mode: u32, engineering: bool, data: &[f64]) -> Option<Vec<f64>> {
    let encode = |t: Tensor| {
        if engineering {
            t.engineering()
        } else {
            t.voigt()
        }
    };
    if mode == 2 {
        return Some(encode(Tensor::from_matrix(matrix(data)?)?).to_vec());
    }
    let (first, rest) = data.split_at_checked(6)?;
    let values = first.try_into().ok()?;
    let t = if engineering {
        Tensor::from_engineering(values)?
    } else {
        Tensor::from_voigt(values)?
    };
    match mode {
        0 if rest.is_empty() => {
            let (principal, directions) = t.principal()?;
            let mut out = Vec::with_capacity(48);
            out.extend(t.voigt());
            out.extend(t.engineering());
            out.extend(t.matrix().into_iter().flatten());
            out.extend(t.deviator().voigt());
            out.extend(t.invariants());
            out.extend(t.deviatoric_invariants());
            out.extend([t.von_mises(), t.mean(), t.octahedral_shear()]);
            out.extend(principal);
            out.extend(directions.into_iter().flatten());
            Some(out)
        }
        1 => Some(encode(t.rotate(matrix(rest)?)?).to_vec()),
        3 if !engineering => Some(vec![
            t.work(Tensor::from_engineering(rest.try_into().ok()?)?)
        ]),
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn tensor_query(mode: u32, engineering: u32) -> usize {
    if engineering > 1 {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        let Some(result) = query(mode, engineering == 1, data) else {
            return 0;
        };
        if !result.iter().all(|x| x.is_finite()) {
            return 0;
        }
        *data = result;
        data.len()
    })
}
