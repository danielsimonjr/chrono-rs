//! DATA input is the reference model followed by one trial state. All
//! dimensions are bounded before calculating any matrix entry counts.
use super::geometry::DATA;
use crate::{
    ffrf::{Evaluation, Model},
    math::{Quat, Vec3},
};

fn with_model<T>(
    n: usize,
    count: usize,
    width: usize,
    mut input: &[f64],
    use_model: impl FnOnce(Model, &[f64]) -> Option<T>,
) -> Option<T> {
    if !(6..=crate::dense::MAX_DOF / 3).contains(&n)
        || !matches!(width, 3 | 6)
        || count == 0
        || count > n / width
    {
        return None;
    }
    let d = n + 6;
    let mut take = |k: usize| input.split_off(..k);
    let boundary = take(count * 3)?
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| Vec3::new(x, y, z))
        .collect::<Vec<_>>();
    let rotations = if width == 6 {
        take(count * 4)?
            .as_chunks::<4>()
            .0
            .iter()
            .map(|&[w, x, y, z]| Quat::new(w, x, y, z))
            .collect::<Vec<_>>()
    } else {
        vec![]
    };
    let model = Model {
        boundary: &boundary,
        rotations: &rotations,
        stiffness: take(n * n)?,
        damping: take(n * n)?,
        gamma: take(6 * n)?,
        m0: take(d * d)?,
        c: take(3 * n * d)?,
        h: take(9 * n * n)?,
    };
    use_model(model, input)
}

#[no_mangle]
pub extern "C" fn ffrf_validate(n: usize, count: usize, width: usize) -> bool {
    DATA.with_borrow(|data| {
        with_model(n, count, width, data, |model, tail| {
            if !tail.is_empty() {
                return None;
            }
            model.validate()
        })
        .is_some()
    })
}

fn evaluate(n: usize, count: usize, width: usize, input: &[f64]) -> Option<Evaluation> {
    with_model(n, count, width, input, |model, mut state| {
        let d = n + 6;
        let mut take = |k: usize| state.split_off(..k);
        let &[w, x, y, z, gx, gy, gz] = take(7)? else {
            return None;
        };
        let q = take(n)?;
        let speed = take(d)?;
        if !state.is_empty() {
            return None;
        }
        model.evaluate(Quat::new(w, x, y, z), Vec3::new(gx, gy, gz), q, speed)
    })
}

#[no_mangle]
pub extern "C" fn ffrf_evaluate(n: usize, count: usize, width: usize) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(e) = evaluate(n, count, width, data) else {
            return 0;
        };
        data.clear();
        data.extend(e.elastic_rate);
        data.extend(e.convective);
        data.extend(e.local_mass);
        data.extend(e.mass);
        data.extend(e.force);
        data.extend(e.constraint);
        data.extend(e.constraint_rate);
        data.extend(e.jacobian);
        data.len()
    })
}

/// `ffrf_rotation::LeftCoefficients`, `Skew` and `InverseLeft` (ChFfrfRotation.h) at `theta` (rad): a, b, then the two
/// row-major matrices, 20 values. Zero for non-finite input or results.
#[no_mangle]
pub extern "C" fn ffrf_rotation_maps(x: f64, y: f64, z: f64) -> usize {
    let t = Vec3::new(x, y, z);
    let (Some((a, b)), Some(l)) = (
        crate::ffrf::left_coefficients(t),
        crate::ffrf::inverse_left(t),
    ) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([a, b]);
        data.extend(crate::ffrf::skew(t).iter().flatten());
        data.extend(l.iter().flatten());
        data.len()
    })
}
