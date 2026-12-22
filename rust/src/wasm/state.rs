//! Each call takes body offsets followed by one or two concatenated vectors.
//! Success returns one plus the output width, including for an empty state.
use super::geometry::{index, DATA};
use crate::timestepper::{StateDelta, StateLayout, StateVector};

fn evaluate(
    op: u32,
    nv: usize,
    body_count: usize,
    width: usize,
    factor: f64,
    data: &[f64],
) -> Option<Vec<f64>> {
    if body_count > nv / 6 || nv > 1 << 20 {
        return None;
    }
    let (offsets, inputs) = data.split_at_checked(body_count)?;
    let bodies = offsets
        .iter()
        .copied()
        .map(index)
        .collect::<Option<Vec<_>>>()?;
    let layout = StateLayout::new(nv, &bodies).ok()?;
    let (a, b) = inputs.split_at_checked(width)?;
    if op == 0 && inputs.is_empty() {
        return Some(vec![layout.position_size() as f64]);
    }
    let state = || StateVector::new(a, Some(&layout)).ok();
    let delta = || StateDelta::new(b, Some(&layout)).ok();
    let result = match op {
        1 => layout.pack(a, b),
        2 => state()?.increment(&delta()?),
        3 => state()?.decrement(&delta()?),
        4 => return layout.get_increment(a, b).ok(),
        5 => state()?.plus_vector(b),
        6 => state()?.minus_vector(b),
        7 if b.is_empty() => state()?.scaled(factor),
        8 if b.is_empty() => return Some((-state()?).into_values()),
        9 if b.is_empty() => {
            layout.split(a).ok()?;
            return Some(a.to_vec());
        }
        _ => return None,
    };
    result.ok().map(StateVector::into_values)
}

#[no_mangle]
pub extern "C" fn state_vector(
    op: u32,
    nv: usize,
    body_count: usize,
    width: usize,
    factor: f64,
) -> usize {
    DATA.with_borrow_mut(|data| {
        if let Some(result) = evaluate(op, nv, body_count, width, factor, data) {
            *data = result;
            data.len() + 1
        } else {
            0
        }
    })
}
