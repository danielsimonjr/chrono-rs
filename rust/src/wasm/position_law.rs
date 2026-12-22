//! Stateless translation samples. Scalar callbacks and curves run outside the
//! Wasm instance, so no borrowed buffer is held while evaluating user code.
use super::geometry::DATA;
use crate::{math::Vec3, position_law::PositionSample};

fn sample(mode: u32, values: &[f64]) -> Option<PositionSample> {
    let xyz = |a: &[f64]| Vec3::new(a[0], a[1], a[2]);
    match (mode, values.len()) {
        (0, 9) => PositionSample::forward(xyz(values), xyz(&values[3..]), xyz(&values[6..])),
        (1, 9) => {
            let axis = |i: usize| [values[i], values[i + 1], values[i + 2], 0.];
            PositionSample::xyz(axis(0), axis(3), axis(6))
        }
        (2, 16) => PositionSample::along(
            xyz(values),
            xyz(&values[3..]),
            values[6],
            None,
            [xyz(&values[7..]), xyz(&values[10..]), xyz(&values[13..])],
        ),
        (3, 17) => PositionSample::along(
            xyz(values),
            xyz(&values[3..]),
            values[6],
            Some(values[7]),
            [xyz(&values[8..]), xyz(&values[11..]), xyz(&values[14..])],
        ),
        _ => None,
    }
}

/// Modes 0–3 read three positions, three scalar jets, position, tangent, speed and the three curve positions around
/// the time (the compiled ChFunctionPositionLine), or position, tangent, speed, parameter acceleration and the three
/// curve positions around the parameter. Return three XYZ vectors.
#[no_mangle]
pub extern "C" fn position_law_sample(mode: u32) -> usize {
    DATA.with_borrow_mut(|values| {
        let Some(result) = sample(mode, values) else {
            return 0;
        };
        values.clear();
        for v in [result.position, result.velocity, result.acceleration] {
            values.extend([v.x, v.y, v.z]);
        }
        values.len()
    })
}
