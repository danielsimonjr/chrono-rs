//! Generate a particle cloud without replacing the active bond network.
use super::{xyz, DATA};
use crate::{
    math::{Frame, Quat},
    peridynamics::{Fill, Shape},
};

/// Input: frame XYZ WXYZ followed by box lengths, sphere radius, volume
/// and local XYZ points, or cylinder radius and height. Output: horizon,
/// contact radius, then XYZ, volume and a boundary flag per generated node.
#[no_mangle]
pub extern "C" fn peri_fill(
    kind: u32,
    spacing: f64,
    horizon_factor: f64,
    collision_factor: f64,
    randomness: f64,
    seed: u32,
) -> i32 {
    DATA.with_borrow_mut(|data| {
        if data.len() < 8 || (kind != 0 && randomness != 0.) {
            return -1;
        }
        // Preserve the supplied quaternion for validation by Fill::generate.
        let frame = Frame {
            position: xyz(data),
            rotation: Quat::new(data[3], data[4], data[5], data[6]),
        };
        let fill = Fill {
            spacing,
            frame,
            horizon_factor,
            collision_factor,
        };
        let mut points = Vec::new();
        let shape = match kind {
            0 if data.len() == 10 => Shape::Box {
                lengths: xyz(&data[7..]),
                randomness,
                seed,
            },
            1 if data.len() == 8 => Shape::Sphere { radius: data[7] },
            2 => {
                let coords = &data[8..];
                if coords.is_empty()
                    || coords.len() > 3 * 100_000
                    || !coords.len().is_multiple_of(3)
                    || points.try_reserve_exact(coords.len() / 3).is_err()
                {
                    return -1;
                }
                points.extend(coords.as_chunks::<3>().0.iter().map(|row| xyz(row)));
                Shape::Points {
                    points: &points,
                    volume: data[7],
                }
            }
            3 if data.len() == 9 => Shape::Cylinder {
                radius: data[7],
                height: data[8],
            },
            _ => return -1,
        };
        let Ok(cloud) = fill.generate(shape) else {
            return -1;
        };
        let size = 2 + 5 * cloud.nodes.len();
        if data
            .try_reserve_exact(size.saturating_sub(data.len()))
            .is_err()
        {
            return -1;
        }
        data.clear();
        data.extend([cloud.horizon, cloud.collision_radius]);
        for node in cloud.nodes {
            let p = node.position;
            data.extend([p.x, p.y, p.z, node.volume, u8::from(node.boundary) as f64]);
        }
        data.len() as i32
    })
}
