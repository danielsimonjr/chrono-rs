//! Full local inertia tensors, independent of the live rigid system.
use super::geometry::DATA;
use crate::{
    composite::{from_components, Component},
    math::{Frame, Quat, Vec3},
};

fn combine(input: &mut Vec<f64>, count: usize) -> Option<i32> {
    if !(1..=100_000).contains(&count) || input.len() != 15 * count {
        return None;
    }
    let mut parts = Vec::new();
    parts.try_reserve_exact(count).ok()?;
    for &[mass, x, y, z, qw, qx, qy, qz, xx, yy, zz, xy, xz, yz, hole] in input.as_chunks::<15>().0
    {
        if hole != 0. && hole != 1. {
            return None;
        }
        parts.push(Component {
            frame: Frame {
                position: Vec3::new(x, y, z),
                rotation: Quat::new(qw, qx, qy, qz),
            },
            mass,
            inertia: [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]],
            is_void: hole == 1.,
        });
    }
    let properties = from_components(&parts)?;
    let reference = properties.inertia_about(Vec3::ZERO)?;
    let (moments, axes) = properties.principal()?;
    if moments.x <= 0. {
        return None;
    }
    let [x, y, z] = [0, 1, 2].map(|j| Vec3::new(axes[0][j], axes[1][j], axes[2][j]));
    let q = Quat::from_axes(x, y, z);
    let c = properties.com;
    input.clear();
    input.extend([properties.mass, c.x, c.y, c.z]);
    input.extend(properties.inertia.into_iter().flatten());
    input.extend([moments.x, moments.y, moments.z]);
    input.extend(axes.into_iter().flatten());
    input.extend([q.w, q.x, q.y, q.z]);
    input.extend(reference.into_iter().flatten());
    Some(input.len() as i32)
}

/// Read mass, xyz, wxyz, xx yy zz, xy xz yz and a void flag per component.
/// Return the 25 mass_properties values, principal frame wxyz and the tensor
/// about the reference origin. Invalid input returns -1 without replacing it.
#[no_mangle]
pub extern "C" fn composite_inertia(count: usize) -> i32 {
    DATA.with_borrow_mut(|data| combine(data, count).unwrap_or(-1))
}
