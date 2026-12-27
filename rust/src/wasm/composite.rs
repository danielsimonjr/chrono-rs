//! Full local inertia tensors, independent of the live rigid system.
use super::geometry::DATA;
use crate::{
    composite::{
        from_components, inertia_from_cluster as cluster, inertia_shift_matrix, rotate_inertia,
        translate_inertia, Component, MassProperties, Tensor, MAX_CLUSTER,
    },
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

fn tensor(v: &[f64]) -> Tensor {
    [[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]]
}

fn write_tensor(data: &mut Vec<f64>, prefix: &[f64], t: &Tensor) -> i32 {
    data.clear();
    data.extend(prefix);
    data.extend(t.iter().flatten());
    data.len() as i32
}

/// Read a row-major tensor J and a matrix R; write `R J Rᵀ` as nine values
/// (ChInertiaUtils::RotateInertia). Invalid input returns -1 and keeps it.
#[no_mangle]
pub extern "C" fn inertia_rotate() -> i32 {
    DATA.with_borrow_mut(|data| {
        let out = (data.len() == 18)
            .then(|| rotate_inertia(&tensor(&data[..9]), &tensor(&data[9..])))
            .flatten();
        out.map_or(-1, |t| write_tensor(data, &[], &t))
    })
}

/// Read a tensor, an offset xyz and a mass; write the translated tensor
/// (ChInertiaUtils::TranslateInertia). Invalid input returns -1.
#[no_mangle]
pub extern "C" fn inertia_translate() -> i32 {
    DATA.with_borrow_mut(|data| {
        let out = (data.len() == 13)
            .then(|| {
                translate_inertia(
                    &tensor(&data[..9]),
                    Vec3::new(data[9], data[10], data[11]),
                    data[12],
                )
            })
            .flatten();
        out.map_or(-1, |t| write_tensor(data, &[], &t))
    })
}

/// Write the mass, the center of mass and the row-major tensor of `ChMassProperties()`: 13 values.
#[no_mangle]
pub extern "C" fn mass_properties_default() -> i32 {
    let p = MassProperties::default();
    DATA.with_borrow_mut(|data| {
        write_tensor(data, &[p.mass, p.com.x, p.com.y, p.com.z], &p.inertia)
    })
}

/// Read xyz; write CompositeInertia::InertiaShiftMatrix. Invalid input
/// returns -1.
#[no_mangle]
pub extern "C" fn inertia_shift() -> i32 {
    DATA.with_borrow_mut(|data| {
        if data.len() != 3 || data.iter().any(|v| !v.is_finite()) {
            return -1;
        }
        let t = inertia_shift_matrix(Vec3::new(data[0], data[1], data[2]));
        write_tensor(data, &[], &t)
    })
}

/// Read per body a position xyz, a row-major rotation matrix, a centroidal
/// tensor in body axes and a mass (22 values); write the total mass, the
/// barycenter and the absolute tensor about it (ChInertiaUtils::
/// InertiaFromCluster). At most `MAX_CLUSTER` bodies; invalid input returns
/// -1 and keeps it.
#[no_mangle]
pub extern "C" fn inertia_from_cluster(count: usize) -> i32 {
    DATA.with_borrow_mut(|data| {
        let out = (|| {
            if !(1..=MAX_CLUSTER).contains(&count) || data.len() != 22 * count {
                return None;
            }
            let bodies = data.as_chunks::<22>().0;
            let mut positions = Vec::new();
            let mut rotations = Vec::new();
            let mut local = Vec::new();
            let mut masses = Vec::new();
            for v in [&mut rotations, &mut local] {
                v.try_reserve_exact(count).ok()?;
            }
            positions.try_reserve_exact(count).ok()?;
            masses.try_reserve_exact(count).ok()?;
            for b in bodies {
                positions.push(Vec3::new(b[0], b[1], b[2]));
                rotations.push(tensor(&b[3..12]));
                local.push(tensor(&b[12..21]));
                masses.push(b[21]);
            }
            cluster(&positions, &rotations, &local, &masses)
        })();
        out.map_or(-1, |p| {
            write_tensor(data, &[p.mass, p.com.x, p.com.y, p.com.z], &p.inertia)
        })
    })
}
