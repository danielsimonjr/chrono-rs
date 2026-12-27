//! DATA input is the reference model followed by one trial state. All
//! dimensions are bounded before calculating any matrix entry counts.
use super::geometry::DATA;
mod body;
mod contact;
mod reduction;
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

/// Largest node table and face count of [ffrf_surface], and largest operator of [ffrf_scale_operator]: 2^18 of each
/// keeps the instance below 96 MiB (rust/tests/fea_ffrf_surface.mjs measures the memory at the limits).
pub(crate) const MAX_SURFACE_ITEMS: usize = 1 << 18;

/// `ffrf_surface::SurfaceBuilder` (ChFfrfSurface.h). DATA holds `n` positions (xyz), then `count` faces: for
/// `kind` 0 (`AddSolidFace`) eight numbers each (four nodes, the node count, the element center xyz), for `kind` 1
/// (`AddTetrahedron`) four nodes each. Returns the triangle count T and the 3T node indices of `Build` (1 + 3T
/// values), or 0 with DATA unchanged for a rejected input.
#[no_mangle]
pub extern "C" fn ffrf_surface(n: usize, kind: usize, count: usize) -> usize {
    use super::geometry::{index, Input};
    use crate::ffrf::surface::SurfaceBuilder;
    let input = Input::take();
    let width = match kind {
        0 => 8,
        1 => 4,
        _ => return 0,
    };
    if n > MAX_SURFACE_ITEMS || count > MAX_SURFACE_ITEMS || input.len() != 3 * n + width * count {
        return 0;
    }
    let (points, faces) = input.split_at(3 * n);
    let positions: Vec<[f64; 3]> = points.as_chunks::<3>().0.to_vec();
    let node = |x: f64| index(x).map(|i| i as u32);
    let mut builder = SurfaceBuilder::default();
    for face in faces.chunks_exact(width) {
        let Some(nodes) = face[..4]
            .iter()
            .map(|&x| node(x))
            .collect::<Option<Vec<_>>>()
            .and_then(|v| <[u32; 4]>::try_from(v).ok())
        else {
            return 0;
        };
        let added = if kind == 0 {
            let Some(num) = index(face[4]) else { return 0 };
            builder.add_solid_face(nodes, num, Vec3::new(face[5], face[6], face[7]))
        } else {
            builder.add_tetrahedron(nodes, &positions)
        };
        if !added {
            return 0;
        }
    }
    let Some(triangles) = builder.build(&positions) else {
        return 0;
    };
    let mut out = vec![triangles.len() as f64];
    out.extend(triangles.iter().flatten().map(|&i| f64::from(i)));
    input.publish_within(out, 1 + 6 * MAX_SURFACE_ITEMS)
}

/// `ffrf_tolerances::MeasuredLimit` (ChFfrfTolerances.h): the text in the byte buffer of `surface_bytes`; returns
/// its length in bytes, or 0 for non-finite input.
#[no_mangle]
pub extern "C" fn ffrf_measured_limit(measured: f64, limit: f64) -> usize {
    if !measured.is_finite() || !limit.is_finite() {
        return 0;
    }
    let text = crate::ffrf::measured_limit(measured, limit).into_bytes();
    let size = text.len();
    super::geometry::INPUT.with_borrow_mut(|out| *out = text);
    size
}

/// `ffrf_tolerances::ScaleOperator` (ChFfrfTolerances.h). DATA holds `nnz` entries (row, column, value), then
/// `size` inverse scales. Returns the `nnz` scaled values in entry order, or 0 with DATA unchanged.
#[no_mangle]
pub extern "C" fn ffrf_scale_operator(size: usize, nnz: usize) -> usize {
    use super::geometry::{index, Input};
    let input = Input::take();
    if size == 0
        || nnz == 0
        || size > MAX_SURFACE_ITEMS
        || nnz > MAX_SURFACE_ITEMS
        || input.len() != 3 * nnz + size
    {
        return 0;
    }
    let (raw, scale) = input.split_at(3 * nnz);
    let Some(mut entries) = raw
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[r, c, v]| Some((index(r)?, index(c)?, v)))
        .collect::<Option<Vec<_>>>()
    else {
        return 0;
    };
    if !crate::ffrf::scale_operator(&mut entries, scale) {
        return 0;
    }
    let out = entries.iter().map(|e| e.2).collect();
    input.publish_within(out, MAX_SURFACE_ITEMS)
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
