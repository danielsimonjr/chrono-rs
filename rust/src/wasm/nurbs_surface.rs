//! One editable U-major NURBS patch per Wasm instance.
use super::geometry::DATA;
use crate::{math::Vec3, nurbs_surface::NurbsSurface};
use std::cell::RefCell;

thread_local! {
    static PATCH: RefCell<Option<NurbsSurface>> = const { RefCell::new(None) };
}

// Flat XYZ triples followed by the optional U knots, V knots, then weights.
fn decode(
    data: &[f64],
    degrees: [usize; 2],
    size: [usize; 2],
    flags: [bool; 3],
) -> Option<NurbsSurface> {
    let count = size[0].checked_mul(size[1])?;
    if count > 1_000_000
        || degrees
            .iter()
            .zip(size)
            .any(|(&d, n)| !(1..=128).contains(&d) || n <= d)
    {
        return None;
    }
    let (xyz, mut rest) = data.split_at_checked(3 * count)?;
    let mut knots = [None, None];
    for i in 0..2 {
        if flags[i] {
            let (k, tail) = rest.split_at_checked(size[i] + degrees[i] + 1)?;
            knots[i] = Some(k.to_vec());
            rest = tail;
        }
    }
    if rest.len() != if flags[2] { count } else { 0 } {
        return None;
    }
    let points = xyz
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| Vec3::new(x, y, z))
        .collect();
    NurbsSurface::new(
        degrees,
        size,
        points,
        knots,
        flags[2].then(|| rest.to_vec()),
    )
}

#[no_mangle]
pub extern "C" fn nurbs_surface_new(
    du: usize,
    dv: usize,
    nu: usize,
    nv: usize,
    ku: bool,
    kv: bool,
    w: bool,
) -> bool {
    let Some(patch) = DATA.with_borrow(|data| decode(data, [du, dv], [nu, nv], [ku, kv, w])) else {
        return false;
    };
    PATCH.set(Some(patch));
    true
}

#[no_mangle]
pub extern "C" fn nurbs_surface_query(u: f64, v: f64, kind: u32) -> usize {
    PATCH
        .with_borrow(|patch| {
            let patch = patch.as_ref()?;
            let mut values = [Vec3::ZERO; 5];
            match kind {
                0 => values[0] = patch.evaluate(u, v)?,
                1 => values[0] = patch.normal(u, v)?,
                2 => {
                    let d = patch.derivatives(u, v)?;
                    values = [d.du, d.dv, d.duu, d.duv, d.dvv];
                }
                _ => return None,
            }
            DATA.with_borrow_mut(|data| {
                data.clear();
                for p in &values[..if kind == 2 { 5 } else { 1 }] {
                    data.extend([p.x, p.y, p.z]);
                }
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

// Write a detached child using the same ordering accepted by decode,
// prefixed with both degrees and control grid dimensions.
fn export_surface(edit: impl FnOnce(&NurbsSurface) -> Option<NurbsSurface>) -> usize {
    use crate::nurbs_surface::Axis;
    PATCH.with_borrow(|patch| {
        let Some(s) = patch.as_ref().and_then(edit) else {
            return 0;
        };
        let u = s.basis(Axis::U);
        let v = s.basis(Axis::V);
        let [nu, nv] = s.size();
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([u.degree() as f64, v.degree() as f64, nu as f64, nv as f64]);
            data.extend(s.points().iter().flat_map(|p| [p.x, p.y, p.z]));
            data.extend_from_slice(u.knots());
            data.extend_from_slice(v.knots());
            data.extend_from_slice(s.weights());
            data.len()
        })
    })
}

fn axis(id: u32) -> Option<crate::nurbs_surface::Axis> {
    use crate::nurbs_surface::Axis;
    match id {
        0 => Some(Axis::U),
        1 => Some(Axis::V),
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn nurbs_surface_elevate_degree(id: u32) -> usize {
    export_surface(|s| s.elevate_degree(axis(id)?))
}

#[no_mangle]
pub extern "C" fn nurbs_surface_remove_knot(id: u32, knot: f64) -> usize {
    export_surface(|s| s.remove_knot(axis(id)?, knot))
}

// Repeated ring length, u0, v0, ... . No data means the untrimmed domain.
#[no_mangle]
pub extern "C" fn nurbs_surface_mesh(levels: usize, reverse: bool) -> usize {
    let patch = DATA.with_borrow(|data| {
        let mut rest = data.as_slice();
        let mut rings = vec![];
        let mut remaining = 4096usize;
        while let Some((&count, tail)) = rest.split_first() {
            let n = count as usize;
            if n < 3 || count != n as f64 {
                return None;
            }
            remaining = remaining.checked_sub(n)?;
            let (points, next) = tail.split_at_checked(2 * n)?;
            rings.push(points.as_chunks::<2>().0.to_vec());
            rest = next;
        }
        PATCH.with_borrow(|p| p.as_ref()?.tessellate(&rings, levels, reverse))
    });
    let Some(patch) = patch else { return 0 };
    super::geometry::surface_data_with_normals(&patch.mesh, &patch.normals);
    DATA.with_borrow_mut(|data| {
        data.extend(patch.uv.into_iter().flatten());
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn nurbs_surface_control(
    i: usize,
    j: usize,
    x: f64,
    y: f64,
    z: f64,
    replace_weight: bool,
    weight: f64,
) -> bool {
    PATCH.with_borrow_mut(|patch| {
        patch.as_mut().is_some_and(|p| {
            p.set_control(i, j, Vec3::new(x, y, z), replace_weight.then_some(weight))
        })
    })
}

#[no_mangle]
pub extern "C" fn nurbs_surface_irrlicht(
    u: usize,
    v: usize,
    wire: bool,
    r: f32,
    g: f32,
    b: f32,
) -> usize {
    let color = crate::color::Color::new(r, g, b);
    let Some(view) =
        PATCH.with_borrow(|patch| patch.as_ref()?.irrlicht_surface([u, v], wire, color))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([view.positions.len() as f64, f64::from(view.argb)]);
        data.extend(view.bounds.into_iter().flatten().map(f64::from));
        data.extend(view.positions.into_iter().flatten().map(f64::from));
        data.extend(view.normals.into_iter().flatten().map(f64::from));
        data.extend(view.indices.into_iter().map(f64::from));
        data.len()
    })
}
