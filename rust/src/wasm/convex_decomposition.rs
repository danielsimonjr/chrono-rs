//! `ChConvexDecompositionVHACD`: one decomposition kept between calls.
use super::any_geometry::output;
use super::geometry::DATA;
use crate::collision::{ConvexDecomposition, DecompositionParameters};
use crate::math::Vec3;
use crate::surface::Triangle;
use std::cell::RefCell;

/// Triangles, grid cells and parts before merging that keep one computation
/// within the memory of a Wasm call.
const MAX_TRIANGLES: usize = 1 << 17;
const MAX_CELLS: usize = 110;
const MAX_PARTS: usize = 1024;
/// Merge pairs that compiled quirks may carry into a call: one call adds at
/// most about 2^20 more.
const MAX_STALE_PAIRS: usize = 1 << 18;

thread_local! {
    static VALUE: RefCell<ConvexDecomposition> = RefCell::default();
}

/// `Reset`.
#[no_mangle]
pub extern "C" fn convex_decomposition_reset() {
    VALUE.with_borrow_mut(ConvexDecomposition::reset);
}

/// `set_compiled_quirks`: keep the unused merge pairs between calls, as C++
/// does. Off drops them.
#[no_mangle]
pub extern "C" fn convex_decomposition_set_compiled_quirks(on: bool) {
    VALUE.with_borrow_mut(|value| value.set_compiled_quirks(on));
}

/// Add the triangles in mesh_values, nine corner coordinates each. False,
/// with nothing added, for an incomplete triangle, a non-finite value or more
/// than 2^17 triangles in all.
#[no_mangle]
pub extern "C" fn convex_decomposition_add() -> bool {
    DATA.with_borrow(|data| {
        VALUE.with_borrow_mut(|value| {
            let ok = data.len().is_multiple_of(9)
                && value.triangle_count() + data.len() / 9 <= MAX_TRIANGLES
                && data.iter().all(|x| x.is_finite());
            if ok {
                for t in data.as_chunks::<9>().0 {
                    let corner = |i: usize| Vec3::new(t[i], t[i + 1], t[i + 2]);
                    value.add_triangle(Triangle([corner(0), corner(3), corner(6)]));
                }
            }
            ok
        })
    })
}

/// `SetParameters`. False, unchanged, for a value out of its range or a
/// resolution above about 450000, which needs more than 110 cells.
#[no_mangle]
pub extern "C" fn convex_decomposition_set_parameters(
    max_hulls: u32,
    max_hull_vertices: u32,
    resolution: u32,
    volume_error_percent: f64,
    max_recursion_depth: u32,
    shrink_wrap: bool,
) -> bool {
    let parameters = DecompositionParameters {
        max_hulls,
        max_hull_vertices,
        resolution,
        volume_error_percent,
        max_recursion_depth,
        shrink_wrap,
    };
    parameters.cells() <= MAX_CELLS
        && VALUE.with_borrow_mut(|value| value.set_parameters(parameters))
}

/// `ComputeConvexDecomposition`: the number of hulls, or -1, with the
/// previous hulls kept, without triangles, if the splitting makes more than
/// 1024 parts or, with compiled quirks, if more than 2^18 pairs are kept.
#[no_mangle]
pub extern "C" fn convex_decomposition_compute() -> i32 {
    VALUE.with_borrow_mut(|value| {
        if value.triangle_count() == 0 || value.stale_pair_count() > MAX_STALE_PAIRS {
            return -1;
        }
        value.compute_within(MAX_PARTS).map_or(-1, |n| n as i32)
    })
}

/// `GetHullCount`.
#[no_mangle]
pub extern "C" fn convex_decomposition_count() -> usize {
    VALUE.with_borrow(|value| value.hulls().len())
}

/// `GetConvexHullResult`: vertex count, then the vertices xyz and the vertex
/// indices of the triangles. Returns the number of values, 0 past the end.
#[no_mangle]
pub extern "C" fn convex_decomposition_hull(index: usize) -> usize {
    VALUE.with_borrow(|value| {
        let Some(hull) = value.hulls().get(index) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.push(hull.points.len() as f64);
            out.extend(hull.points.iter().flat_map(|p| [p.x, p.y, p.z]));
            out.extend(hull.triangles.iter().flatten().map(|&i| f64::from(i)));
            out.len()
        })
    })
}

/// Write the hulls as Wavefront text, or as chulls text with `chulls`, to the
/// byte buffer. Returns the length.
#[no_mangle]
pub extern "C" fn convex_decomposition_text(chulls: bool) -> usize {
    output(VALUE.with_borrow(|value| {
        Some(if chulls {
            value.to_chulls()
        } else {
            value.to_obj()
        })
    }))
}
