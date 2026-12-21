//! Return integration points for callbacks owned by the Wasm host.
use super::geometry::DATA;
use crate::quadrature::{tetrahedron_rule, triangle_rule, GaussLegendre};

/// Each row is one to three coordinates followed by the table weight.
/// The simplex weights sum to one. A zero length indicates an unsupported
/// domain or order.
#[no_mangle]
pub extern "C" fn quadrature_table(kind: u32, order: usize) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        match kind {
            1 => {
                let Some(rule) = GaussLegendre::new(order) else {
                    return 0;
                };
                data.extend_from_slice(rule.points().as_flattened());
            }
            2 => {
                let Some(points) = triangle_rule(order) else {
                    return 0;
                };
                data.extend_from_slice(points.as_flattened());
            }
            3 => {
                let Some(points) = tetrahedron_rule(order) else {
                    return 0;
                };
                data.extend_from_slice(points.as_flattened());
            }
            _ => return 0,
        }
        data.len()
    })
}

/// As for `quadrature_table`, with simplex weights scaled by the unit area
/// or volume for direct integration.
#[no_mangle]
pub extern "C" fn quadrature_rule(kind: u32, order: usize) -> usize {
    let size = quadrature_table(kind, order);
    if size > 0 && kind != 1 {
        let dim = kind as usize;
        DATA.with_borrow_mut(|data| {
            for weight in data.iter_mut().skip(dim).step_by(dim + 1) {
                *weight /= if dim == 2 { 2. } else { 6. };
            }
        });
    }
    size
}
