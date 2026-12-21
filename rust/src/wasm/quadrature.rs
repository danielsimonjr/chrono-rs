//! Return integration points for callbacks owned by the Wasm host.
use super::geometry::DATA;
use crate::quadrature::{tetrahedron_rule, triangle_rule, GaussLegendre};

/// Each row is one to three coordinates followed by the integration weight.
/// A zero length indicates an unsupported domain or order.
#[no_mangle]
pub extern "C" fn quadrature_rule(kind: u32, order: usize) -> usize {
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
                for &[u, v, w] in points {
                    data.extend([u, v, w * 0.5]);
                }
            }
            3 => {
                let Some(points) = tetrahedron_rule(order) else {
                    return 0;
                };
                for &[u, v, w, t] in points {
                    data.extend([u, v, w, t / 6.]);
                }
            }
            _ => return 0,
        }
        data.len()
    })
}
