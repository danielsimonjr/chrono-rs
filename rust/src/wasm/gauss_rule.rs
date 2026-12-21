use super::geometry::DATA;
use crate::gauss_rule::{points, Domain};

/// Output records [one-based number, x, y, z, weight] in FEA element order.
#[no_mangle]
pub extern "C" fn fea_gauss_points(domain: u32, count: usize) -> usize {
    let domain = match domain {
        0 => Domain::Triangle,
        1 => Domain::Square,
        2 => Domain::Cube,
        _ => return 0,
    };
    let Some(rule) = points(domain, count) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        for point in rule {
            let p = point.coordinates;
            data.extend([point.number as f64, p.x, p.y, p.z, point.weight]);
        }
        data.len()
    })
}
