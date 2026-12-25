use super::geometry::DATA;
use crate::{
    gauss_rule::{points, Domain, GaussPoint},
    math::Vec3,
};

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

/// `SetIntOnLine`: the empty C++ rule. Output [0], the point count, for a
/// count of 0 to 64.
#[no_mangle]
pub extern "C" fn fea_gauss_line(count: usize) -> usize {
    let Some(rule) = (count <= 64).then(|| points(Domain::Line, count)).flatten() else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(rule.len() as f64);
        data.len()
    })
}

/// One `ChGaussPoint`. Output [number, local x y z, GetCoordinates x y z,
/// weight, MatrB rows, columns, MatrB values, Strain 6, Stress 6] (23
/// values); `absolute` 1 applies SetCoordinates(a) first.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn fea_gauss_point(
    number: u32,
    x: f64,
    y: f64,
    z: f64,
    weight: f64,
    absolute: u32,
    ax: f64,
    ay: f64,
    az: f64,
) -> usize {
    let Some(mut point) = GaussPoint::new(number as usize, Vec3::new(x, y, z), weight) else {
        return 0;
    };
    let stored = match absolute {
        0 => Some(()),
        1 => point.set_absolute_coordinates(Vec3::new(ax, ay, az)),
        _ => None,
    };
    if stored.is_none() {
        return 0;
    }
    let (l, a, b) = (
        point.local_coordinates(),
        point.absolute_coordinates(),
        &point.matrix_b,
    );
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            point.number() as f64,
            l.x,
            l.y,
            l.z,
            a.x,
            a.y,
            a.z,
            point.weight(),
        ]);
        data.extend([b.rows() as f64, b.columns() as f64]);
        data.extend(b.values());
        data.extend(point.strain);
        data.extend(point.stress);
        data.len()
    })
}
