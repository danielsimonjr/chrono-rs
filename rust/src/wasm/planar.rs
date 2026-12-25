//! Planar arithmetic and hull traversal on the shared geometry buffer.
use super::geometry::DATA;
use crate::math::{PlanarHull, Vec2};

#[no_mangle]
pub extern "C" fn planar_vector(op: u32, x: f64, y: f64, u: f64, v: f64, s: f64) -> usize {
    let a = Vec2::new(x, y);
    let b = Vec2::new(u, v);
    if !a.is_finite() || !b.is_finite() || !s.is_finite() {
        return 0;
    }
    DATA.with_borrow_mut(|out| {
        out.clear();
        let value = match op {
            0 => a + b,
            1 => a - b,
            2 => a * b,
            3 => a / b,
            4 => a * s,
            5 => a / s,
            6 => -a,
            7 => a.abs(),
            8 => a.with_length(s),
            9 => a.rotated(s),
            10 => a.orthogonal(),
            11 => {
                let mut unit = a;
                let valid = unit.normalize();
                out.push(f64::from(valid));
                unit
            }
            12 => {
                out.extend([
                    a.norm(),
                    a.norm_squared(),
                    a.norm_inf(),
                    a.max_component() as f64,
                ]);
                return if out.iter().all(|x| x.is_finite()) {
                    out.len()
                } else {
                    0
                };
            }
            13 if s >= 0. => {
                out.extend(
                    [
                        a == b,
                        a.equals_within(b, s),
                        a.all_lt(b),
                        a.all_le(b),
                        b.all_lt(a),
                        b.all_le(a),
                    ]
                    .map(f64::from),
                );
                return out.len();
            }
            14 if a.dot(b).is_finite() => {
                out.push(a.dot(b));
                return 1;
            }
            _ => return 0,
        };
        if !value.is_finite() {
            return 0;
        }
        out.extend([value.x, value.y]);
        out.len()
    })
}

/// ChConvexHull2D with the JARVIS method; `compiled_quirks` as in [PlanarHull::jarvis].
#[no_mangle]
pub extern "C" fn planar_hull(compiled_quirks: bool) -> usize {
    hull_of(|points| PlanarHull::jarvis(points, compiled_quirks))
}

/// ChConvexHull2D with the GRAHAM method; `compiled_quirks` as in [PlanarHull::graham].
#[no_mangle]
pub extern "C" fn planar_hull_graham(compiled_quirks: bool) -> usize {
    hull_of(|points| PlanarHull::graham(points, compiled_quirks))
}

fn hull_of(method: impl FnOnce(&[Vec2]) -> Option<PlanarHull>) -> usize {
    DATA.with_borrow_mut(|data| {
        if !data.len().is_multiple_of(2) || data.len() > 2 * 65536 {
            return 0;
        }
        let points: Vec<_> = data
            .as_chunks::<2>()
            .0
            .iter()
            .map(|a| Vec2::new(a[0], a[1]))
            .collect();
        let Some(hull) = method(&points) else {
            return 0;
        };
        data.clear();
        data.extend([hull.perimeter, hull.area]);
        for v in hull.points {
            data.extend([v.x, v.y]);
        }
        data.len()
    })
}
