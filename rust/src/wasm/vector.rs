use super::geometry::DATA;
use crate::math::Vec3;

/// Use the same operation numbers as planar_vector for common operations.
#[no_mangle]
pub extern "C" fn vector3_op(
    op: u32,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
    s: f64,
) -> usize {
    let a = Vec3::new(x, y, z);
    let b = Vec3::new(u, v, w);
    if !a.is_finite() || !b.is_finite() || !s.is_finite() {
        return 0;
    }
    DATA.with_borrow_mut(|out| {
        out.clear();
        let result = match op {
            0 => a + b,
            1 => a - b,
            2 => a.component_mul(b),
            3 => a.component_div(b),
            4 => a * s,
            5 => a / s,
            6 => -a,
            7 => a.abs(),
            8 => a.with_length(s),
            10 => a.chrono_orthogonal(),
            11 => {
                let mut unit = a;
                out.push(f64::from(unit.normalize()));
                unit
            }
            12 => {
                out.extend([
                    a.norm(),
                    a.norm_squared(),
                    a.norm_inf(),
                    a.chrono_max_component() as f64,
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
            15 => a.min(b),
            16 => a.max(b),
            17 => a.cross(b),
            18 => Vec3::from_polar(x, y),
            19 if (a.norm() - 1.).abs() <= 1e-10 => {
                Vec3::new(a.angle_yz(), a.polar_angle(), a.angle_rx())
            }
            _ => return 0,
        };
        if !result.is_finite() {
            return 0;
        }
        out.extend([result.x, result.y, result.z]);
        out.len()
    })
}
