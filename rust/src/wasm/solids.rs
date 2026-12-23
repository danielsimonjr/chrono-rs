//! ChBox, ChSphere, ChCylinder and ChCapsule properties, and ChAABB, ChIntAABB
//! and ChOverlapTestAABB queries.
use super::any_geometry::output;
use super::geometry::{DATA, INPUT};
use crate::{
    geometry::{Aabb, Capsule, Cuboid, Cylinder, IntAabb, Sphere},
    math::{Frame, Quat, Vec3},
};

fn write(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

// Write the results, or nothing when one of them overflowed.
fn write_finite(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        if !data.iter().all(|x| x.is_finite()) {
            data.clear();
        }
        data.len()
    })
}

/// Kind 0 box (three lengths), 1 sphere (radius), 2 cylinder and 3 capsule
/// (radius and height). Writes the volume, gyration diagonal, bounds,
/// bounding sphere radius and, for a box, Evaluate(u, v, w). Returns 0 when
/// a size is invalid or a result overflows.
#[no_mangle]
pub extern "C" fn solid_properties(
    kind: u32,
    a: f64,
    b: f64,
    c: f64,
    u: f64,
    v: f64,
    w: f64,
    quirks: bool,
) -> usize {
    let origin = Frame::IDENTITY;
    let (volume, gyration, bounds, radius, point) = match kind {
        0 => {
            let Some(s) = Cuboid::new(Vec3::new(a, b, c)) else {
                return 0;
            };
            let Some(p) = s.evaluate(Vec3::new(u, v, w), quirks) else {
                return 0;
            };
            (s.volume(), s.gyration(), s.bounds(), s.bounding_radius(), p)
        }
        1 => {
            let Some(s) = Sphere::new(a) else { return 0 };
            (
                s.volume(),
                s.gyration(),
                s.bounds(),
                s.bounding_radius(),
                Vec3::ZERO,
            )
        }
        2 => {
            let Some(s) = Cylinder::new(a, b) else {
                return 0;
            };
            (
                s.volume(),
                s.gyration(),
                s.bounds(origin),
                s.bounding_radius(),
                Vec3::ZERO,
            )
        }
        3 => {
            let Some(s) = Capsule::new(a, b) else {
                return 0;
            };
            (
                s.volume(),
                s.gyration(),
                s.bounds(origin),
                s.bounding_radius(),
                Vec3::ZERO,
            )
        }
        _ => return 0,
    };
    let [g, lo, hi] = [gyration, bounds.min, bounds.max];
    write_finite([
        volume, g.x, g.y, g.z, lo.x, lo.y, lo.z, hi.x, hi.y, hi.z, radius, point.x, point.y,
        point.z,
    ])
}

fn aabb(v: &[f64]) -> Aabb {
    Aabb {
        min: Vec3::new(v[0], v[1], v[2]),
        max: Vec3::new(v[3], v[4], v[5]),
    }
}

fn int_box(v: &[f64]) -> Option<IntAabb> {
    let int = |x: f64| (x.fract() == 0. && x.abs() <= f64::from(i32::MAX)).then_some(x as i32);
    Some(IntAabb {
        min: [int(v[0])?, int(v[1])?, int(v[2])?],
        max: [int(v[3])?, int(v[4])?, int(v[5])?],
    })
}

fn box_out(b: Aabb) -> usize {
    write_finite([
        b.min.x,
        b.min.y,
        b.min.z,
        b.max.x,
        b.max.y,
        b.max.z,
        f64::from(b.is_inverted_all_axes()),
    ])
}

/// Write the archive of the box in mesh_values (min then max) to the byte
/// buffer, as a ChIntAABB with `integer`. Returns its length, or 0 for
/// invalid corners.
#[no_mangle]
pub extern "C" fn aabb_archive(integer: bool) -> usize {
    output(DATA.with_borrow(|d| {
        if d.len() != 6 {
            None
        } else if integer {
            int_box(d)?.to_archive()
        } else {
            aabb(d).to_archive()
        }
    }))
}

/// Read a box archive from the byte input and write the box as `aabb_query`
/// does, or return 0 for invalid text.
#[no_mangle]
pub extern "C" fn aabb_from_archive(integer: bool) -> usize {
    INPUT.with_borrow(|bytes| {
        let Ok(text) = std::str::from_utf8(bytes) else {
            return 0;
        };
        if integer {
            IntAabb::from_archive(text).map_or(0, int_out)
        } else {
            Aabb::from_archive(text).map_or(0, box_out)
        }
    })
}

fn int_out(b: IntAabb) -> usize {
    write(
        b.min
            .iter()
            .chain(&b.max)
            .map(|&x| f64::from(x))
            .chain([f64::from(b.is_inverted())]),
    )
}

/// Read the operands from mesh_values. Boxes are min then max.
/// 0 transform (box, position, wxyz quaternion), 1 IsInto (box, point),
/// 2 IsOverlap (box, box, compiled flag), 3 union (box, box), 4 include (box, point),
/// 5 Inflate (box, vector), 6 center and size (box), 7 ChAABB(ChIntAABB,
/// spacing), 8 integer union, 9 integer include, 10 InflateBoundingBox (box,
/// geometry box, compiled flag), 11 integer size. Box results end with the
/// IsInverted flag; tests write one flag. Returns 0 for a wrong operand count
/// or a box corner that overflows.
#[no_mangle]
pub extern "C" fn aabb_query(op: u32) -> usize {
    // At most 13 operands: copy only a short list.
    let Some(data) = DATA.with_borrow(|d| (d.len() <= 13).then(|| d.clone())) else {
        return 0;
    };
    if !data.iter().all(|x| x.is_finite()) {
        return 0;
    }
    match (op, data.as_slice()) {
        (0, &[_, _, _, _, _, _, x, y, z, qw, qx, qy, qz]) => {
            let q = Quat::new(qw, qx, qy, qz);
            if !q.norm().is_normal() {
                return 0;
            }
            box_out(aabb(&data).transform_as_compiled(Frame::new(Vec3::new(x, y, z), q)))
        }
        (1, &[_, _, _, _, _, _, x, y, z]) => {
            write([f64::from(aabb(&data).contains(Vec3::new(x, y, z)))])
        }
        (2, d) if d.len() == 13 && (d[12] == 0. || d[12] == 1.) => {
            let (a, b) = (aabb(d), aabb(&d[6..]));
            write([f64::from(if d[12] == 1. {
                a.overlaps_as_compiled(b)
            } else {
                a.overlaps(b)
            })])
        }
        (11, d) if d.len() == 6 => match int_box(d).and_then(IntAabb::size) {
            Some(size) => write(size.map(f64::from)),
            None => 0,
        },
        (3, d) if d.len() == 12 => box_out(aabb(d).union(aabb(&d[6..]))),
        (4, &[_, _, _, _, _, _, x, y, z]) => {
            let mut b = aabb(&data);
            b.include(Vec3::new(x, y, z));
            box_out(b)
        }
        (5, &[_, _, _, _, _, _, x, y, z]) => box_out(aabb(&data).inflate(Vec3::new(x, y, z))),
        (6, d) if d.len() == 6 => {
            let b = aabb(d);
            let (c, s) = (b.center(), b.size());
            write([
                c.x,
                c.y,
                c.z,
                s.x,
                s.y,
                s.z,
                f64::from(b.is_inverted_all_axes()),
            ])
        }
        (7, &[_, _, _, _, _, _, spacing]) => match int_box(&data).and_then(|b| b.scaled(spacing)) {
            Some(b) => box_out(b),
            None => 0,
        },
        (8, d) if d.len() == 12 => match (int_box(d), int_box(&d[6..])) {
            (Some(a), Some(b)) => int_out(a.union(b)),
            _ => 0,
        },
        (10, d) if d.len() == 13 && (d[12] == 0. || d[12] == 1.) => {
            box_out(aabb(d).inflate_by(aabb(&d[6..]), d[12] == 1.))
        }
        (9, &[_, _, _, _, _, _, x, y, z]) => match (int_box(&data), int_box(&[x, y, z, x, y, z])) {
            (Some(mut a), Some(p)) => {
                a.include(p.min);
                int_out(a)
            }
            _ => 0,
        },
        _ => 0,
    }
}
