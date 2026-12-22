//! Multicore narrowphase. A shape record has 21 values: the
//! ChCollisionShape::Type number, position, rotation (w x y z), dimensions,
//! sweep radius and three triangle vertices, as in ConvexShapeCustom. PRIMS
//! records hold the edge radius, the separation and two shapes (44 values).
//! MPR records hold the envelope and two shapes, each followed by a point
//! count and the points of a hull (local) or tetrahedron (global, four).
use super::geometry::DATA;
use crate::collision::prims::{
    prims_collision, ConvexBody, ConvexShape, PrimsOptions, MAX_CONTACTS,
};
use crate::math::{Quat, Vec3};

pub(super) const RECORD: usize = 44;
/// Pairs per call: at most 4096 × 266 output values (8.7 MB).
pub(super) const MAX_PAIRS: usize = 4096;

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn body(r: &[f64], extra: Option<Vec<Vec3>>) -> Option<ConvexBody> {
    let d = v(&r[8..11]);
    let t = r[0];
    if t.fract() != 0. || !(0. ..=19.).contains(&t) {
        return None;
    }
    let shape = match t as u8 {
        0 => ConvexShape::Sphere { radius: d.x },
        1 => ConvexShape::Ellipsoid { semi_axes: d },
        7 => ConvexShape::ConvexHull(extra?),
        14 => ConvexShape::Cone {
            radius: d.x,
            half_height: d.z,
        },
        15 => ConvexShape::Tetrahedron(extra?.try_into().ok()?),
        2 => ConvexShape::Box { half: d },
        3 => ConvexShape::RoundedBox {
            half: d,
            sweep: r[11],
        },
        4 => ConvexShape::Cylinder {
            radius: d.x,
            half_length: d.z,
        },
        5 => ConvexShape::RoundedCylinder {
            radius: d.x,
            half_length: d.z,
            sweep: r[11],
        },
        6 => ConvexShape::Capsule {
            radius: d.x,
            half_length: d.y,
        },
        12 => ConvexShape::Triangle([v(&r[12..15]), v(&r[15..18]), v(&r[18..21])]),
        _ => ConvexShape::Other,
    };
    Some(ConvexBody {
        shape,
        position: v(&r[1..4]),
        rotation: Quat::new(r[4], r[5], r[6], r[7]),
    })
}

/// Output per pair: return flag, contact count, then per contact the normal,
/// point on A, point on B, depth and effective radius. Returns the output
/// length, or -1 with DATA unchanged for a partial record, too many pairs
/// or any rejected pair.
#[no_mangle]
pub extern "C" fn collision_prims(quirks: bool) -> i32 {
    DATA.with_borrow_mut(|data| {
        if data.len() % RECORD != 0 || data.len() > MAX_PAIRS * RECORD {
            return -1;
        }
        let mut out = Vec::with_capacity(data.len() / RECORD * 2);
        for r in data.as_chunks::<RECORD>().0 {
            let (Some(a), Some(b)) = (body(&r[2..23], None), body(&r[23..44], None)) else {
                return -1;
            };
            let options = PrimsOptions {
                edge_radius: r[0],
                separation: r[1],
                compiled_quirks: quirks,
            };
            let Some(result) = prims_collision(&a, &b, &options) else {
                return -1;
            };
            debug_assert!(result.contacts.len() <= MAX_CONTACTS);
            out.extend([
                f64::from(u8::from(result.handled)),
                result.contacts.len() as f64,
            ]);
            for c in &result.contacts {
                out.extend(
                    [c.normal, c.point_a, c.point_b]
                        .iter()
                        .flat_map(|p| [p.x, p.y, p.z]),
                );
                out.extend([c.depth, c.effective_radius]);
            }
        }
        *data = out;
        data.len() as i32
    })
}

/// MPR input values per call (8 MiB).
pub(super) const MAX_MPR_VALUES: usize = 1 << 20;

// One MPR shape record at `at`, advanced past it.
fn mpr_body(data: &[f64], at: &mut usize) -> Option<ConvexBody> {
    let head = data.get(*at..*at + 22)?;
    let count = head[21];
    if count.fract() != 0.
        || !(0. ..=crate::collision::prims::MAX_HULL_POINTS as f64).contains(&count)
    {
        return None;
    }
    let count = count as usize;
    let points = data.get(*at + 22..*at + 22 + 3 * count)?;
    *at += 22 + 3 * count;
    let extra = points
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| v(c))
        .collect::<Vec<_>>();
    body(head, (count > 0).then_some(extra))
}

/// Output per pair: flag, then for a contact the normal, point on A, point
/// on B and depth. Returns the output length, or -1 with DATA unchanged for
/// more than 4096 pairs or 2^20 values, a truncated record or a rejected
/// pair. `quirks` puts the capsule axis on local X, as Chrono does.
#[no_mangle]
pub extern "C" fn collision_mpr(quirks: bool) -> i32 {
    use crate::collision::mpr::mpr_collision;
    DATA.with_borrow_mut(|data| {
        if data.len() > MAX_MPR_VALUES {
            return -1;
        }
        let (mut at, mut pairs, mut out) = (0, 0, Vec::new());
        while at < data.len() {
            pairs += 1;
            let envelope = data[at];
            at += 1;
            let (Some(a), Some(b)) = (mpr_body(data, &mut at), mpr_body(data, &mut at)) else {
                return -1;
            };
            let Some(result) =
                mpr_collision(&a, &b, envelope, quirks).filter(|_| pairs <= MAX_PAIRS)
            else {
                return -1;
            };
            out.push(f64::from(u8::from(result.is_some())));
            if let Some(c) = result {
                out.extend(
                    [c.normal, c.point_a, c.point_b]
                        .iter()
                        .flat_map(|p| [p.x, p.y, p.z]),
                );
                out.push(c.depth);
            }
        }
        *data = out;
        data.len() as i32
    })
}
