//! Multicore broadphase and narrowphase. A shape record has 21 values: the
//! ChCollisionShape::Type number, position, rotation (w x y z), dimensions,
//! sweep radius and three triangle vertices, as in ConvexShapeCustom. PRIMS
//! records hold the edge radius, the separation and two shapes (44 values).
//! MPR records hold the envelope and two shapes, each followed by a point
//! count and the points of a hull (local) or tetrahedron (global, four).
//! The grid broadphase takes AABB records; see `collision_grid`.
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

/// Grid broadphase input: grid type (0 fixed resolution, 1 fixed bin size,
/// 2 fixed density), three parameters, body count, then per body the active
/// and collide flags, then per shape 9 values: body (-1 inactive), family,
/// mask, AABB min and max. Output: bins per axis, bin size, origin, pair
/// count and the pairs. Returns the output length, or -1 with DATA unchanged
/// for a malformed or rejected input. `quirks` drops flat AABBs on a bin
/// boundary, as Chrono does.
#[no_mangle]
pub extern "C" fn collision_grid(quirks: bool) -> i32 {
    use crate::collision::broadphase::{
        grid_broadphase, GridBody, GridShape, GridType, MAX_GRID_BODIES, MAX_GRID_SHAPES,
    };
    DATA.with_borrow_mut(|data| {
        let Some(head) = data.get(..5) else { return -1 };
        let count = head[4];
        if count.fract() != 0. || !(0. ..=MAX_GRID_BODIES as f64).contains(&count) {
            return -1;
        }
        let nb = count as usize;
        let Some(flags) = data.get(5..5 + 2 * nb) else {
            return -1;
        };
        let rest = &data[5 + 2 * nb..];
        if rest.len() % 9 != 0 || rest.len() / 9 > MAX_GRID_SHAPES {
            return -1;
        }
        let integer = |x: f64, lo: f64, hi: f64| x.fract() == 0. && (lo..=hi).contains(&x);
        let grid = match head[0] {
            0. if head[1..4].iter().all(|&x| integer(x, 1., u32::MAX as f64)) => {
                GridType::FixedResolution([head[1] as u32, head[2] as u32, head[3] as u32])
            }
            1. => GridType::FixedBinSize(v(&head[1..4])),
            2. => GridType::FixedDensity(head[1]),
            _ => return -1,
        };
        let bodies: Vec<GridBody> = flags
            .as_chunks::<2>()
            .0
            .iter()
            .map(|f| GridBody {
                active: f[0] != 0.,
                collide: f[1] != 0.,
            })
            .collect();
        let mut shapes = Vec::with_capacity(rest.len() / 9);
        for r in rest.as_chunks::<9>().0 {
            if !integer(r[0], -1., MAX_GRID_BODIES as f64)
                || !integer(r[1], -32768., 32767.)
                || !integer(r[2], -32768., 32767.)
            {
                return -1;
            }
            shapes.push(GridShape {
                aabb_min: v(&r[3..6]),
                aabb_max: v(&r[6..9]),
                body: (r[0] >= 0.).then_some(r[0] as usize),
                family: r[1] as i16,
                mask: r[2] as i16,
            });
        }
        let Some(g) = grid_broadphase(&shapes, &bodies, grid, quirks) else {
            return -1;
        };
        let mut out = Vec::with_capacity(10 + 2 * g.pairs.len());
        out.extend(g.bins_per_axis.map(f64::from));
        out.extend([
            g.bin_size.x,
            g.bin_size.y,
            g.bin_size.z,
            g.origin.x,
            g.origin.y,
            g.origin.z,
        ]);
        out.push(g.pairs.len() as f64);
        out.extend(g.pairs.iter().flat_map(|&(a, b)| [a as f64, b as f64]));
        *data = out;
        data.len() as i32
    })
}
