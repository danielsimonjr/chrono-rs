//! Multicore broadphase and narrowphase. A shape record has 21 values: the
//! ChCollisionShape::Type number, position, rotation (w x y z), dimensions,
//! sweep radius and three triangle vertices, as in ConvexShapeCustom. PRIMS
//! records hold the edge radius, the separation and two shapes (44 values).
//! MPR records hold the envelope and two shapes, each followed by a point
//! count and the points of a hull (local) or tetrahedron (global, four).
//! The grid broadphase takes AABB records; see `collision_grid`. The
//! whole multicore collision system with its ray test is `collision_system`.
use super::geometry::DATA;
use crate::collision::broadphase::MAX_GRID_BODIES;
use crate::collision::prims::{
    prims_collision, ConvexBody, ConvexShape, PrimsOptions, MAX_CONTACTS,
};
use crate::collision::ray::{ray_hits, RayHit, MAX_RAYS};
use crate::collision::system::{
    BodyState, CollisionOutcome, CollisionSystem, ModelShape, Narrowphase, ShapeInstance,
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

type GridScene = (
    crate::collision::broadphase::GridType,
    Vec<crate::collision::broadphase::GridBody>,
    Vec<crate::collision::broadphase::GridShape>,
);

// The input record of `collision_grid`.
fn grid_scene(data: &[f64]) -> Option<GridScene> {
    use crate::collision::broadphase::{
        GridBody, GridShape, GridType, MAX_GRID_BODIES, MAX_GRID_SHAPES,
    };
    let integer = |x: f64, lo: f64, hi: f64| x.fract() == 0. && (lo..=hi).contains(&x);
    let head = data.get(..5)?;
    if !integer(head[4], 0., MAX_GRID_BODIES as f64) {
        return None;
    }
    let nb = head[4] as usize;
    let flags = data.get(5..5 + 2 * nb)?;
    let rest = &data[5 + 2 * nb..];
    if !rest.len().is_multiple_of(9) || rest.len() / 9 > MAX_GRID_SHAPES {
        return None;
    }
    let grid = match head[0] {
        0. if head[1..4].iter().all(|&x| integer(x, 1., u32::MAX as f64)) => {
            GridType::FixedResolution([head[1] as u32, head[2] as u32, head[3] as u32])
        }
        1. => GridType::FixedBinSize(v(&head[1..4])),
        2. => GridType::FixedDensity(head[1]),
        _ => return None,
    };
    let bodies = flags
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
            return None;
        }
        shapes.push(GridShape {
            aabb_min: v(&r[3..6]),
            aabb_max: v(&r[6..9]),
            body: (r[0] >= 0.).then_some(r[0] as usize),
            family: r[1] as i16,
            mask: r[2] as i16,
        });
    }
    Some((grid, bodies, shapes))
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
    use crate::collision::broadphase::grid_broadphase;
    DATA.with_borrow_mut(|data| {
        let Some(g) = grid_scene(data)
            .and_then(|(grid, bodies, shapes)| grid_broadphase(&shapes, &bodies, grid, quirks))
        else {
            return -1;
        };
        let mut out = Vec::with_capacity(10 + 2 * g.pairs.len());
        out.extend(g.bins_per_axis.map(f64::from));
        out.extend([g.bin_size, g.origin].iter().flat_map(|p| [p.x, p.y, p.z]));
        out.push(g.pairs.len() as f64);
        out.extend(g.pairs.iter().flat_map(|&(a, b)| [a as f64, b as f64]));
        *data = out;
        data.len() as i32
    })
}

/// Second level of the grid: the density of shapes per leaf, then the input
/// of `collision_grid`. Output: the active bin count, the leaves of each
/// active bin, the shape-leaf intersections of each, then per intersection
/// the leaf number and the shape. Returns the output length, or -1 with DATA
/// unchanged for a malformed or rejected input.
#[no_mangle]
pub extern "C" fn collision_leaves(quirks: bool) -> i32 {
    use crate::collision::broadphase::{grid_broadphase, leaf_grid};
    DATA.with_borrow_mut(|data| {
        let run = || {
            let (&density, rest) = data.split_first()?;
            let (grid, bodies, shapes) = grid_scene(rest)?;
            let g = grid_broadphase(&shapes, &bodies, grid, quirks)?;
            leaf_grid(&shapes, &g, density, quirks)
        };
        let Some(l) = run() else { return -1 };
        *data = Vec::new();
        let mut out = Vec::with_capacity(1 + 2 * l.leaves.len() + 2 * l.entries.len());
        out.push(l.leaves.len() as f64);
        out.extend(l.leaves.iter().chain(&l.intersections).map(|&x| x as f64));
        out.extend(l.entries.iter().flat_map(|&(a, b)| [a as f64, b as f64]));
        *data = out;
        data.len() as i32
    })
}

/// Support of one convex shape. Input: envelope, direction and an MPR shape
/// record. Output: the local support point for the direction as given, the
/// global support vertex with the envelope and the center (9 values).
/// Returns 9, or -1 with DATA unchanged for a malformed or rejected input.
#[no_mangle]
pub extern "C" fn collision_support(quirks: bool) -> i32 {
    use crate::collision::mpr::{shape_center, support_point, support_vertex};
    DATA.with_borrow_mut(|data| {
        let run = || {
            let head = data.get(..4)?;
            let mut at = 4;
            let b = mpr_body(data, &mut at).filter(|_| at == data.len())?;
            let d = v(&head[1..4]);
            Some([
                support_point(&b.shape, d, quirks)?,
                support_vertex(&b, d, head[0], quirks)?,
                shape_center(&b)?,
            ])
        };
        let Some(out) = run() else { return -1 };
        *data = out.iter().flat_map(|p| [p.x, p.y, p.z]).collect();
        data.len() as i32
    })
}

/// The small functions of ChCollisionUtils.h. `kind` selects one; DATA holds
/// its input and receives its output:
/// 0 `Hash_Decode`: index, bins per axis; the bin coordinates.
/// 1 plane, 2 disk, 3 rectangle: sizes (3), direction; support and center.
/// 4 `snap_to_triangle_bary`: A, B, C, P; edge flag, point, barycentric.
/// 5 `FindTriIndex`: P, four node indices, the nodes; face, barycentric.
/// 6 `get_face_normal`: point, code; the normal.
/// 7 `box_closest_corner`: half-dimensions, direction; the corner.
/// Returns the output length, or -1 with DATA unchanged for another kind, a
/// wrong length or a rejected input.
#[no_mangle]
pub extern "C" fn collision_utility(kind: u32, quirks: bool) -> i32 {
    use crate::collision::{broadphase::hash_decode, mpr::FlatShape, prims};
    let int =
        |x: f64| (x.fract() == 0. && (0. ..=u32::MAX as f64).contains(&x)).then_some(x as u32);
    let list = |p: &[Vec3]| p.iter().flat_map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>();
    DATA.with_borrow_mut(|data| {
        let run = || -> Option<Vec<f64>> {
            let sized = |n: usize| (data.len() == n).then_some(&data[..]);
            Some(match kind {
                0 => {
                    let r = sized(4)?;
                    let bins = [int(r[1])?, int(r[2])?, int(r[3])?];
                    hash_decode(u64::from(int(r[0])?), bins)?
                        .map(|x| x as f64)
                        .to_vec()
                }
                1..=3 => {
                    let r = sized(6)?;
                    let half = v(r);
                    let shape = match kind {
                        1 => FlatShape::Plane { half },
                        2 => FlatShape::Disk { radius: half.x },
                        _ => FlatShape::Rectangle { half },
                    };
                    list(&[shape.support(v(&r[3..]), quirks)?, shape.center()])
                }
                4 => {
                    let r = sized(12)?;
                    let t = [v(r), v(&r[3..]), v(&r[6..])];
                    let s = prims::snap_to_triangle_bary(t, v(&r[9..]), quirks)?;
                    let mut out = vec![f64::from(u8::from(s.on_edge))];
                    out.extend(list(&[s.point, s.barycentric]));
                    out
                }
                5 => {
                    let (r, nodes) = data.split_at_checked(7)?;
                    let (nodes, []) = nodes.as_chunks::<3>() else {
                        return None;
                    };
                    if nodes.len() > prims::MAX_HULL_POINTS {
                        return None;
                    }
                    let nodes: Vec<Vec3> = nodes.iter().map(|n| v(n)).collect();
                    let i = [int(r[3])?, int(r[4])?, int(r[5])?, int(r[6])?].map(|i| i as usize);
                    let ConvexShape::Tetrahedron(t) = ConvexShape::tetrahedron(i, &nodes)? else {
                        return None;
                    };
                    let (face, b) = prims::find_tri_index(v(r), t, quirks)?;
                    vec![face as f64, b.x, b.y, b.z]
                }
                6 => {
                    let r = sized(4)?;
                    let point = Some(v(r)).filter(|p| p.is_finite())?;
                    list(&[prims::get_face_normal(point, int(r[3])?)?])
                }
                7 => {
                    let r = sized(6)?;
                    if r.iter().any(|x| !x.is_finite()) || r[..3].iter().any(|&x| x < 0.) {
                        return None;
                    }
                    list(&[prims::box_closest_corner(v(r), v(&r[3..]))])
                }
                _ => return None,
            })
        };
        let Some(out) = run() else { return -1 };
        *data = out;
        data.len() as i32
    })
}

/// Input values of one `collision_system` call (8 MiB).
pub(super) const MAX_SYSTEM_VALUES: usize = 1 << 20;

// One shape instance of a `collision_system` record at `at`, advanced past it.
fn system_shape(data: &[f64], at: &mut usize) -> Option<ShapeInstance> {
    let head = data.get(*at..*at + 9)?;
    let n = head[8];
    if n.fract() != 0. || !(0. ..=(9 * MAX_SYSTEM_VALUES) as f64).contains(&n) {
        return None;
    }
    let p = data.get(*at + 9..*at + 9 + n as usize)?;
    *at += 9 + n as usize;
    let need = |k: usize| (p.len() == k).then_some(());
    let shape = match head[0] {
        0. => need(1).map(|_| ModelShape::Sphere { radius: p[0] }),
        1. => need(3).map(|_| ModelShape::Ellipsoid { semi_axes: v(p) }),
        2. => need(3).map(|_| ModelShape::Box { half: v(p) }),
        3. => need(4).map(|_| ModelShape::RoundedBox {
            half: v(p),
            sweep: p[3],
        }),
        4. => need(2).map(|_| ModelShape::Cylinder {
            radius: p[0],
            height: p[1],
        }),
        5. => need(3).map(|_| ModelShape::RoundedCylinder {
            radius: p[0],
            height: p[1],
            sweep: p[2],
        }),
        6. => need(2).map(|_| ModelShape::Capsule {
            radius: p[0],
            height: p[1],
        }),
        7. if p.len() % 3 == 0 => Some(ModelShape::ConvexHull(
            p.as_chunks::<3>().0.iter().map(|c| v(c)).collect(),
        )),
        8. if p.len() % 9 == 0 => Some(ModelShape::TriangleMesh(
            p.as_chunks::<9>()
                .0
                .iter()
                .map(|t| [v(&t[0..3]), v(&t[3..6]), v(&t[6..9])])
                .collect(),
        )),
        12. => need(9).map(|_| ModelShape::Triangle([v(&p[0..3]), v(&p[3..6]), v(&p[6..9])])),
        14. => need(2).map(|_| ModelShape::Cone {
            radius: p[0],
            height: p[1],
        }),
        _ => None,
    }?;
    Some(ShapeInstance {
        shape,
        position: v(&head[1..4]),
        rotation: Quat::new(head[4], head[5], head[6], head[7]),
    })
}

/// A whole number of `x` up to `hi`.
pub(super) fn system_count(x: f64, hi: usize) -> Option<usize> {
    (x.fract() == 0. && (0. ..=hi as f64).contains(&x)).then_some(x as usize)
}

/// An empty system with the 13 settings of `collision_system`.
pub(super) fn system_settings(s: &[f64], quirks: bool) -> Option<CollisionSystem> {
    let s = s.get(..13)?;
    let bins = |x| system_count(x, u32::MAX as usize).map(|x| x as u32);
    let mut sys = CollisionSystem::new(quirks);
    sys.set_narrowphase(match s[0] {
        0. => Narrowphase::Mpr,
        1. => Narrowphase::Prims,
        2. => Narrowphase::Hybrid,
        _ => return None,
    });
    sys.set_envelope(s[1])?;
    match s[2] {
        0. => sys.set_grid_resolution([bins(s[3])?, bins(s[4])?, bins(s[5])?])?,
        1. => sys.set_grid_size(v(&s[3..6]))?,
        2. => sys.set_grid_density(s[3])?,
        _ => return None,
    }
    if s[6] != 0. {
        sys.enable_active_box(v(&s[7..10]), v(&s[10..13]))?;
    }
    Some(sys)
}

/// The body count and the bodies of a `collision_system` record at `at`.
pub(super) fn system_bodies(data: &[f64], at: &mut usize) -> Option<Vec<BodyState>> {
    let n = system_count(*data.get(*at)?, MAX_GRID_BODIES)?;
    let rows = data.get(*at + 1..*at + 1 + 9 * n)?;
    *at += 1 + 9 * n;
    Some(
        rows.as_chunks::<9>()
            .0
            .iter()
            .map(|r| BodyState {
                position: v(&r[0..3]),
                rotation: Quat::new(r[3], r[4], r[5], r[6]),
                active: r[7] != 0.,
                collide: r[8] != 0.,
            })
            .collect(),
    )
}

/// Family bits or mask of a model.
pub(super) fn system_family(x: f64) -> Option<i16> {
    (x.fract() == 0. && (-32768. ..=32767.).contains(&x)).then_some(x as i16)
}

/// Add the model count and models of a `collision_system` record at `at`.
pub(super) fn system_models(sys: &mut CollisionSystem, data: &[f64], at: &mut usize) -> Option<()> {
    let count = system_count(*data.get(*at)?, MAX_SYSTEM_VALUES)?;
    *at += 1;
    // A model of one shape takes at least 13 values.
    sys.reserve(data.len().saturating_sub(*at) / 13);
    for _ in 0..count {
        let h = data.get(*at..*at + 4)?;
        let body = system_count(h[0], MAX_GRID_BODIES)?;
        let (family, mask) = (system_family(h[1])?, system_family(h[2])?);
        let shapes = system_count(h[3], MAX_SYSTEM_VALUES)?;
        *at += 4;
        let mut instances = Vec::new();
        for _ in 0..shapes {
            instances.push(system_shape(data, at)?);
        }
        sys.add(body, family, mask, &instances)?;
    }
    Some(())
}

/// The ray count and rays that end a `collision_system` record.
pub(super) fn system_rays(data: &[f64], at: usize) -> Option<Vec<(Vec3, Vec3)>> {
    let n = system_count(*data.get(at)?, MAX_RAYS)?;
    let rows = data.get(at + 1..)?;
    (rows.len() == 6 * n).then(|| {
        rows.as_chunks::<6>()
            .0
            .iter()
            .map(|r| (v(&r[0..3]), v(&r[3..6])))
            .collect()
    })
}

/// The output of `collision_system` up to the active flags, with room for
/// `more` values.
/// Memory of the result of a run, or of its first stage, with its output
/// record, bytes: 300 for a shape, 16 for a shape in a bin, 24 for a pair and
/// 256 for a contact. The four reach their own limits only one at a time in
/// the 96 MiB of a page.
pub(super) fn result_bytes(sys: &CollisionSystem, out: &CollisionOutcome) -> usize {
    let grid = out.grid.as_ref();
    let (entries, pairs) = grid.map_or((0, 0), |g| (g.entries.len(), g.pairs.len()));
    300 * sys.shapes().len() + 16 * entries + 24 * pairs + 256 * out.contacts.len()
}

/// Most [`result_bytes`] of `collision_system`.
const MAX_SYSTEM_BYTES: usize = 58 << 20;

pub(super) fn system_outcome(out: &CollisionOutcome, more: usize) -> Vec<f64> {
    let pairs = out.grid.as_ref().map_or(0, |g| g.pairs.len());
    let mut o = Vec::with_capacity(
        17 + 15 * out.contacts.len() + 6 * out.aabb_min.len() + 2 * pairs + out.active.len() + more,
    );
    let flat = |p: Vec3| [p.x, p.y, p.z];
    o.push(out.contacts.len() as f64);
    for c in &out.contacts {
        o.extend([c.bodies.0, c.bodies.1, c.shapes.0, c.shapes.1].map(|x| x as f64));
        o.extend([c.normal, c.point_a, c.point_b].into_iter().flat_map(flat));
        o.extend([c.depth, c.effective_radius]);
    }
    let origin = out.grid.as_ref().map_or(Vec3::ZERO, |g| g.origin);
    o.push(out.aabb_min.len() as f64);
    for (lo, hi) in out.aabb_min.iter().zip(&out.aabb_max) {
        o.extend([*lo - origin, *hi - origin].into_iter().flat_map(flat));
    }
    match &out.grid {
        Some(g) => {
            o.extend(g.bins_per_axis.map(f64::from));
            o.extend([g.bin_size, g.origin, g.top].into_iter().flat_map(flat));
            o.push(g.pairs.len() as f64);
            o.extend(g.pairs.iter().flat_map(|&(a, b)| [a as f64, b as f64]));
        }
        None => o.extend([0.; 13]),
    }
    o.push(out.active.len() as f64);
    o.extend(out.active.iter().map(|&a| f64::from(u8::from(a))));
    o
}

/// The 11 output values of one ray.
pub(super) fn system_hit(hit: Option<RayHit>) -> [f64; 11] {
    let Some(h) = hit else { return [0.; 11] };
    let (p, n) = (h.point, h.normal);
    [
        1.,
        h.shape as f64,
        h.body as f64,
        p.x,
        p.y,
        p.z,
        n.x,
        n.y,
        n.z,
        h.fraction,
        h.distance,
    ]
}

/// ChCollisionSystemMulticore with ChRayTest on one scene. Input: the
/// algorithm (0 MPR, 1 PRIMS, 2 hybrid), envelope, grid type (0 bins, 1 bin
/// size, 2 density) with three parameters, an active-box flag with its
/// corners (13 values); the body count and per body the position,
/// quaternion, active and collide flags (9 values); the model count and per
/// model the body, family, mask and shape count, then per shape its type
/// (as in `collisionSystem`), position, quaternion, parameter count and
/// parameters; the ray count and per ray its start and end. Output: contact
/// count and per contact the bodies, shapes, normal, points, depth and
/// effective radius (15 values); shape count and per shape the AABB minus
/// the grid origin (6); the bins, bin size, origin, top, pair count and the
/// pairs; the body count and active flags; per ray the hit flag, shape,
/// body, point, normal, fraction and distance (11). Returns the output
/// length, or -1 with DATA unchanged for more than 2^20 input values, a
/// malformed record or a rejected scene.
#[no_mangle]
pub extern "C" fn collision_system(quirks: bool) -> i32 {
    DATA.with_borrow_mut(|data| {
        let run = || {
            if data.len() > MAX_SYSTEM_VALUES {
                return None;
            }
            let mut sys = system_settings(data, quirks)?;
            let mut at = 13;
            let bodies = system_bodies(data, &mut at)?;
            system_models(&mut sys, data, &mut at)?;
            let rays = system_rays(data, at)?;
            let out = sys
                .run(&bodies)
                .filter(|out| result_bytes(&sys, out) <= MAX_SYSTEM_BYTES)?;
            let hits = ray_hits(&sys, &out, &rays, quirks)?;
            Some((out, hits))
        };
        let Some((mut out, hits)) = run() else {
            return -1;
        };
        // Nothing fails from here on: the input and the bin entries, which the
        // record does not hold, make room for it.
        *data = Vec::new();
        if let Some(grid) = &mut out.grid {
            grid.entries = Vec::new();
        }
        let mut o = system_outcome(&out, 11 * hits.len());
        o.extend(hits.into_iter().flat_map(system_hit));
        *data = o;
        data.len() as i32
    })
}
