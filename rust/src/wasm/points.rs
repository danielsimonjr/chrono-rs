//! Build particle and boundary distributions directly in Wasm.
use super::{
    fluid::{COUPLING, FLUID},
    geometry::{index, DATA},
    sph::publish,
    WORLD,
};
use crate::{
    bce::{self, CablePattern, CableSegment, FlexMarker, ShellPattern, ShellTriangle},
    math::Vec3,
    sampling::{self, Axis, Volume},
};

/// Most markers that one `bce_*` export returns: the cloud and its copy in
/// the result block stay below 64 MiB of Wasm memory.
pub const MAX_BCE_EXPORT: usize = 1 << 20;
/// Most markers of a cable or shell export, which carry seven values each.
pub const MAX_FLEX_EXPORT: usize = 1 << 19;
/// Most nodes, vertices, segments, triangles or faces of one `bce_*` input.
pub const MAX_BCE_INPUT: usize = 1 << 18;

/// The BCE cloud of one shape (`bce.rs`). Kinds: 0 plate (a = x, y), 1
/// container (a = x, y, z, faces x, y, z), 2 box (x, y, z), 3 sphere
/// (radius), 4 cylinder (radius, height), 5 cone (radius, tip radius,
/// height), 6 annulus (inner radius, outer radius, height).
fn shape_points(
    kind: u32,
    a: [f64; 6],
    spacing: f64,
    layers: usize,
    exterior: bool,
    polar: bool,
    quirks: bool,
) -> Option<Vec<Vec3>> {
    let size = Vec3::new(a[0], a[1], a[2]);
    let face = |x: f64| -> Option<i32> {
        let f = x as i32;
        (f64::from(f) == x).then_some(f)
    };
    match kind {
        0 => bce::plate(a[0], a[1], spacing, layers),
        1 => bce::box_container(
            size,
            [face(a[3])?, face(a[4])?, face(a[5])?],
            spacing,
            layers,
        ),
        2 => bce::box_shell(size, spacing, layers, exterior),
        3 => bce::sphere(a[0], spacing, layers, exterior, polar, quirks),
        4 => bce::cylinder(a[0], a[1], spacing, layers, exterior, polar),
        5 => bce::cone(a[0], a[1], a[2], spacing, layers, exterior, polar),
        6 => bce::annulus(a[0], a[1], a[2], spacing, polar),
        _ => None,
    }
}

/// The BCE markers of one shape in its local frame (kinds of
/// `shape_points`, at most [`MAX_BCE_EXPORT`]). `compiled_quirks` drops
/// the pole pair of a Cartesian sphere where the C++ code does
/// (`bce::sphere`). The result block holds x, y and z of each marker. Returns the marker count, or -1 for a rejected
/// request, which leaves the result block unchanged.
#[no_mangle]
pub extern "C" fn bce_shape(
    kind: u32,
    a0: f64,
    a1: f64,
    a2: f64,
    a3: f64,
    a4: f64,
    a5: f64,
    spacing: f64,
    layers: usize,
    exterior: bool,
    polar: bool,
    compiled_quirks: bool,
) -> i32 {
    let points = bce::with_marker_limit(MAX_BCE_EXPORT, || {
        shape_points(
            kind,
            [a0, a1, a2, a3, a4, a5],
            spacing,
            layers,
            exterior,
            polar,
            compiled_quirks,
        )
    });
    publish_points(points)
}

/// Write x, y, z of each point into the result block, which is emptied first
/// so that the old block and the new one never coexist.
fn publish_points(points: Option<Vec<Vec3>>) -> i32 {
    publish_rows(points, 3, |v| [v.x, v.y, v.z])
}

fn publish_rows<T, const N: usize>(
    rows: Option<Vec<T>>,
    width: usize,
    row: impl Fn(&T) -> [f64; N],
) -> i32 {
    let Some(rows) = rows else { return -1 };
    DATA.with_borrow_mut(Vec::clear);
    DATA.with_borrow_mut(Vec::shrink_to_fit);
    let mut out = Vec::new();
    if out.try_reserve_exact(rows.len() * width).is_err() {
        return -1;
    }
    out.extend(rows.iter().flat_map(row));
    let n = rows.len();
    drop(rows);
    publish(out);
    n as i32
}

/// Move the input block out of the result buffer, so that it is freed once
/// it has been read.
fn take_input() -> Vec<f64> {
    DATA.with_borrow_mut(std::mem::take)
}

fn flex_values(input: &[f64], count: usize, width: usize, start: usize) -> Option<&[f64]> {
    input.get(start..start.checked_add(count.checked_mul(width)?)?)
}

fn nodes(input: &[f64], count: usize) -> Option<Vec<Vec3>> {
    let v = flex_values(input, count, 3, 0)?;
    Some(
        v.as_chunks::<3>()
            .0
            .iter()
            .map(|&[x, y, z]| Vec3::new(x, y, z))
            .collect(),
    )
}

fn flag(x: f64) -> Option<bool> {
    match index(x)? {
        0 => Some(false),
        1 => Some(true),
        _ => None,
    }
}

fn publish_flex(markers: Option<Vec<FlexMarker>>) -> i32 {
    publish_rows(markers, 7, |m| {
        let (p, c) = (m.position, m.coords);
        [p.x, p.y, p.z, c.x, c.y, c.z, m.element as f64]
    })
}

/// The markers inside a closed triangle mesh (CreatePointsMesh). The input
/// block holds x, y, z of `vertex_count` vertices, then three vertex indices
/// per face. The result block holds x, y, z per marker (at most
/// [`MAX_BCE_EXPORT`]). Returns the marker count, or -1.
#[no_mangle]
pub extern "C" fn bce_mesh(vertex_count: usize, face_count: usize, spacing: f64) -> i32 {
    if vertex_count > MAX_BCE_INPUT || face_count > MAX_BCE_INPUT {
        return -1;
    }
    let input = take_input();
    let points = (|| {
        let vertices = nodes(&input, vertex_count)?;
        let f = flex_values(&input, face_count, 3, 3 * vertex_count)?;
        let faces = f
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| Some([index(t[0])?, index(t[1])?, index(t[2])?]))
            .collect::<Option<Vec<_>>>()?;
        drop(input);
        bce::with_marker_limit(MAX_BCE_EXPORT, || {
            bce::mesh_interior(&vertices, &faces, spacing)
        })
    })();
    publish_points(points)
}

/// The markers of a cable (CreateFeaMesh1DBce). The input block holds x, y,
/// z of `node_count` nodes, then four values per segment: the two node
/// indices and the ownership (0 or 1) of each node. `pattern` 0 is FULL,
/// 1 STAR. The result block holds per marker x, y, z, the segment parameter,
/// the two cross-section offsets and the segment (at most
/// [`MAX_FLEX_EXPORT`]). Returns the marker count, or -1.
#[no_mangle]
pub extern "C" fn bce_cable(
    node_count: usize,
    segment_count: usize,
    average_directions: bool,
    pattern: u32,
    remove_center: bool,
    spacing: f64,
    layers: usize,
) -> i32 {
    let pattern = match pattern {
        0 => CablePattern::Full,
        1 => CablePattern::Star,
        _ => return -1,
    };
    if node_count > MAX_BCE_INPUT || segment_count > MAX_BCE_INPUT {
        return -1;
    }
    let input = take_input();
    let markers = (|| {
        let nodes = nodes(&input, node_count)?;
        let s = flex_values(&input, segment_count, 4, 3 * node_count)?;
        let segments = s
            .as_chunks::<4>()
            .0
            .iter()
            .map(|s| {
                Some(CableSegment {
                    nodes: [index(s[0])?, index(s[1])?],
                    owns: [flag(s[2])?, flag(s[3])?],
                })
            })
            .collect::<Option<Vec<_>>>()?;
        drop(input);
        bce::with_marker_limit(MAX_FLEX_EXPORT, || {
            bce::cable(
                &nodes,
                &segments,
                average_directions,
                pattern,
                remove_center,
                spacing,
                layers,
            )
        })
    })();
    publish_flex(markers)
}

/// The markers of a shell (CreateFeaMesh2DBce). The input block holds x, y,
/// z of `node_count` nodes, then nine values per triangle: three node
/// indices, the ownership of each node and of each edge (0 or 1). `pattern`
/// 0 is CENTERED, 1 OUTWARD, 2 INWARD. The result block holds per marker x,
/// y, z, two barycentric coordinates, the normal offset and the triangle
/// (at most [`MAX_FLEX_EXPORT`]). Returns the marker count, or -1.
#[no_mangle]
pub extern "C" fn bce_shell(
    node_count: usize,
    triangle_count: usize,
    pattern: u32,
    remove_center: bool,
    spacing: f64,
    layers: usize,
) -> i32 {
    let pattern = match pattern {
        0 => ShellPattern::Centered,
        1 => ShellPattern::Outward,
        2 => ShellPattern::Inward,
        _ => return -1,
    };
    if node_count > MAX_BCE_INPUT || triangle_count > MAX_BCE_INPUT {
        return -1;
    }
    let input = take_input();
    let markers = (|| {
        let nodes = nodes(&input, node_count)?;
        let t = flex_values(&input, triangle_count, 9, 3 * node_count)?;
        let triangles = t
            .as_chunks::<9>()
            .0
            .iter()
            .map(|t| {
                Some(ShellTriangle {
                    nodes: [index(t[0])?, index(t[1])?, index(t[2])?],
                    owns_node: [flag(t[3])?, flag(t[4])?, flag(t[5])?],
                    owns_edge: [flag(t[6])?, flag(t[7])?, flag(t[8])?],
                })
            })
            .collect::<Option<Vec<_>>>()?;
        drop(input);
        bce::with_marker_limit(MAX_FLEX_EXPORT, || {
            bce::shell(&nodes, &triangles, pattern, remove_center, spacing, layers)
        })
    })();
    publish_flex(markers)
}

#[no_mangle]
pub extern "C" fn attach_shape(
    id: usize,
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    spacing: f64,
    layers: usize,
    exterior: bool,
    polar: bool,
    fx: i32,
    fy: i32,
    fz: i32,
) -> i32 {
    let a = [x, y, z, f64::from(fx), f64::from(fy), f64::from(fz)];
    let points = shape_points(kind, a, spacing, layers, exterior, polar, false);
    let Some(points) = points else { return -1 };
    WORLD.with_borrow(|s| {
        COUPLING.with_borrow_mut(|c| {
            c.attach(s, id, &points)
                .map_or(-1, |()| points.len() as i32)
        })
    })
}

#[no_mangle]
pub extern "C" fn seed_fluid(
    kind: u32,
    pattern: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    x: f64,
    y: f64,
    z: f64,
    spacing: f64,
    seed: u32,
    vx: f64,
    vy: f64,
    vz: f64,
    density: f64,
) -> i32 {
    let center = Vec3::new(cx, cy, cz);
    let volume = match kind {
        0 => Volume::Box(Vec3::new(x, y, z) * 0.5),
        1 => Volume::Sphere(x),
        2 => Volume::Cylinder {
            axis: Axis::Z,
            radius: x,
            half_height: z * 0.5,
        },
        _ => return -1,
    };
    let points = match pattern {
        0 => sampling::grid(center, volume, Vec3::new(spacing, spacing, spacing)),
        1 => sampling::hcp(center, volume, spacing),
        2 => sampling::poisson(center, volume, spacing, seed as u64),
        _ => None,
    };
    let Some(points) = points else { return -1 };
    let v = Vec3::new(vx, vy, vz);
    FLUID.with_borrow_mut(|f| {
        let Some(f) = f else { return -1 };
        if !points.iter().all(|p| p.is_finite())
            || points.len() > crate::fluid::MAX_PARTICLES - f.particles().len()
        {
            return -1;
        }
        // All particles have identical velocity and density and the cloud
        // fits the particle limit, so validation cannot fail part way.
        for p in &points {
            if f.add_particle(*p, v, density).is_none() {
                return -1;
            }
        }
        points.len() as i32
    })
}
