//! `ChFsiProblemCartesian` and `ChFsiProblemCylindrical` (`sph::problem`) in one call.
use super::{
    geometry::{index, DATA},
    sph::publish,
};
use crate::{
    geometry::Aabb,
    math::{Frame, Quat, Vec3},
    sph::problem::{BcType, Grid, Problem, Shape, MAX_PIXELS, MAX_POINTS},
};

/// Values per operation row: the code and twelve arguments.
const OP_WIDTH: usize = 13;
/// Values per shape row: kind, center, quaternion and three dimensions.
const SHAPE_WIDTH: usize = 11;
/// Most operations and shapes of one problem.
pub const MAX_OPS: usize = 64;
pub const MAX_SHAPES: usize = 1024;

fn bc(x: f64) -> Option<BcType> {
    [BcType::None, BcType::Periodic, BcType::InletOutlet]
        .get(index(x)?)
        .copied()
}

fn int(x: f64) -> Option<i32> {
    let i = x as i32;
    (f64::from(i) == x).then_some(i)
}

fn v3(a: &[f64]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

pub(super) fn shape(v: &[f64]) -> Option<Shape> {
    let (center, rot) = (v3(&v[1..4]), Quat::new(v[4], v[5], v[6], v[7]));
    Some(match index(v[0])? {
        0 => Shape::Sphere {
            center,
            radius: v[8],
        },
        1 => Shape::Box {
            center,
            rot,
            dims: v3(&v[8..11]),
        },
        2 => Shape::Cylinder {
            center,
            rot,
            radius: v[8],
            length: v[9],
        },
        _ => return None,
    })
}

/// Run the operations of the input block on a new problem and return the result row count.
fn build(input: &[f64]) -> Option<Vec<f64>> {
    let head = input.get(..8)?;
    let grid = match index(head[0])? {
        0 => Grid::Cartesian,
        1 => Grid::Cylindrical,
        _ => return None,
    };
    let (n_ops, n_levels, n_shapes, n_bce) = (
        index(head[4])?,
        index(head[5])?,
        index(head[6])?,
        index(head[7])?,
    );
    if n_ops > MAX_OPS || n_levels > MAX_PIXELS || n_shapes > MAX_SHAPES || n_bce > MAX_POINTS {
        return None;
    }
    let mut p = Problem::new(grid, head[1], index(head[2])?)?;
    p.set_compiled_quirks(head[3] != 0.);
    let ops_at = 8;
    let levels_at = ops_at + n_ops * OP_WIDTH;
    let shapes_at = levels_at + n_levels;
    let bce_at = shapes_at + n_shapes * SHAPE_WIDTH;
    if input.len() != bce_at + 3 * n_bce {
        return None;
    }
    let levels = input[levels_at..shapes_at]
        .iter()
        .map(|&x| u16::try_from(index(x)?).ok())
        .collect::<Option<Vec<u16>>>()?;
    let shapes = input[shapes_at..bce_at]
        .as_chunks::<SHAPE_WIDTH>()
        .0
        .iter()
        .map(|r| shape(r))
        .collect::<Option<Vec<Shape>>>()?;
    let body_bce: Vec<Vec3> = input[bce_at..]
        .as_chunks::<3>()
        .0
        .iter()
        .map(|r| v3(r))
        .collect();
    let mut removed = Vec::new();
    for op in input[ops_at..levels_at].as_chunks::<OP_WIDTH>().0 {
        let a = &op[1..];
        match index(op[0])? {
            0 => p.construct_box(v3(a), v3(&a[3..]), int(a[6])?).ok()?,
            1 => {
                p.add_box_container(v3(a), v3(&a[3..]), int(a[6])?).ok()?;
            }
            2 => p
                .construct_height_map(
                    index(a[0])?,
                    &levels,
                    a[2],
                    a[3],
                    [a[4], a[5]],
                    a[6],
                    a[7] != 0.,
                    v3(&a[8..]),
                    int(a[11])?,
                )
                .ok()?,
            3 => p
                .construct_cylinder(a[0], a[1], a[2], v3(&a[3..]), int(a[6])?)
                .ok()?,
            4 => {
                p.add_cylindrical_container(a[0], a[1], a[2], v3(&a[3..]), int(a[6])?)
                    .ok()?;
            }
            5 => {
                let bounds = Aabb {
                    min: v3(a),
                    max: v3(&a[3..]),
                };
                if !p.set_computational_domain(bounds, [bc(a[6])?, bc(a[7])?, bc(a[8])?]) {
                    return None;
                }
            }
            6 => {
                let frame = Frame::new(v3(a), Quat::new(a[3], a[4], a[5], a[6]));
                let (s0, sn, b0, bn) = (index(a[7])?, index(a[8])?, index(a[9])?, index(a[10])?);
                let shapes = shapes.get(s0..s0.checked_add(sn)?)?;
                let bce = body_bce.get(b0..b0.checked_add(bn)?)?;
                removed.push(p.remove_inside(frame, shapes, bce).ok()? as f64);
            }
            _ => return None,
        }
    }
    let m = p.initialize().ok()?;
    let (os, ob) = p.offsets();
    let rows = m.sph.len() + m.bce.len();
    let mut out = Vec::new();
    out.try_reserve_exact(3 + removed.len() + 27 + 6 * rows)
        .ok()?;
    out.extend([m.sph.len() as f64, m.bce.len() as f64, removed.len() as f64]);
    out.extend(removed);
    for v in [
        os,
        ob,
        m.sph_aabb.min,
        m.sph_aabb.max,
        m.aabb.min,
        m.aabb.max,
        m.domain.min,
        m.domain.max,
    ] {
        out.extend([v.x, v.y, v.z]);
    }
    out.extend(m.bc.map(|b| b as u8 as f64));
    let grids = p.sph_points().chain(p.bce_points());
    for (g, x) in grids.zip(m.sph.iter().chain(&m.bce)) {
        out.extend([
            f64::from(g[0]),
            f64::from(g[1]),
            f64::from(g[2]),
            x.x,
            x.y,
            x.z,
        ]);
    }
    Some(out)
}

/// Build an SPH problem from the input block (`mesh_values`): a head (grid 0 Cartesian or 1
/// cylindrical, spacing, layers, compiled quirks, operation count, gray level count, shape count,
/// body marker count), operations of 13 values (0 box, 1 box container, 2 height map,
/// 3 cylinder, 4 cylindrical container, 5 computational domain, 6 body pruning with its frame and
/// the start and count of its shapes and markers), the gray levels, shapes of 11 values and body
/// markers of 3. The result block holds the SPH and boundary counts, the removed counts, the
/// offsets, boxes, domain and boundary conditions, then i, j, k, x, y and z of each particle and
/// marker. Returns the number of values, or -1 for a rejected request; the input is consumed.
#[no_mangle]
pub extern "C" fn sph_problem_build() -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    match build(&input) {
        Some(out) => {
            drop(input);
            publish(out) as i32
        }
        None => -1,
    }
}

/// `writeParticleFileJSON` on `count` positions of the input block (`mesh_values`, x, y, z
/// each). The text goes to the byte buffer (`mesh_text`). Returns its length, or -1 for no
/// particle, more than `sph::splashsurf::MAX_PARTICLES` or a block of another size.
#[no_mangle]
pub extern "C" fn sph_splashsurf_file(count: usize) -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    if count > crate::sph::splashsurf::MAX_PARTICLES || input.len() != count.saturating_mul(3) {
        return -1;
    }
    let points: Vec<Vec3> = input.as_chunks::<3>().0.iter().map(|r| v3(r)).collect();
    drop(input);
    match crate::sph::splashsurf::particle_file_json(&points) {
        Some(text) => super::mesh_io::text(text),
        None => -1,
    }
}

/// `WriteReconstructedSurface` command of `ChFsiSplashsurfSPH` with the given settings. The byte
/// buffer holds the executable, the input file, the output file and the extra arguments,
/// separated by NUL bytes, and receives the command. Returns its length, or -1 for a missing
/// field, a radius that is not positive or a text above `sph::splashsurf::MAX_TEXT` bytes.
#[no_mangle]
pub extern "C" fn sph_splashsurf_command(
    radius: f64,
    smoothing_length: f64,
    cube_size: f64,
    surface_threshold: f64,
    quiet: bool,
) -> i32 {
    let fields = super::geometry::INPUT.with_borrow(|b| {
        let text = std::str::from_utf8(b).ok()?;
        // At most five pieces: a buffer of NUL bytes must not become
        // millions of strings before the count is checked.
        let v: Vec<String> = text.splitn(5, '\0').map(str::to_owned).collect();
        (v.len() == 4).then_some(v)
    });
    let Some([exe, input, output, arguments]) =
        fields.and_then(|v| <[String; 4]>::try_from(v).ok())
    else {
        return -1;
    };
    let s = crate::sph::splashsurf::Splashsurf {
        radius,
        smoothing_length,
        cube_size,
        surface_threshold,
        arguments,
    };
    match s.command(&exe, &input, &output, quiet) {
        Some(text) => super::mesh_io::text(text),
        None => -1,
    }
}
