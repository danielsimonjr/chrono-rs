//! `ChFsiProblemCartesian` and `ChFsiProblemCylindrical` (`sph::problem`) in one call.
use super::{
    fsi_interface::{FeaInput, Reader},
    geometry::{index, DATA},
    sph::publish,
};
use crate::{
    bce::{CablePattern, CableSegment, ShellPattern, ShellTriangle},
    geometry::Aabb,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    sph::problem::{
        BcType, Beach, BodyMesh, FeaSurface, Grid, Problem, RigidBody, Shape, WaveTank,
        WavemakerType, MAX_PIXELS, MAX_POINTS,
    },
};
use std::{cell::RefCell, rc::Rc};

/// The bottom height (m) of a predefined beach at the distance `x` (m) downstream of the wave maker: `kind` 0
/// for `WaveTankRampBeach`, 1 for `WaveTankParabolicBeach`, with their arguments. NaN for another kind.
#[no_mangle]
pub extern "C" fn sph_beach_height(kind: u32, start: f64, alpha: f64, x: f64) -> f64 {
    let beach = match kind {
        0 => Beach::Ramp {
            start,
            slope: alpha,
        },
        1 => Beach::Parabolic {
            start,
            coefficient: alpha,
        },
        _ => return f64::NAN,
    };
    beach.height(x)
}

/// Most values of the data section (wave tank profiles, body meshes and FEA surfaces).
const MAX_DATA: usize = 1 << 20;

thread_local! {
    // The verbose text and the marker files of the last problem.
    static TEXTS: RefCell<[String; 4]> = const { RefCell::new([const { String::new() }; 4]) };
}

/// The values of the data section, taken in the order of the operations.
pub(super) struct Data<'a>(pub(super) &'a [f64]);

impl<'a> Data<'a> {
    pub(super) fn take(&mut self, n: usize) -> Option<&'a [f64]> {
        let (head, rest) = self.0.split_at_checked(n)?;
        self.0 = rest;
        Some(head)
    }

    fn count(&mut self) -> Option<usize> {
        index(self.take(1)?[0])
    }

    /// Rows of `N` values.
    fn rows<const N: usize>(&mut self, n: usize) -> Option<&'a [[f64; N]]> {
        Some(self.take(n.checked_mul(N)?)?.as_chunks::<N>().0)
    }

    fn points(&mut self, n: usize) -> Option<Vec<Vec3>> {
        Some(self.rows::<3>(n)?.iter().map(|r| v3(r)).collect())
    }

    /// Vertex and face counts, interior point, vertices and faces.
    fn mesh(&mut self) -> Option<BodyMesh> {
        let (nv, nf) = (self.count()?, self.count()?);
        let interior = v3(self.take(3)?);
        let vertices = self.points(nv)?;
        let faces = self.rows::<3>(nf)?.iter().map(|r| indices(r));
        let faces = faces.collect::<Option<Vec<_>>>()?;
        BodyMesh::new(&vertices, &faces, interior, 1., Frame::IDENTITY)
    }

    /// One surface: dimension, pattern, average and remove-center flags, node and element counts, nodes and elements.
    pub(super) fn surface(&mut self) -> Option<FeaSurface> {
        let (dim, pattern) = (self.count()?, self.count()?);
        let (average, remove_center) = (self.count()? != 0, self.count()? != 0);
        let (nn, ne) = (self.count()?, self.count()?);
        let nodes = self.points(nn)?;
        let on = |x: &f64| *x != 0.;
        match dim {
            1 => Some(FeaSurface::Cable {
                nodes,
                segments: (self.rows::<4>(ne)?.iter())
                    .map(|r| {
                        let nodes = indices(&r[..2])?;
                        let owns = [on(&r[2]), on(&r[3])];
                        Some(CableSegment { nodes, owns })
                    })
                    .collect::<Option<_>>()?,
                pattern: *[CablePattern::Full, CablePattern::Star].get(pattern)?,
                average,
                remove_center,
            }),
            2 => Some(FeaSurface::Shell {
                nodes,
                triangles: (self.rows::<9>(ne)?.iter())
                    .map(|r| {
                        Some(ShellTriangle {
                            nodes: indices(&r[..3])?,
                            owns_node: [on(&r[3]), on(&r[4]), on(&r[5])],
                            owns_edge: [on(&r[6]), on(&r[7]), on(&r[8])],
                        })
                    })
                    .collect::<Option<_>>()?,
                pattern: *[
                    ShellPattern::Centered,
                    ShellPattern::Outward,
                    ShellPattern::Inward,
                ]
                .get(pattern)?,
                remove_center,
            }),
            _ => None,
        }
    }
}

fn indices<const N: usize>(r: &[f64]) -> Option<[usize; N]> {
    let v = r.iter().map(|&x| index(x)).collect::<Option<Vec<_>>>()?;
    v.try_into().ok()
}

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
    let head = input.get(..10)?;
    let grid = match index(head[0])? {
        0 => Grid::Cartesian,
        1 => Grid::Cylindrical,
        _ => return None,
    };
    let (n_ops, n_levels, n_shapes, n_bce, n_data) = (
        index(head[4])?,
        index(head[5])?,
        index(head[6])?,
        index(head[7])?,
        index(head[8])?,
    );
    if n_ops > MAX_OPS
        || n_levels > MAX_PIXELS
        || n_shapes > MAX_SHAPES
        || n_bce > MAX_POINTS
        || n_data > MAX_DATA
    {
        return None;
    }
    let mut p = Problem::new(grid, head[1], index(head[2])?)?;
    p.set_compiled_quirks(head[3] != 0.);
    p.set_verbose(head[9] != 0.);
    let ops_at = 10;
    let levels_at = ops_at + n_ops * OP_WIDTH;
    let shapes_at = levels_at + n_levels;
    let bce_at = shapes_at + n_shapes * SHAPE_WIDTH;
    let data_at = bce_at + 3 * n_bce;
    if input.len() != data_at + n_data {
        return None;
    }
    let mut data = Data(&input[data_at..]);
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
    let body_bce: Vec<Vec3> = input[bce_at..data_at]
        .as_chunks::<3>()
        .0
        .iter()
        .map(|r| v3(r))
        .collect();
    let mut removed = Vec::new();
    let mut system = System::new(Vec3::ZERO);
    let mut bodies = Vec::new();
    // IsFsiSolid of each FEA surface or mesh, in the order of the operations.
    let (mut fea, mut meshes) = (Vec::new(), 0);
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
            7 => {
                let heights = data.take(index(a[10])?)?;
                let spacing = p.spacing();
                let profile = |x: f64| {
                    let column = (x / spacing).round() as usize;
                    heights.get(column).copied().unwrap_or(f64::NAN)
                };
                let tank = WaveTank {
                    kind: *[WavemakerType::Piston, WavemakerType::Flap].get(index(a[0])?)?,
                    size: v3(&a[1..]),
                    pos: v3(&a[4..]),
                    depth: a[7],
                    periodic: a[8] != 0.,
                    end_wall: a[9] != 0.,
                    profile: (!heights.is_empty()).then_some(&profile),
                };
                p.construct_wave_tank(&tank, Rc::new(|_: f64| 0.)).ok()?;
            }
            8 => {
                let text = super::geometry::INPUT.with_borrow(Clone::clone);
                let text = std::str::from_utf8(&text).ok()?;
                let v: Vec<&str> = text.splitn(5, '\0').collect();
                let &[sph, points, bce, walls] = v.as_slice() else {
                    return None;
                };
                p.construct_points((sph, points), (bce, walls), v3(a), a[3] != 0.)
                    .ok()?;
            }
            9 => {
                let (reference, s0, sn) = (
                    Frame::new(v3(a), Quat::new(a[3], a[4], a[5], a[6])),
                    index(a[7])?,
                    index(a[8])?,
                );
                // The center of mass in the reference frame.
                let c = data.take(7)?;
                let com = Frame::new(v3(c), Quat::new(c[3], c[4], c[5], c[6]));
                let at = reference * com;
                let mut body = Body::new(1., at.position).ok()?;
                body.orientation = at.rotation;
                body.reference_to_com = com.inverse();
                for _ in 0..index(a[10])? {
                    p.add_body_mesh(bodies.len(), data.mesh()?);
                }
                match a[11] {
                    0. => {}
                    1. => p.set_body_grid_bce(bodies.len(), true),
                    _ => return None,
                }
                p.name_body(bodies.len(), &format!("body{}", bodies.len()));
                bodies.push(RigidBody {
                    id: system.add_body(body),
                    shapes: shapes.get(s0..s0.checked_add(sn)?)?.to_vec(),
                    check_embedded: a[9] != 0.,
                });
            }
            10 => {
                let i = p.add_fea_surface(data.surface()?, a[0] != 0.);
                fea.push(f64::from(i.is_some_and(|i| p.is_fsi_surface(i))));
            }
            11 => {
                let name = data.count()?;
                let name = data.take(name)?.iter();
                let name = name.map(|&c| u8::try_from(index(c)?).ok());
                let name = String::from_utf8(name.collect::<Option<_>>()?).ok()?;
                let mut r = Reader(data.0);
                let mesh = FeaInput::read(&mut r, [true; 2])?;
                data.0 = r.0;
                p.add_fea_mesh(&name, &mesh.mesh(), a[1] != 0., a[0] != 0.)?;
                fea.push(f64::from(p.is_fsi_mesh(meshes)));
                meshes += 1;
            }
            _ => return None,
        }
    }
    if !data.0.is_empty() {
        return None;
    }
    let mut ground = Body::new(1., Vec3::ZERO).ok()?;
    ground.fixed = true;
    let ground = system.add_body(ground);
    p.add_wavemaker(&mut system, ground, &mut bodies).ok()?;
    let list = p.place_bodies(&system, &bodies).ok()?;
    let prepared = p.prepare(&list).ok()?;
    let m = prepared.markers;
    let solids = prepared.bodies.iter().zip(&prepared.removed);
    let solids: Vec<f64> = solids
        .flat_map(|(bce, &n)| [bce.len() as f64, n as f64])
        .collect();
    let wave: Vec<f64> = p.wavemaker().map_or(Vec::new(), |w| {
        let (q, at) = (w.motor.rotation, w.motor.position);
        let v = [w.size, w.pos, at]
            .into_iter()
            .flat_map(|v| [v.x, v.y, v.z]);
        v.chain([q.w, q.x, q.y, q.z]).collect()
    });
    let [sph, bce, body] = p.initial_marker_files();
    let log = p.log().to_owned();
    let (os, ob) = p.offsets();
    let rows = m.sph.len() + m.bce.len();
    let mut out = Vec::new();
    let extra = removed.len() + solids.len() + wave.len() + fea.len();
    out.try_reserve_exact(5 + extra + 27 + 6 * rows).ok()?;
    out.extend([
        m.sph.len() as f64,
        m.bce.len() as f64,
        removed.len() as f64,
        prepared.bodies.len() as f64,
        wave.len() as f64,
    ]);
    out.extend(removed);
    out.extend(solids);
    out.extend(wave);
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
    out.extend(fea);
    TEXTS.set([log, sph, bce, body]);
    Some(out)
}

/// The text of the last [sph_problem_build]: `which` 0 is what the problem prints with
/// `SetVerbose(true)`, 1 to 3 are the files of `SaveInitialMarkers` (sph_grid.txt, bce_grid.txt,
/// body_bce.txt). It goes to the byte buffer (`mesh_text`). Returns its length, or -1.
#[no_mangle]
pub extern "C" fn sph_problem_text(which: usize) -> i32 {
    match TEXTS.with_borrow(|t| t.get(which).cloned()) {
        Some(text) => super::mesh_io::text(text),
        None => -1,
    }
}

/// `Snap2Grid` (`Problem::snap_to_grid`): index `i` of the grid point nearest to a point (m) on the
/// Cartesian grid or the `cylindrical` one, or NaN for rejected input.
#[no_mangle]
pub extern "C" fn sph_snap_to_grid(
    cylindrical: bool,
    spacing: f64,
    x: f64,
    y: f64,
    z: f64,
    i: usize,
) -> f64 {
    let grid = if cylindrical {
        Grid::Cylindrical
    } else {
        Grid::Cartesian
    };
    Problem::new(grid, spacing, 1)
        .and_then(|p| p.snap_to_grid(Vec3::new(x, y, z)))
        .and_then(|g| g.get(i).copied())
        .map_or(f64::NAN, f64::from)
}

/// Build an SPH problem from the input block (`mesh_values`): a head (grid 0 Cartesian or 1
/// cylindrical, spacing, layers, compiled quirks, operation count, gray level count, shape count,
/// body marker count, data count, verbose), operations of 13 values (0 box, 1 box container, 2 height map,
/// 3 cylinder, 4 cylindrical container, 5 computational domain, 6 body pruning with its frame and
/// the start and count of its shapes and markers, 7 wave tank with its profile length, 8 points of
/// the two files in the byte buffer (name, text, name, text, separated by NUL), 9 FSI body with the
/// start and count of its shapes, embedded check, mesh count and Cartesian BCE flag, 10 FEA surface with its
/// embedded check), the gray levels, shapes of 11 values, body markers of 3 and the data of the
/// operations 7, 9 and 10 in their order. The result block holds the SPH and boundary counts, the
/// numbers of removed counts, of FSI bodies (the wave maker last) and of wave maker values, the
/// removed counts, the markers and removed particles of each FSI body, the wave maker (size,
/// position, motor position and quaternion), the offsets, boxes, domain and boundary conditions, then i, j, k, x, y and z of each particle and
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
