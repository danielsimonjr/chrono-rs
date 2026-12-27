//! Replay of tests/vsg-builder.csv (src/tests/rust/vsg-builder.sh): the draws that the real ShapeBuilder of
//! ChShapeBuilderVSG.cpp makes, against [Scene] and `render::builder`.
//!
//! Tolerance, declared before the comparison: 1e-6 for positions, normals, texture coordinates and colors, which
//! are single-precision numbers of size 1 in both; indices and counts exactly.
use chrono_rs::{
    color::Color,
    line_path::{LinePath, Piece},
    math::{Frame, Quat, Vec3},
    nurbs_surface::NurbsSurface,
    render::{
        builder::{self, Painted},
        model::Shape,
        scene::{Scene, VERTEX_FLOATS},
        shapes::{self, DIVISIONS},
    },
    surface::{ConnectedAsset, TriangleMesh},
};

const TOL: f32 = 1e-6;
const BASE: Color = Color {
    r: 0.3,
    g: 0.6,
    b: 0.9,
};

fn rows(kind: f32, case: usize, draw: usize) -> Vec<Vec<f32>> {
    include_str!("vsg-builder.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect::<Vec<_>>())
        .filter(|r| r[0] == kind && r[1] == case as f32 && r[2] == draw as f32)
        .map(|r| r[3..].to_vec())
        .collect()
}

fn draws(case: usize) -> usize {
    let row = format!("0,{case},");
    let text = include_str!("vsg-builder.csv").lines();
    text.filter_map(|l| l.strip_prefix(&row))
        .map(|n| n.parse::<usize>().unwrap())
        .sum()
}

fn close(a: &[f32], b: &[f32], what: &str) {
    assert_eq!(a.len(), b.len(), "{what}");
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() <= TOL, "{what}: {a:?} against {b:?}");
    }
}

/// Compare mesh `id` of a scene with draw `draw` of a case that keeps every `skip`-th vertex and triangle.
fn mesh(scene: &Scene, id: usize, case: usize, draw: usize, skip: usize) {
    let what = format!("case {case} draw {draw}");
    let vertices = scene.vertices().as_chunks::<VERTEX_FLOATS>().0;
    let [vertex, index] = scene.mesh_ranges(id).unwrap();
    let base = vertex.start as u32;
    let (vertices, indices) = (&vertices[vertex], &scene.indices()[index]);
    let sizes = [vertices.len() as f32, indices.len() as f32];
    assert_eq!(rows(5., case, draw), [sizes], "{what}");
    let expected = rows(1., case, draw);
    assert_eq!(expected.len(), vertices.len().div_ceil(skip), "{what}");
    for (v, e) in vertices.iter().step_by(skip).zip(&expected) {
        close(v, e, &what);
    }
    let expected = rows(2., case, draw);
    let triangles = indices.as_chunks::<3>().0;
    assert_eq!(expected.len(), triangles.len().div_ceil(skip), "{what}");
    for (t, e) in triangles.iter().step_by(skip).zip(&expected) {
        assert_eq!(t.map(|i| (i - base) as f32), e[..], "{what}");
    }
}

/// Compare segments with a line draw, a list or a strip of points with colors.
fn lines(points: &[[Vec3; 2]], colors: &[[Color; 2]], case: usize) {
    let what = format!("case {case}");
    let expected = rows(3., case, 0);
    let strip = rows(4., case, 0)[0][0] == 1.;
    let step = if strip { 1 } else { 2 };
    assert_eq!(points.len(), (expected.len() - 1).div_ceil(step), "{what}");
    for (i, (p, c)) in points.iter().zip(colors).enumerate() {
        for j in 0..2 {
            let (p, c) = (p[j], c[j]);
            let v = [p.x as f32, p.y as f32, p.z as f32, c.r, c.g, c.b];
            close(&v, &expected[step * i + j], &what);
        }
    }
}

/// The folded patch of the generator, with the channels that `parts` selects.
fn patch(parts: u32) -> ConnectedAsset {
    let v = Vec3::new;
    let some = |rows: [[usize; 3]; 2]| rows.map(|r| r.map(Some)).to_vec();
    let vertices = vec![Vec3::ZERO, v(1., 0., 0.25), Vec3::Y, v(1., 1., 0.75)];
    let mesh = TriangleMesh::new(vertices, vec![[0, 1, 2], [1, 3, 2]]).unwrap();
    let mut a = ConnectedAsset::from_mesh(mesh);
    if parts & 1 != 0 {
        a.normals = vec![Vec3::Z, Vec3::Y, Vec3::X, v(0., 0.6, 0.8)];
    }
    if parts & 2 != 0 {
        a.normal_indices = some([[3, 1, 0], [2, 2, 1]]);
    }
    if parts & 4 != 0 {
        a.uv = vec![[0., 0.125], [1., 0.25], [0.5, 0.75], [-1., 2.]];
    }
    if parts & 8 != 0 {
        a.uv_indices = some([[2, 0, 1], [3, 1, 0]]);
    }
    if parts & 16 != 0 {
        a.colors = vec![[1., 0., 0.], [0., 0.5, 0.], [0., 0., 0.25], [0.1, 0.2, 0.3]];
    }
    if parts & 32 != 0 {
        a.color_indices = some([[1, 1, 0], [3, 2, 0]]);
    }
    if parts & 64 != 0 {
        a.material_indices = vec![1, 0];
    }
    a
}

#[test]
fn primitives_match_the_builder() {
    let mut scene = Scene::default();
    let cases = [
        Shape::Box(Vec3::splat(2.)),
        Shape::Die(Vec3::splat(2.)),
        Shape::Sphere(1.),
        Shape::Cylinder {
            radius: 1.,
            height: 1.,
        },
        Shape::Capsule {
            radius: 1.,
            height: 2.,
        },
        Shape::Cone {
            radius: 1.,
            height: 1.,
        },
        Shape::RoundedBox {
            lengths: Vec3::new(2., 1., 0.5),
            radius: 0.125,
        },
        Shape::RoundedCylinder {
            radius: 0.75,
            height: 2.,
            rim: 0.25,
        },
    ];
    // ShapeBuilder(options) uses 24 divisions, as DIVISIONS; cases 80 to 87 have 10.
    for first in [0, 80] {
        for (case, &shape) in cases.iter().enumerate() {
            let object = scene.shape(shape, 0).unwrap();
            mesh(&scene, object.mesh, first + case, 0, 13);
            assert_eq!(draws(first + case), 1);
        }
        assert!(scene.set_divisions(10));
    }
    let same = scene.shape(cases[2], 0).unwrap().mesh;
    for refused in [0, 3, 257, usize::MAX] {
        assert!(!scene.set_divisions(refused));
    }
    assert_eq!(scene.shape(cases[2], 0).unwrap().mesh, same);
    assert_eq!(shapes::unit_sphere(DIVISIONS).positions.len(), 25 * 13);
}

#[test]
fn surfaces_match_the_builder() {
    let v = Vec3::new;
    let points = vec![
        v(0., 0., 0.),
        v(0., 1., 0.25),
        v(1., 0., 0.5),
        v(1., 1.5, 1.),
        v(2., 0.25, 0.),
        v(2.5, 1., -0.5),
    ];
    let surface = NurbsSurface::new([2, 1], [3, 2], points, [None, None], None).unwrap();
    let mut scene = Scene::default();
    for (case, resolution) in [(10, [1, 1]), (11, [3, 2])] {
        let id = scene.add_surface(&surface, resolution).unwrap();
        mesh(&scene, id, case, 0, 1);
    }
    let before = (scene.vertices().to_vec(), scene.indices().to_vec());
    for resolution in [[0, 1], [1, 0], [1 << 20, 1 << 20], [usize::MAX, 1]] {
        assert_eq!(scene.add_surface(&surface, resolution), None);
    }
    assert_eq!(
        (scene.vertices(), scene.indices()),
        (&before.0[..], &before.1[..])
    );
}

#[test]
fn triangle_meshes_match_the_builder() {
    let mut scene = Scene::default();
    let mut add = |m: Painted, case, draw| {
        let id = scene.add_geometry(&m.geometry, &m.colors).unwrap();
        mesh(&scene, id, case, draw, 1);
    };
    for (case, parts) in [(20, 0), (21, 63), (22, 21), (23, 55)] {
        add(builder::color_soup(&patch(parts), BASE).unwrap(), case, 0);
    }
    for (case, parts) in [(30, 0), (31, 21), (32, 63)] {
        add(builder::color_smooth(&patch(parts), BASE).unwrap(), case, 0);
    }
    let one = [1., 1.];
    let scales = [vec![[2., 3.]], vec![[2., 3.]], vec![[2., 3.], one, one]];
    for ((case, parts), scales) in [(40, 4), (41, 15), (42, 79)].into_iter().zip(scales) {
        let meshes = builder::material_meshes(&patch(parts), &scales).unwrap();
        assert_eq!(meshes.len(), draws(case));
        for (draw, m) in meshes.into_iter().enumerate() {
            add(m, case, draw);
        }
    }
}

/// The plain soup of a mesh is the colored soup without attributes, in white.
#[test]
fn soup_and_mesh_buffers_match_the_builder() {
    let asset = patch(0);
    let mut scene = Scene::default();
    let id = scene.add_soup(&asset.mesh).unwrap();
    let painted = builder::color_soup(&asset, Color::new(1., 1., 1.)).unwrap();
    let same = scene
        .add_geometry(&painted.geometry, &painted.colors)
        .unwrap();
    let range = |i: usize| scene.mesh_ranges(i).unwrap()[0].clone();
    let vertices = scene.vertices().as_chunks::<VERTEX_FLOATS>().0;
    assert_eq!(vertices[range(id)], vertices[range(same)]);
    // The attributes that VisualModel::mesh_buffers prepares: a color for each vertex.
    let buffers = chrono_rs::assets::MeshBuffers {
        positions: painted.geometry.positions.clone(),
        normals: painted.geometry.normals.clone(),
        colors: vec![[0.3, 0.6, 0.9, 1.]; 6],
    };
    let id = scene.add_mesh_buffers(&buffers).unwrap();
    mesh(&scene, id, 20, 0, 1);
}

#[test]
fn symbols_and_lines_match_the_builder() {
    let rgb = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|[r, g, b]| Color::new(r, g, b));
    let own = [[0.2, 0.4, 0.8], [1., 1., 1.], [0.9, 0.3, 0.3]].map(|[r, g, b]| Color::new(r, g, b));
    for (case, darkness, colors) in [(50, 1., rgb), (51, 0.5, rgb), (52, 0.75, own)] {
        let colors = builder::axis_colors(darkness, colors).unwrap();
        lines(&shapes::unit_axes(), &colors, case);
    }
    let segment = Piece::Segment {
        start: Vec3::new(1., 2., 3.),
        end: Vec3::new(-1., 0.5, 4.),
    };
    let arc = Piece::Arc {
        origin: Frame::new(Vec3::new(0.5, 0., 0.), Quat::IDENTITY),
        radius: 2.,
        angle1: 0.25,
        angle2: 1.75,
        counterclockwise: false,
    };
    let single = LinePath::new(vec![(arc, 1.)], false).unwrap();
    let path = LinePath::new(vec![(segment, 1.), (arc, 2.5)], false).unwrap();
    let mut scene = Scene::default();
    let ids = [
        (60, 7, scene.add_line(&single, 7, BASE).unwrap()),
        (61, 8, scene.add_line(&path, 8, BASE).unwrap()),
        (62, 11, scene.add_path(&path, 11, BASE).unwrap()),
    ];
    let vertices = scene.vertices().as_chunks::<VERTEX_FLOATS>().0;
    for (case, count, id) in ids {
        let expected = rows(3., case, 0);
        assert_eq!(expected.len(), count);
        // Four corners for each segment: twice the start, twice the end.
        let corners = &vertices[scene.mesh_ranges(id).unwrap()[0].clone()];
        assert_eq!(corners.len(), 4 * (count - 1));
        for (k, quad) in corners.as_chunks::<4>().0.iter().enumerate() {
            for (corner, e) in [(quad[0], &expected[k]), (quad[2], &expected[k + 1])] {
                close(&corner[..3], &e[..3], &format!("case {case} segment {k}"));
                close(&corner[8..11], &e[3..], &format!("case {case} color {k}"));
            }
        }
    }
    let same = |n: usize| vec![[BASE; 2]; n];
    lines(&shapes::unit_segment(), &same(1), 70);
    lines(&shapes::unit_spring(9, 2.25), &same(8), 71);
    let grid = shapes::grid([0.5, 0.25], [5, 4]).unwrap();
    lines(&grid, &same(grid.len()), 72);
}

#[test]
fn refused_input() {
    let white = Color::new(1., 1., 1.);
    let mut bad = patch(63);
    bad.normal_indices[1][2] = Some(9);
    assert_eq!(builder::color_soup(&bad, white), None);
    assert_eq!(builder::color_smooth(&bad, white), None);
    assert_eq!(builder::material_meshes(&bad, &[[1.; 2]]), None);
    let mut open = patch(63);
    open.uv_indices[0][1] = None;
    assert_eq!(builder::color_soup(&open, white), None);
    let good = patch(64);
    assert_eq!(builder::material_meshes(&good, &[]), None);
    assert_eq!(builder::material_meshes(&good, &[[f64::NAN, 1.]; 2]), None);
    assert_eq!(builder::material_meshes(&good, &[[1e300, 1.]; 2]), None);
    let many = vec![[1.; 2]; builder::MAX_MATERIALS + 1];
    assert_eq!(builder::material_meshes(&good, &many), None);
    assert!(builder::material_meshes(&good, &many[1..]).is_some());
    // The largest mesh, and one face more.
    let faces = |n: usize| {
        let vertices = vec![Vec3::ZERO, Vec3::X, Vec3::Y];
        ConnectedAsset::from_mesh(TriangleMesh::new(vertices, vec![[0, 1, 2]; n]).unwrap())
    };
    let (full, above) = (faces(builder::MAX_FACES), faces(builder::MAX_FACES + 1));
    let soup = builder::color_soup(&full, white).unwrap();
    assert_eq!(soup.geometry.positions.len(), 3 * builder::MAX_FACES);
    assert!(builder::color_smooth(&full, white).is_some());
    assert!(builder::material_meshes(&full, &[[1.; 2]]).is_some());
    assert_eq!(builder::color_soup(&above, white), None);
    assert_eq!(builder::color_smooth(&above, white), None);
    assert_eq!(builder::material_meshes(&above, &[[1.; 2]]), None);
    // Two materials need material indices, which the C++ only asserts.
    assert_eq!(builder::material_meshes(&patch(0), &[[1.; 2]; 2]), None);
    // An unassigned face is left out.
    let mut part = patch(64);
    part.material_indices = vec![-1, 0];
    let meshes = builder::material_meshes(&part, &[[1.; 2]]).unwrap();
    assert_eq!(meshes[0].geometry.positions.len(), 3);
    for darkness in [-0.1, 1.1, f32::NAN] {
        assert_eq!(builder::axis_colors(darkness, [white; 3]), None);
    }
    let red = Color::new(1.5, 0., 0.);
    assert_eq!(builder::axis_colors(1., [red; 3]), None);
}
