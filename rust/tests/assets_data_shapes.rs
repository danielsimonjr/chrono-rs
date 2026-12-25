//! ChVisualShape properties, ChVisualShapeModelFile, ChVisualShapeLine,
//! ChVisualShapePath and ChVisualShapeTriangleMesh against
//! src/tests/rust/assets-data-shapes.sh, to the bit.
use chrono_rs::{
    assets::shape::{
        Camera, LineShape, ModelFileShape, PathShape, ShapeProperties, TriangleMeshShape,
        MAX_MATERIALS, MAX_MODIFIED_VERTICES, MAX_NAME, MAX_RENDER_POINTS,
    },
    curve::BezierCurve,
    geometry::Aabb,
    line_bezier::LineBezier,
    line_path::{LinePath, Piece},
    math::Vec3,
    rays::Material,
    surface::ConnectedAsset,
};
use std::sync::Arc;

pub const OBJ: &str =
    "v -1.5 0.25 2\nv 3 -0.75 2.5\nv 0.5 4 -1.25\nv 0.125 0.5 0.75\nf 1 2 3\nf 1 3 4\n";
pub const ASCII_STL: &str = "solid wedge\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 2 0 0\nvertex 0 3 0.5\nendloop\nendfacet\nfacet normal 0 1 0\nouter loop\nvertex 0 0 0\nvertex 0 3 0.5\nvertex -1 0 4\nendloop\nendfacet\nendsolid wedge\n";

/// The binary STL the generator writes.
pub fn binary_stl() -> Vec<u8> {
    let mut b = vec![0u8; 80];
    b.extend(2u32.to_le_bytes());
    let tri: [[f32; 12]; 2] = [
        [0., 0., 1., 0., 0., 0., 2., 0., 0., 0., 3., 0.5],
        [0., 1., 0., 0., 0., 0., 0., 3., 0.5, -1., 0.25, 4.],
    ];
    for t in tri {
        for v in t {
            b.extend(v.to_le_bytes());
        }
        b.extend([0, 0]);
    }
    b
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("assets-data-shapes.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn find(rows: &[Vec<f64>], step: f64, case: f64) -> &[f64] {
    &rows.iter().find(|r| r[0] == step && r[1] == case).unwrap()[2..]
}

fn bits(values: &[f64]) -> Vec<u64> {
    values.iter().map(|v| v.to_bits()).collect()
}

fn aabb(b: Aabb) -> Vec<f64> {
    vec![b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
}

fn vec3(v: Vec3) -> Vec<f64> {
    vec![v.x, v.y, v.z]
}

fn flag(b: bool) -> f64 {
    b as u8 as f64
}

fn red() -> Material {
    let mut m = Material::default();
    m.set_diffuse_color(Vec3::new(0.75, 0.25, 0.125)).unwrap();
    m
}

fn blue() -> Material {
    let mut m = Material::default();
    m.set_diffuse_color(Vec3::new(0.1, 0.2, 0.9)).unwrap();
    m
}

#[test]
fn shapes_match_chrono() {
    let rows = rows();
    let mut p = ShapeProperties::default();
    let state = |p: &ShapeProperties| {
        vec![
            flag(p.is_visible()),
            flag(p.is_mutable()),
            flag(p.is_double_faced()),
            p.num_materials() as f64,
        ]
    };
    assert_eq!(state(&p), find(&rows, 0., 0.));
    p.set_mutable(true);
    p.set_double_faced(true);
    p.set_visible(false);
    assert_eq!(state(&p), find(&rows, 0., 1.));
    assert_eq!(aabb(p.bounding_box()), find(&rows, 3., 0.)[2..]);

    let mut m = ShapeProperties::default();
    assert!(m.set_material(3, red()).is_none());
    assert_eq!([m.num_materials() as f64], find(&rows, 1., 0.));
    m.set_material(0, red()).unwrap();
    assert_eq!(
        vec![m.num_materials() as f64, m.material(0).unwrap().diffuse.x],
        find(&rows, 1., 1.)
    );
    let n = m.add_material(blue()).unwrap();
    assert_eq!(
        vec![n as f64, m.materials().len() as f64],
        find(&rows, 1., 2.)
    );
    assert!(m.set_material(5, blue()).is_none());
    m.set_material(0, blue()).unwrap();
    let r = find(&rows, 1., 3.);
    assert_eq!(
        bits(&[
            m.num_materials() as f64,
            m.material(0).unwrap().diffuse.z,
            m.material(1).unwrap().diffuse.z
        ]),
        bits(r)
    );
    assert!(m.material(2).is_none());

    let mut file = ModelFileShape::default();
    let r = find(&rows, 2., 0.);
    assert_eq!(file.filename().len() as f64, r[0]);
    assert_eq!(vec3(file.scale()), r[1..4]);
    assert_eq!(
        bits(&aabb(file.bounding_box(OBJ.as_bytes()))),
        bits(&r[4..])
    );
    file.set_scale_uniform(2.5).unwrap();
    let mut s = vec3(file.scale());
    file.set_scale(Vec3::new(0.5, 1.5, -2.)).unwrap();
    s.extend(vec3(file.scale()));
    assert_eq!(s, find(&rows, 2., 1.));
    let stl = binary_stl();
    for (case, name, contents) in [
        (2., "box.obj", OBJ.as_bytes()),
        (3., "wedge.stl", &stl[..]),
        (4., "box.ply", OBJ.as_bytes()),
        (5., "missing.obj", &[][..]),
    ] {
        file.set_filename(&format!("/tmp/{name}")).unwrap();
        assert_eq!(
            bits(&aabb(file.bounding_box(contents))),
            bits(find(&rows, 2., case)),
            "{name}"
        );
    }
    let named = ModelFileShape::new("meshes/wheel.obj").unwrap();
    let text = |which: f64| -> String {
        find(&rows, 6., which)
            .iter()
            .map(|&b| b as u8 as char)
            .collect()
    };
    assert_eq!(named.filename(), text(0.));

    let mut line = LineShape::default();
    let r = find(&rows, 3., 0.);
    assert_eq!(
        vec![line.num_render_points() as f64, line.thickness()],
        r[..2]
    );
    assert_eq!(aabb(line.bounding_box()), r[2..]);
    line.set_num_render_points(64).unwrap();
    line.set_thickness(2.5).unwrap();
    line.set_name("guide rail").unwrap();
    let v = Vec3::new;
    let curve = BezierCurve::with_controls(
        vec![
            [v(0., 0., 0.), v(-1., -1., -1.), v(1., 1., 1.)],
            [v(4., -1., 2.), v(3., -2., 1.), v(9., 9., 9.)],
            [v(-3., 6., 0.5), v(-3., 5., 0.), v(-2., 7., 1.)],
        ],
        false,
    )
    .unwrap();
    line.set_line_geometry(LineBezier::new(curve).into());
    let mut got = vec![line.num_render_points() as f64, line.thickness()];
    got.extend(aabb(line.bounding_box()));
    assert_eq!(got, find(&rows, 3., 1.));
    let segment = Piece::Segment {
        start: Vec3::new(1., 2., 3.),
        end: Vec3::new(4., 5., 6.),
    };
    line.set_line_geometry(segment.into());
    assert_eq!(aabb(line.bounding_box()), find(&rows, 3., 2.));
    assert!(line
        .line_geometry()
        .unwrap()
        .line()
        .unwrap()
        .evaluate(0.5)
        .is_some());
    assert_eq!(line.name(), text(1.));

    let mut path = PathShape::default();
    let r = find(&rows, 4., 0.);
    assert_eq!(
        vec![path.num_render_points() as f64, path.thickness()],
        r[..2]
    );
    assert_eq!(aabb(path.bounding_box()), r[2..]);
    assert!(path.path_geometry().is_none());
    let segment = Piece::Segment {
        start: Vec3::new(0., 0., 0.),
        end: Vec3::new(1., 2., 2.),
    };
    let geometry = Arc::new(LinePath::new(vec![(segment, 1.)], false).unwrap());
    path.set_path_geometry(geometry.clone());
    assert!(Arc::ptr_eq(path.path_geometry().unwrap(), &geometry));
    assert_eq!(aabb(path.bounding_box()), r[2..]);
    path.set_num_render_points(17).unwrap();
    path.set_thickness(0.25).unwrap();
    assert_eq!(
        vec![path.num_render_points() as f64, path.thickness()],
        find(&rows, 4., 1.)
    );

    let mut mesh = TriangleMeshShape::default();
    let state = |m: &TriangleMeshShape| {
        let mut v = vec![
            flag(m.is_wireframe()),
            flag(m.is_backface_cull()),
            flag(m.is_fixed_connectivity()),
            m.modified_vertices().len() as f64,
        ];
        v.extend(vec3(m.scale()));
        v.extend(aabb(m.bounding_box()));
        v.extend(m.modified_vertices().iter().map(|&i| i as f64));
        v
    };
    assert_eq!(bits(&state(&mesh)), bits(find(&rows, 5., 0.)));
    mesh.set_mesh(Arc::new(
        ConnectedAsset::from_obj(OBJ, false, false).unwrap(),
    ));
    mesh.set_wireframe(true);
    mesh.set_backface_cull(true);
    mesh.set_fixed_connectivity();
    mesh.set_modified_vertices(&[3, 0, 2]).unwrap();
    mesh.set_scale(Vec3::new(2., 3., 4.)).unwrap();
    mesh.set_name("hull").unwrap();
    assert_eq!(bits(&state(&mesh)), bits(find(&rows, 5., 1.)));
    assert_eq!(mesh.name(), text(2.));

    let mut cam = Camera::default();
    let camera = |c: &Camera| {
        let mut v = vec3(c.position());
        v.extend(vec3(c.aim_point()));
        v.extend(vec3(c.up_vector()));
        v.extend([c.angle(), c.fov(), c.hv_ratio(), flag(c.is_orthographic())]);
        v
    };
    assert_eq!(bits(&camera(&cam)), bits(find(&rows, 7., 0.)));
    cam.set_position(Vec3::new(3., -2., 7.5)).unwrap();
    cam.set_aim_point(Vec3::new(0.5, 0.25, -1.)).unwrap();
    cam.set_up_vector(Vec3::new(0.3, 2., -0.4)).unwrap();
    cam.set_angle(35.).unwrap();
    cam.set_fov(1.25).unwrap();
    cam.set_hv_ratio(16. / 9.).unwrap();
    cam.set_orthographic(true);
    cam.update();
    assert_eq!(bits(&camera(&cam)), bits(find(&rows, 7., 1.)));
    cam.set_up_vector(Vec3::new(0., 0., 0.)).unwrap();
    assert_eq!(bits(&camera(&cam)), bits(find(&rows, 7., 2.)));
    let before = cam;
    assert!(cam.set_position(Vec3::new(f64::NAN, 0., 0.)).is_none());
    assert!(cam
        .set_up_vector(Vec3::new(f64::INFINITY, 0., 0.))
        .is_none());
    assert!(
        cam.set_fov(f64::NAN).is_none()
            && cam.set_angle(f64::INFINITY).is_none()
            && cam.set_hv_ratio(f64::NAN).is_none()
    );
    assert_eq!(cam, before);
    assert_eq!(mesh.mesh().unwrap().mesh.vertices().len(), 4);
}

#[test]
fn rejected_input_keeps_state() {
    let mut p = ShapeProperties::default();
    for _ in 0..MAX_MATERIALS {
        p.add_material(Material::default()).unwrap();
    }
    assert!(p.add_material(Material::default()).is_none());
    assert_eq!(p.num_materials(), MAX_MATERIALS);
    let mut file = ModelFileShape::new("a.obj").unwrap();
    assert!(file.set_filename(&"x".repeat(MAX_NAME + 1)).is_none());
    assert!(file.set_scale(Vec3::new(f64::NAN, 1., 1.)).is_none());
    assert_eq!(
        (file.filename(), file.scale()),
        ("a.obj", Vec3::new(1., 1., 1.))
    );
    file.set_filename(&"x".repeat(MAX_NAME)).unwrap();
    let mut line = LineShape::default();
    assert!(line.set_num_render_points(MAX_RENDER_POINTS + 1).is_none());
    assert!(line.set_thickness(f64::INFINITY).is_none());
    assert!(line.set_name("a\0b").is_none());
    assert_eq!(
        (line.num_render_points(), line.thickness(), line.name()),
        (200, 10., "")
    );
    let mut mesh = TriangleMeshShape::default();
    assert!(mesh
        .set_modified_vertices(&vec![0; MAX_MODIFIED_VERTICES + 1])
        .is_none());
    assert!(mesh.modified_vertices().is_empty());
    // The C++ STL reader takes every file as binary, so an ASCII STL gives
    // the empty box there; the port reads it.
    let ascii = ModelFileShape::new("w.stl").unwrap();
    let b = ascii.bounding_box(ASCII_STL.as_bytes());
    assert_eq!(aabb(b), [-1., 0., 0., 2., 3., 4.]);
    // The compiled C++ reads it as binary and returns the empty box.
    assert_eq!(
        bits(&aabb(ascii.bounding_box_compiled(ASCII_STL.as_bytes()))),
        bits(find(&rows(), 2., 6.))
    );
    assert_eq!(
        aabb(ascii.bounding_box_compiled(&binary_stl())),
        aabb(ascii.bounding_box(&binary_stl()))
    );
    // A missing STL file (no contents): ChTriangleMeshConnected::LoadSTLMesh
    // passes the null FILE of fopen to loadstl and the C++ process crashes;
    // CreateFromSTLFile documents an empty result, so both forms give the
    // empty box of the missing OBJ file (row 2,5).
    let missing = ModelFileShape::new("missing.stl").unwrap();
    for b in [
        missing.bounding_box(&[]),
        missing.bounding_box_compiled(&[]),
    ] {
        assert_eq!(bits(&aabb(b)), bits(find(&rows(), 2., 5.)));
    }
}
