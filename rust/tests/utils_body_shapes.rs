//! utils::ChBodyGeometry, utils::ChTSDAGeometry and the creators of ChUtilsCreators.h against
//! utils-body-geometry.csv and utils-creators.csv from src/tests/rust/utils-body-shapes.sh.
use chrono_rs::{
    assets::{
        point_point::PointPointKind,
        shape::{ShapeLine, TriangleMeshShape},
        Material,
    },
    collision::{shape::ShapeGeometry, HacdParameters},
    color::Color,
    geometry::{AnyGeometry, Cone, Cuboid, Cylinder, Sphere},
    line_path::Piece,
    line_poly::LinePoly,
    math::{Frame, Quat, Vec3},
    physics::contact_material::{ContactMaterial, ContactMaterialData, ContactMethod},
    render::model::Shape,
    surface::{ConnectedAsset, TriangleMesh},
    utils::{
        body_geometry::{
            BodyGeometry, BoxShape, ConeShape, ConvexHullsShape, CylinderShape, DefaultColors,
            LineShape, SegmentShape, SphereShape, SpringShape, TrimeshShape, TsdaGeometry,
            VisualizationType,
        },
        creators::{
            load_convex_hulls, load_convex_mesh, BoxContainer, CreatedBody, CylindricalContainer,
            DEFAULT_VISUAL, FINE,
        },
        BodyShapes, VisualGeometry, VisualShape,
    },
};
use std::sync::Arc;

const OBJ: &str = include_str!("utils-body-shapes.obj");
const FILE: &str = "utils-body-shapes.obj";
/// Largest error 4.11e-15 relative to max(1, |C++|).
const TOLERANCE: f64 = 1e-14;

struct Values<'a>(&'a [f64]);

impl Values<'_> {
    fn n(&mut self) -> f64 {
        let x = self.0[0];
        self.0 = &self.0[1..];
        x
    }
    fn i(&mut self) -> i32 {
        self.n() as i32
    }
    fn u(&mut self) -> usize {
        self.n() as usize
    }
    fn flag(&mut self) -> bool {
        self.n() != 0.
    }
    fn v(&mut self) -> Vec3 {
        Vec3::new(self.n(), self.n(), self.n())
    }
    fn q(&mut self) -> Quat {
        Quat::new(self.n(), self.n(), self.n(), self.n())
    }
    fn frame(&mut self) -> Frame {
        Frame::new(self.v(), self.q())
    }
    fn rgb(&mut self) -> [f32; 3] {
        [self.n() as f32, self.n() as f32, self.n() as f32]
    }
    fn color(&mut self) -> Option<[f32; 3]> {
        Some(self.rgb()).filter(|c| *c != [-1.; 3])
    }
    fn list<T>(&mut self, f: impl Fn(&mut Self) -> T) -> Vec<T> {
        (0..self.u()).map(|_| f(self)).collect()
    }
    fn mesh(&mut self) -> TrimeshShape {
        let (frame, point, scale) = (self.frame(), self.v(), self.n());
        let (radius, material, color) = (self.n(), self.i(), self.color());
        let is_mutable = self.flag();
        let (nv, nf) = (self.u(), self.u());
        let vertices = (0..nv).map(|_| self.v()).collect();
        let faces = (0..nf).map(|_| [self.u(), self.u(), self.u()]).collect();
        let mesh = ConnectedAsset::from_mesh(TriangleMesh::new(vertices, faces).unwrap());
        let (pos, rot) = (frame.position, frame.rotation);
        let shape = TrimeshShape::new(pos, rot, &mesh, point, scale, radius, material).unwrap();
        TrimeshShape {
            color,
            is_mutable,
            ..shape
        }
    }
    fn geometry(&mut self) -> BodyGeometry {
        let has_file = self.flag();
        let colors = DefaultColors {
            boxes: self.rgb(),
            spheres: self.rgb(),
            cylinders: self.rgb(),
            cones: self.rgb(),
            meshes: self.rgb(),
        };
        let cuboid = |r: &mut Self| {
            let mut b = BoxShape::new(r.v(), r.q(), r.v(), r.i());
            b.color = r.color();
            b
        };
        let sphere = |r: &mut Self| {
            let mut b = SphereShape::new(r.v(), r.n(), r.i());
            b.color = r.color();
            b
        };
        let cylinder = |r: &mut Self| {
            let mut b = CylinderShape::new(r.v(), r.q(), r.n(), r.n(), r.i());
            b.color = r.color();
            b
        };
        let cone = |r: &mut Self| {
            let mut b = ConeShape::new(r.v(), r.q(), r.n(), r.n(), r.i());
            b.color = r.color();
            b
        };
        BodyGeometry {
            vis_model_file: has_file.then(|| FILE.into()),
            colors,
            materials: self.list(material_data),
            coll_boxes: self.list(cuboid),
            coll_spheres: self.list(sphere),
            coll_cylinders: self.list(cylinder),
            coll_cones: self.list(cone),
            coll_meshes: self.list(Self::mesh),
            coll_hulls: self.list(|r| ConvexHullsShape {
                material: r.i(),
                is_mutable: r.flag(),
                hulls: r.list(|r| r.list(Self::v)),
            }),
            vis_boxes: self.list(cuboid),
            vis_spheres: self.list(sphere),
            vis_cylinders: self.list(cylinder),
            vis_cones: self.list(cone),
            vis_meshes: self.list(Self::mesh),
            vis_lines: self.list(|r| {
                let (pos, rot, points) = (r.v(), r.q(), r.list(Self::v));
                LineShape::new(pos, rot, line(points))
            }),
        }
    }
}

fn line(points: Vec<Vec3>) -> ShapeLine {
    let line = match points[..] {
        [start, end] => AnyGeometry::Piece(Piece::Segment { start, end }, false),
        _ => AnyGeometry::Poly(LinePoly::new(points, false).unwrap()),
    };
    ShapeLine::new(line).unwrap()
}

fn material_data(r: &mut Values) -> ContactMaterialData {
    let mut f = || r.n() as f32;
    ContactMaterialData {
        mu: f(),
        cr: f(),
        young: f(),
        poisson: f(),
        kn: f(),
        gn: f(),
        kt: f(),
        gt: f(),
    }
}

/// The material of every creator case.
const DATA: ContactMaterialData = ContactMaterialData {
    mu: 0.45,
    cr: 0.2,
    young: 3e6,
    poisson: 0.25,
    kn: 1e5,
    gn: 30.,
    kt: 5e4,
    gt: 10.,
};

fn rows(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

#[derive(Default)]
struct Dump(Vec<f64>);

impl Dump {
    fn v(&mut self, v: Vec3) {
        self.0.extend([v.x, v.y, v.z]);
    }
    fn frame(&mut self, f: Frame) {
        self.v(f.position);
        let q = f.rotation;
        self.0.extend([q.w, q.x, q.y, q.z]);
    }
    fn flag(&mut self, x: bool) {
        self.0.push(f64::from(u8::from(x)));
    }
    fn name(&mut self, name: &str) {
        self.0.push(name.len() as f64);
        self.0.extend(name.bytes().map(f64::from));
    }
    fn corners(&mut self, mesh: &TriangleMesh) {
        self.0.push(mesh.faces().len() as f64);
        for &i in mesh.faces().iter().flatten() {
            self.v(mesh.vertices()[i]);
        }
    }
    fn f32s(&mut self, x: &[f32]) {
        self.0.extend(x.iter().map(|&x| f64::from(x)));
    }
}

fn mesh_of(v: &VisualShape) -> Option<&TriangleMeshShape> {
    match &v.geometry {
        VisualGeometry::Mesh(m) => Some(m),
        _ => None,
    }
}

fn visuals(case: f64, body: f64, list: &[VisualShape], out: &mut Vec<Vec<f64>>) {
    let mut lines = 0.;
    for v in list {
        let mut d = Dump::default();
        let (code, name, sizes) = match &v.geometry {
            VisualGeometry::Primitive(shape) => match *shape {
                Shape::Sphere(r) => (0., "SPHERE", vec![r]),
                Shape::Box(l) => (1., "BOX", vec![l.x, l.y, l.z]),
                Shape::Cylinder { radius, height } => (2., "CYLINDER", vec![radius, height]),
                Shape::Cone { radius, height } => (3., "CONE", vec![radius, height]),
                Shape::Ellipsoid(l) => (4., "ELLIPSOID", vec![l.x, l.y, l.z]),
                Shape::Capsule { radius, height } => (5., "CAPSULE", vec![radius, height]),
                Shape::RoundedBox { lengths: l, radius } => {
                    (6., "ROUNDEDBOX", vec![l.x, l.y, l.z, radius])
                }
                Shape::RoundedCylinder {
                    radius,
                    height,
                    rim,
                } => (7., "ROUNDEDCYL", vec![radius, height, rim]),
                _ => unreachable!(),
            },
            VisualGeometry::Mesh(m) => {
                let mut d = Dump::default();
                d.corners(&m.mesh().unwrap().mesh);
                (8., "TRIANGLEMESH", d.0)
            }
            VisualGeometry::Line(_) => {
                lines += 1.;
                (9., "LINE", vec![lines - 1.])
            }
            VisualGeometry::PointPoint(p) => match p.kind() {
                PointPointKind::Segment => (10., "LINE", vec![]),
                PointPointKind::Spring {
                    radius,
                    resolution,
                    turns,
                    ..
                } => (11., "LINE", vec![radius, resolution as f64, turns]),
            },
        };
        assert_eq!(v.geometry.type_name(), name);
        d.0.extend([4., case, body, 1., code]);
        d.flag(mesh_of(v).is_some_and(|m| m.properties.is_mutable()));
        d.frame(v.frame);
        d.flag(v.material.is_some());
        let m = v.material.map_or([-1., -1., -1., 1.], |m| {
            let c = m.diffuse;
            [c.r, c.g, c.b, m.opacity]
        });
        d.f32s(&m);
        d.flag(v.wireframe);
        d.name(mesh_of(v).map_or("", |m| m.name()));
        d.0.extend(sizes);
        out.push(d.0);
    }
}

fn dump(case: f64, bodies: &[CreatedBody]) -> Vec<Vec<f64>> {
    let mut out = Vec::new();
    for (k, b) in bodies.iter().enumerate() {
        let k = k as f64;
        let model = &b.shapes.collision;
        let mut d = Dump(vec![3., case, k]);
        d.name(&b.name);
        d.frame(b.frame);
        d.0.push(b.mass);
        d.0.extend(b.inertia.matrix().iter().flatten());
        d.flag(b.fixed);
        d.flag(b.collide);
        d.0.push(f64::from(model.family()));
        d.f32s(&[model.envelope()]);
        let count = [model.num_shapes(), b.shapes.visuals.len()];
        d.0.extend(count.map(|n| n as f64));
        out.push(d.0);
        for s in model.shape_instances() {
            let mut d = Dump(vec![4., case, k, 0., f64::from(s.shape.kind().code())]);
            d.flag(s.shape.is_mutable());
            d.frame(s.frame);
            let (method, f, rest) = match s.shape.material().unwrap() {
                ContactMaterial::Nsc(m) => (0., m.friction, [0.; 6]),
                ContactMaterial::Smc(m) => {
                    let rest = [m.young_modulus, m.poisson_ratio, m.kn, m.gn, m.kt, m.gt];
                    (1., m.friction, rest)
                }
            };
            d.f32s(&[method, f.static_friction, f.sliding_friction, f.restitution]);
            d.f32s(&rest);
            match s.shape.geometry() {
                ShapeGeometry::ConvexHull(points) => {
                    d.0.push(points.len() as f64);
                    points.iter().for_each(|&p| d.v(p));
                }
                ShapeGeometry::TriangleMesh { mesh, radius, .. } => {
                    d.0.push(*radius);
                    d.corners(mesh.as_ref().unwrap());
                }
                _ => {
                    if let Some(l) = s.shape.lengths() {
                        d.v(l);
                    }
                    d.0.extend(s.shape.radius());
                    d.0.extend(s.shape.height());
                    d.0.extend(s.shape.sweep_radius());
                }
            }
            out.push(d.0);
        }
        visuals(case, k, &b.shapes.visuals, &mut out);
    }
    out
}

/// Compare the rows and return the largest error relative to max(1, |C++|).
fn compare(actual: &[Vec<f64>], expected: &[Vec<f64>]) -> f64 {
    let mut worst = 0f64;
    assert_eq!(
        actual.len(),
        expected.len(),
        "case {:?}",
        expected.first().map(|r| r[1])
    );
    for (a, e) in actual.iter().zip(expected) {
        assert_eq!(a.len(), e.len(), "{a:?}\n{e:?}");
        for (a, e) in a.iter().zip(e) {
            let error = (a - e).abs() / e.abs().max(1.);
            assert!(error <= TOLERANCE, "{a} {e} in case {}", expected[0][1]);
            worst = worst.max(error);
        }
    }
    worst
}

fn asset() -> Arc<ConnectedAsset> {
    Arc::new(ConnectedAsset::from_obj(OBJ, true, true).unwrap())
}

/// The numbers of a geometry in the layout of the rows, for Combine.
fn numbers(g: &BodyGeometry) -> Vec<f64> {
    let mut d = Dump::default();
    d.flag(g.has_visualization_mesh());
    let c = &g.colors;
    for c in [c.boxes, c.spheres, c.cylinders, c.cones, c.meshes] {
        d.f32s(&c);
    }
    d.0.push(g.materials.len() as f64);
    for m in &g.materials {
        d.f32s(&[m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt]);
    }
    for list in [
        (
            &g.coll_boxes,
            &g.coll_spheres,
            &g.coll_cylinders,
            &g.coll_cones,
            &g.coll_meshes,
        ),
        (
            &g.vis_boxes,
            &g.vis_spheres,
            &g.vis_cylinders,
            &g.vis_cones,
            &g.vis_meshes,
        ),
    ] {
        let (boxes, spheres, cylinders, cones, meshes) = list;
        let color = |d: &mut Dump, c: Option<[f32; 3]>| d.f32s(&c.unwrap_or([-1.; 3]));
        d.0.push(boxes.len() as f64);
        for b in boxes {
            d.frame(Frame::new(b.pos, b.rot));
            d.v(b.dims);
            d.0.push(f64::from(b.material));
            color(&mut d, b.color);
        }
        d.0.push(spheres.len() as f64);
        for s in spheres {
            d.v(s.pos);
            d.0.extend([s.radius, f64::from(s.material)]);
            color(&mut d, s.color);
        }
        d.0.push(cylinders.len() as f64);
        for c in cylinders {
            d.frame(Frame::new(c.pos, c.rot));
            d.0.extend([c.radius, c.length, f64::from(c.material)]);
            color(&mut d, c.color);
        }
        d.0.push(cones.len() as f64);
        for c in cones {
            d.frame(Frame::new(c.pos, c.rot));
            d.0.extend([c.radius, c.length, f64::from(c.material)]);
            color(&mut d, c.color);
        }
        d.0.push(meshes.len() as f64);
        for m in meshes {
            d.frame(Frame::IDENTITY);
            d.v(m.interior_point);
            d.0.extend([1., m.radius, f64::from(m.material)]);
            color(&mut d, m.color);
            d.flag(m.is_mutable);
            let mesh = &m.mesh.mesh;
            d.0.extend([mesh.vertices().len() as f64, mesh.faces().len() as f64]);
            mesh.vertices().iter().for_each(|&v| d.v(v));
            d.0.extend(mesh.faces().iter().flatten().map(|&i| i as f64));
        }
        if std::ptr::eq(boxes, &g.coll_boxes) {
            d.0.push(g.coll_hulls.len() as f64);
        }
    }
    d.0.push(g.vis_lines.len() as f64);
    d.0
}

#[test]
fn body_geometry_matches_chrono() {
    let rows = rows(include_str!("utils-body-geometry.csv"));
    let (mut worst, mut parts, mut counts) = (0f64, Vec::new(), [0; 6]);
    let mut i = 0;
    while i < rows.len() {
        let row = &rows[i];
        let case = row[1];
        let end = i
            + 1
            + rows[i + 1..]
                .iter()
                .take_while(|r| (2. ..=4.).contains(&r[0]) && r[1] == case)
                .count();
        let results = &rows[i + 1..end];
        i = end;
        if row[0] == 5. {
            let mut r = Values(&row[2..]);
            let color = r.rgb();
            let geometry = TsdaGeometry {
                color,
                vis_segment: r.flag().then_some(SegmentShape),
                vis_spring: r.flag().then(|| SpringShape::new(r.n(), r.i(), r.n())),
            };
            let mut out = Vec::new();
            let shapes = geometry.create_visualization_assets().unwrap();
            visuals(case, 0., &shapes, &mut out);
            worst = worst.max(compare(&out, results));
            counts[5] += 1;
            continue;
        }
        let mut r = Values(&row[2..]);
        let (mode, a, b, quirks, frame) = (r.u(), r.u(), r.flag(), r.flag(), r.frame());
        let geometry = r.geometry();
        assert!(r.0.is_empty());
        counts[mode] += 1;
        let mut body = CreatedBody::default();
        match mode {
            0 => {
                let vis = VisualizationType::ALL[a];
                let model = asset();
                let model = geometry.has_visualization_mesh().then_some(&model);
                let shapes = geometry
                    .create_visualization_assets(frame, vis, b, model, quirks)
                    .unwrap();
                body.shapes.visuals = shapes;
                worst = worst.max(compare(&dump(case, &[body]), results));
            }
            1 => {
                let method = [ContactMethod::Nsc, ContactMethod::Smc][usize::from(b)];
                let model = &mut body.shapes.collision;
                geometry
                    .create_collision_shapes(model, frame, a as i32, method)
                    .unwrap();
                body.collide = true;
                worst = worst.max(compare(&dump(case, &[body]), results));
            }
            2 => {
                let mut d = Dump(vec![2., case]);
                let aabb = geometry.calculate_aabb(quirks);
                d.v(aabb.min);
                d.v(aabb.max);
                d.flag(geometry.has_collision());
                d.flag(geometry.has_visualization_primitives(quirks));
                d.flag(geometry.has_visualization_mesh());
                worst = worst.max(compare(&[d.0], results));
            }
            3 => parts.push((frame, geometry)),
            _ => {
                let combined = BodyGeometry::combine(&parts, quirks).unwrap();
                parts.clear();
                let start = row.len() - numbers(&geometry).len();
                let expected = row[start..].to_vec();
                worst = worst.max(compare(&[numbers(&combined)], &[expected]));
            }
        }
    }
    assert_eq!(counts, [15, 4, 5, 6, 2, 4]);
    println!("largest error {worst:.3e}");
}

#[test]
fn creators_match_chrono() {
    let rows = rows(include_str!("utils-creators.csv"));
    let (mut worst, mut cases) = (0f64, 0);
    let mut i = 0;
    while i < rows.len() {
        let row = &rows[i];
        let case = row[1];
        i += 1;
        let start = i;
        if rows.get(i).is_some_and(|r| r[0] == 6.) {
            let mut d = Dump(vec![6.]);
            let (_, hulls) = load_convex_hulls(OBJ).unwrap();
            d.0.push(hulls.len() as f64);
            for h in &hulls {
                d.0.push(h.len() as f64);
                h.iter().for_each(|&v| d.v(v));
            }
            assert_eq!(d.0, rows[i]);
            i += 1;
        }
        let first = i;
        while i < rows.len() && rows[i][0] != 1. {
            i += 1;
        }
        assert!(first - start < 2);
        let results = &rows[first..i];
        cases += 1;
        let mut r = Values(&row[2..]);
        let (operation, quirks, method, shown) = (r.i(), r.flag(), r.u(), r.flag());
        let method = [ContactMethod::Nsc, ContactMethod::Smc][method];
        let m = &DATA.create_material(method).unwrap();
        let [red, g, b] = r.rgb();
        let look = Material {
            diffuse: Color { r: red, g, b },
            opacity: 1.,
        };
        let visual = shown.then_some(look);
        let f = r.frame();
        let mut bodies = vec![CreatedBody::default()];
        let s = &mut bodies[0].shapes;
        match operation {
            1 => s.add_sphere_geometry(m, r.n(), f, visual),
            2 => s.add_ellipsoid_geometry(m, r.v(), f, visual),
            3 => s.add_box_geometry(m, r.v(), f, visual),
            4 => s.add_bi_sphere_geometry(m, r.n(), r.n(), f, visual, quirks),
            5 => s.add_capsule_geometry(m, r.n(), r.n(), f, visual),
            6 => s.add_cylinder_geometry(m, r.n(), r.n(), f, visual),
            7 => s.add_cylinder_between(m, r.n(), r.v(), r.v(), visual),
            8 => s.add_cone_geometry(m, r.n(), r.n(), f, visual),
            9 => s.add_rounded_box_geometry(m, r.v(), r.n(), f, visual),
            10 => s.add_rounded_cylinder_geometry(m, r.n(), r.n(), r.n(), f, visual),
            11 => {
                let (radius, thickness) = (r.n(), r.n());
                let (n, angle) = (r.i() as u32, r.i() as u32);
                s.add_torus_geometry(m, radius, thickness, n, angle, f, visual, quirks)
            }
            12 => s.add_triangle_geometry(m, [r.v(), r.v(), r.v()], "part", f, visual),
            13 => s.add_triangle_mesh_geometry(m, OBJ, "part", f, visual),
            14 => {
                let (size, thickness) = (r.v(), r.n());
                let faces = [r.i(), r.i(), r.i()];
                s.add_box_container(m, f, size, thickness, faces, visual)
            }
            15 => {
                s.add_triangle_mesh_convex_decomposition(m, OBJ, "part", f, r.flag(), look, quirks)
            }
            16 => s.add_triangle_mesh_convex_decomposition_v2(
                m,
                OBJ,
                "part",
                f,
                r.flag(),
                look,
                quirks,
            ),
            17 => {
                bodies = CreatedBody::add_triangle_mesh_convex_decomposition_split(
                    m,
                    OBJ,
                    "part",
                    f,
                    r.n(),
                    quirks,
                )
                .unwrap();
                Some(())
            }
            18 => {
                let original = r.flag();
                let load = r.frame();
                let parameters = HacdParameters {
                    max_hulls: r.i() as u32,
                    max_merged_hulls: r.i() as u32,
                    max_hull_vertices: r.i() as u32,
                    concavity: r.n() as f32,
                    small_cluster_percent: r.n() as f32,
                    fuse_tolerance: f64::from(r.n() as f32),
                };
                let (mut mesh, shape) = load_convex_mesh(OBJ, load, parameters, quirks).unwrap();
                mesh.filename = FILE.into();
                let mesh = Arc::new(mesh);
                s.add_convex_collision_model(m, mesh, &shape, f, original, look, quirks)
            }
            19 => {
                let (mut mesh, hulls) = load_convex_hulls(OBJ).unwrap();
                mesh.filename = FILE.into();
                s.add_convex_hulls_collision_model(m, Arc::new(mesh), &hulls, f, look)
            }
            20 => {
                let container = BoxContainer {
                    frame: f,
                    collide: r.0[4] != 0.,
                    overlap: r.0[5] != 0.,
                    closed: r.0[6] != 0.,
                    wireframe: r.0[7] != 0.,
                    ..BoxContainer::new(r.v(), r.n())
                };
                r.0 = &[];
                bodies = vec![CreatedBody::create_box_container(m, &container).unwrap()];
                Some(())
            }
            21 => {
                let new = CylindricalContainer::new(r.n(), r.n(), r.n(), r.i() as u32);
                let container = CylindricalContainer {
                    frame: f,
                    collide: r.flag(),
                    overlap: r.flag(),
                    closed: r.flag(),
                    is_box_base: r.flag(),
                    partial_visualization: r.flag(),
                    bottom: r.flag(),
                    ..new
                };
                let body = CreatedBody::create_cylindrical_container_from_boxes(m, &container);
                bodies = vec![body.unwrap()];
                Some(())
            }
            22 => {
                let (radius, a, b) = (r.n(), r.v(), r.v());
                s.add_visualization_cylinder(a, b, radius, visual)
            }
            23 => {
                let fine = r.flag();
                let mut arch = String::new();
                for _ in 0..r.u() {
                    let v = r.v();
                    arch += &format!("v {} {} {}\n", v.x, v.y, v.z);
                }
                for _ in 0..r.u() {
                    let [a, b, c] = [r.u() + 1, r.u() + 1, r.u() + 1];
                    arch += &format!("f {a} {b} {c}\n");
                }
                if fine {
                    s.add_triangle_mesh_convex_decomposition_v2(
                        m, &arch, "part", f, false, look, quirks,
                    )
                } else {
                    s.add_triangle_mesh_convex_decomposition(
                        m, &arch, "part", f, false, look, quirks,
                    )
                }
            }
            _ => unreachable!(),
        }
        .unwrap();
        assert!(r.0.is_empty());
        worst = worst.max(compare(&dump(case, &bodies), results));
    }
    assert_eq!(cases, 80);
    println!("{} rows, largest error {worst:.3e}", rows.len());
}

fn nsc() -> ContactMaterial {
    DATA.create_material(ContactMethod::Nsc).unwrap()
}

fn turned() -> Frame {
    let axis = Vec3::new(1., 2., -1.).normalized();
    Frame::new(Vec3::new(0.3, -0.2, 0.7), Quat::from_axis_angle(axis, 0.8))
}

fn close(a: Vec3, b: Vec3) -> bool {
    (a - b).norm() < 1e-12
}

/// The constructors with a direction or a solid, and the empty geometry.
#[test]
fn shape_constructors() {
    let (pos, rot) = (Vec3::X, turned().rotation);
    let cube = Cuboid::new(Vec3::new(1., 2., 3.)).unwrap();
    let b = BoxShape::from_box(pos, rot, &cube, 2);
    assert_eq!(b, BoxShape::new(pos, rot, Vec3::new(1., 2., 3.), 2));
    let s = SphereShape::from_sphere(pos, &Sphere::new(0.5).unwrap(), 1);
    assert_eq!(s, SphereShape::new(pos, 0.5, 1));
    let c = CylinderShape::from_cylinder(pos, rot, &Cylinder::new(0.5, 2.).unwrap(), -1);
    assert_eq!(c, CylinderShape::new(pos, rot, 0.5, 2., -1));
    let c = ConeShape::from_cone(pos, rot, &Cone::new(0.5, 2.).unwrap(), 0);
    assert_eq!(c, ConeShape::new(pos, rot, 0.5, 2., 0));
    let axis = Vec3::new(1., -2., 0.5);
    let c = CylinderShape::along(pos, axis, 0.5, 2., 0).unwrap();
    assert!(close(c.rot.rotate(Vec3::Z), axis.normalized()));
    let c = ConeShape::along(pos, axis, 0.5, 2., 0).unwrap();
    assert!(close(c.rot.rotate(Vec3::Z), axis.normalized()));
    assert!(ConeShape::along(pos, Vec3::new(f64::NAN, 0., 0.), 1., 1., 0).is_none());
    let mesh = TrimeshShape::from_wavefront(pos, rot, OBJ, Vec3::Y, 2., 0.1, 0).unwrap();
    assert!(close(mesh.interior_point, pos + rot.rotate(Vec3::Y * 2.)));
    assert!(TrimeshShape::from_wavefront(pos, rot, OBJ, Vec3::Y, 2., -0.1, 0).is_none());
    let hulls = ConvexHullsShape::from_wavefront(OBJ, 3).unwrap();
    let sizes: Vec<_> = hulls.hulls.iter().map(Vec::len).collect();
    assert_eq!((hulls.material, sizes), (3, vec![12, 8, 4]));
    assert!(ConvexHullsShape::from_wavefront("f 1 2 3\n", 0).is_none());
    // A triangle without area (the chassis files of the HMMWV, Gator and U401 have some) keeps its points.
    let text = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 2 0 0\nf 1 2 3\nf 1 2 4\n";
    let hulls = ConvexHullsShape::from_wavefront(text, 0).unwrap().hulls;
    assert_eq!(hulls, [[Vec3::ZERO, Vec3::X, Vec3::Y, 2. * Vec3::X]]);
    let empty = BodyGeometry::default();
    assert_eq!(empty.colors, DefaultColors::default());
    assert!(!empty.has_collision() && !empty.has_visualization_primitives(false));
    let types = [
        VisualizationType::None,
        VisualizationType::Primitives,
        VisualizationType::Mesh,
        VisualizationType::Collision,
    ];
    assert_eq!(VisualizationType::ALL, types);
    let names = types.map(VisualizationType::name);
    assert_eq!(names, ["NONE", "PRIMITIVES", "MESH", "COLLISION"]);
    assert_eq!(TsdaGeometry::default().color, [1.; 3]);
}

/// The documented results where the compiled library differs.
#[test]
fn documented_body_geometry() {
    let f = turned();
    let mut g = BodyGeometry {
        materials: vec![DATA],
        ..BodyGeometry::default()
    };
    let dims = Vec3::new(0.4, 0.6, 1.);
    g.coll_boxes
        .push(BoxShape::new(f.position, f.rotation, dims, 0));
    // The box of the eight corners.
    let b = g.calculate_aabb(false);
    let (mut lo, mut hi) = (Vec3::X * 1e9, Vec3::X * -1e9);
    lo = Vec3::new(lo.x, 1e9, 1e9);
    hi = Vec3::new(hi.x, -1e9, -1e9);
    for i in 0..8 {
        let s = |bit: i32| if i & bit == 0 { -0.5 } else { 0.5 };
        let corner = Vec3::new(s(1) * dims.x, s(2) * dims.y, s(4) * dims.z);
        lo = lo.min(f.transform_point(corner));
        hi = hi.max(f.transform_point(corner));
    }
    assert!(close(b.min, lo) && close(b.max, hi));
    assert_ne!(g.calculate_aabb(true), b);
    // Collision without collision shapes shows the model file or the primitives.
    let mut shown = BodyGeometry::default();
    shown.vis_spheres.push(SphereShape::new(Vec3::Y, 0.5, -1));
    let draw = |g: &BodyGeometry, model: Option<&Arc<ConnectedAsset>>, quirks| {
        g.create_visualization_assets(f, VisualizationType::Collision, true, model, quirks)
    };
    assert_eq!(draw(&shown, None, false).unwrap().len(), 1);
    assert!(draw(&shown, None, true).unwrap().is_empty());
    shown.vis_model_file = Some("a/b.c.obj".into());
    assert!(draw(&shown, None, false).is_none());
    let shapes = draw(&shown, Some(&asset()), false).unwrap();
    assert_eq!(mesh_of(&shapes[0]).unwrap().name(), "b.c");
    // The convex hulls are drawn.
    let mut points = Vec::new();
    for i in 0..8 {
        let s = |bit: i32| f64::from(i & bit != 0);
        points.push(Vec3::new(s(1), s(2), s(4)));
    }
    g.coll_hulls.push(ConvexHullsShape {
        hulls: vec![points.clone()],
        material: 0,
        is_mutable: true,
    });
    let shapes = draw(&g, None, false).unwrap();
    assert_eq!((shapes.len(), draw(&g, None, true).unwrap().len()), (2, 1));
    let hull = mesh_of(&shapes[1]).unwrap();
    assert!((hull.mesh().unwrap().mesh.signed_volume() - 1.).abs() < 1e-12);
    assert!(hull.properties.is_mutable());
    // Meshes count as primitives.
    let mut meshes = BodyGeometry::default();
    let mesh = TrimeshShape::new(Vec3::ZERO, Quat::IDENTITY, &asset(), Vec3::X, 1., 0.3, 0);
    meshes.vis_meshes.push(mesh.clone().unwrap());
    assert!(meshes.has_visualization_primitives(false));
    assert!(!meshes.has_visualization_primitives(true));
    // Combine keeps hulls, lines, colors, the sweep radius and the interior point.
    g.coll_meshes.push(TrimeshShape {
        color: Some([0.1, 0.2, 0.3]),
        is_mutable: true,
        ..mesh.unwrap()
    });
    g.colors.boxes = [0.5, 0.25, 0.125];
    let ends = vec![Vec3::ZERO, Vec3::X];
    g.vis_lines
        .push(LineShape::new(Vec3::Y, Quat::IDENTITY, line(ends)));
    let parts = [(Frame::IDENTITY, g.clone()), (f, g.clone())];
    let c = BodyGeometry::combine(&parts, false).unwrap();
    assert_eq!((c.coll_hulls.len(), c.vis_lines.len()), (2, 2));
    let place = |v| f.transform_point(v);
    assert!(close(c.coll_hulls[1].hulls[0][7], place(points[7])));
    assert_eq!(
        (c.coll_hulls[1].material, c.coll_hulls[1].is_mutable),
        (1, true)
    );
    assert!(close(c.vis_lines[1].pos, place(Vec3::Y)));
    let m = &c.coll_meshes[1];
    assert!(close(m.interior_point, place(Vec3::X)) && m.is_mutable);
    assert_eq!((m.radius, m.color), (0.3, Some([0.1, 0.2, 0.3])));
    assert_eq!(c.coll_boxes[1].color, Some([0.5, 0.25, 0.125]));
    let compiled = BodyGeometry::combine(&parts, true).unwrap();
    assert!(compiled.coll_hulls.is_empty() && compiled.vis_lines.is_empty());
    assert_eq!(compiled.coll_meshes[1].radius, 0.01);
    assert_eq!(compiled.coll_boxes[1].color, None);
    // An index without a material is rejected and changes nothing.
    g.coll_boxes[0].material = 1;
    assert!(BodyGeometry::combine(&[(f, g.clone())], false).is_none());
    let mut model = Default::default();
    let add = |g: &BodyGeometry, model: &mut _, family| {
        g.create_collision_shapes(model, f, family, ContactMethod::Nsc)
    };
    assert!(add(&g, &mut model, 2).is_none());
    g.coll_boxes[0].material = 0;
    assert!(add(&g, &mut model, 15).is_none());
    assert_eq!((model.num_shapes(), model.family()), (0, 0));
    add(&g, &mut model, 14).unwrap();
    assert_eq!((model.num_shapes(), model.family()), (3, 14));
}

#[test]
fn documented_creators() {
    let (m, f) = (&nsc(), turned());
    let hull_points = |s: &BodyShapes| -> Vec<Vec3> {
        let list = s.collision.shape_instances().iter();
        list.flat_map(|s| match s.shape.geometry() {
            ShapeGeometry::ConvexHull(p) => p.iter().map(|&v| s.frame.transform_point(v)).collect(),
            _ => vec![],
        })
        .collect()
    };
    // The spheres of a bisphere lie along the turned Y axis.
    let mut s = BodyShapes::default();
    s.add_bi_sphere_geometry(m, 0.3, 0.8, f, DEFAULT_VISUAL, false)
        .unwrap();
    assert!(close(
        s.visuals[0].frame.position,
        f.transform_point(Vec3::Y * 0.4)
    ));
    assert!(close(
        s.visuals[1].frame.position,
        f.transform_point(Vec3::Y * -0.4)
    ));
    // A torus has the wanted segments, evenly spaced, and turns with the frame.
    let mut s = BodyShapes::default();
    s.add_torus_geometry(m, 2., 0.1, 7, 100, f, DEFAULT_VISUAL, false)
        .unwrap();
    assert_eq!(s.collision.num_shapes(), 7);
    for (i, v) in s.visuals.iter().enumerate() {
        let (sin, cos) = (i as f64 * 100. / 7.).to_radians().sin_cos();
        let center = Vec3::new(cos, 0., sin) * 2.;
        assert!(close(v.frame.position, f.transform_point(center)));
        let along = f.rotation.rotate(Vec3::new(-sin, 0., cos));
        assert!((v.frame.rotation.rotate(Vec3::Z).dot(along).abs() - 1.).abs() < 1e-12);
    }
    let torus = |s: &mut BodyShapes, n, angle, quirks| {
        s.add_torus_geometry(m, 2., 0.1, n, angle, f, None, quirks)
    };
    // C++ never returns here.
    assert!(torus(&mut s, 20, 10, true).is_none() && torus(&mut s, 0, 360, true).is_none());
    assert!(torus(&mut s, 0, 360, false).is_none() && torus(&mut s, 65537, 360, false).is_none());
    assert_eq!(s.collision.num_shapes(), 7);
    // The hulls cover the moved mesh; C++ moves them once more.
    let mesh = asset();
    let covered = |points: &[Vec3], at: Frame| {
        mesh.mesh.vertices().iter().all(|&v| {
            points
                .iter()
                .any(|&p| (p - at.transform_point(v)).norm() < 1e-6)
        })
    };
    let look = DEFAULT_VISUAL.unwrap();
    for quirks in [false, true] {
        let at = if quirks { f * f } else { f };
        let mut s = BodyShapes::default();
        s.add_triangle_mesh_convex_decomposition(m, OBJ, "a", f, true, look, quirks)
            .unwrap();
        assert!(covered(&hull_points(&s), at));
        s = BodyShapes::default();
        s.add_triangle_mesh_convex_decomposition_v2(m, OBJ, "a", f, false, look, quirks)
            .unwrap();
        assert!(covered(&hull_points(&s), at));
        assert_eq!(s.visuals.len(), s.collision.num_shapes());
    }
    // The original mesh of a collision model follows the frame.
    let (mesh_asset, shape) = load_convex_mesh(OBJ, Frame::IDENTITY, FINE, false).unwrap();
    let mesh_asset = Arc::new(mesh_asset);
    let mut s = BodyShapes::default();
    s.add_convex_collision_model(m, mesh_asset, &shape, f, true, look, false)
        .unwrap();
    assert_eq!(s.visuals[0].frame, f);
    // Split bodies: centered hulls that share the mass by volume.
    let split = |mass, quirks| {
        CreatedBody::add_triangle_mesh_convex_decomposition_split(m, OBJ, "a", f, mass, quirks)
    };
    let bodies = split(12.5, false).unwrap();
    assert!((bodies.iter().map(|b| b.mass).sum::<f64>() - 12.5).abs() < 1e-12);
    let mut points = Vec::new();
    for b in &bodies {
        points.extend(
            hull_points(&b.shapes)
                .iter()
                .map(|&p| b.frame.transform_point(p)),
        );
        let part = &mesh_of(&b.shapes.visuals[0]).unwrap().mesh().unwrap().mesh;
        let p = part.mass_properties_unchecked(true, 1.).unwrap();
        assert!(p.center.norm() < 1e-6);
        let scale = b.mass / p.mass;
        for (a, e) in b
            .inertia
            .matrix()
            .iter()
            .flatten()
            .zip(p.inertia.iter().flatten())
        {
            assert!((a - e * scale).abs() < 1e-6);
        }
    }
    assert!(covered(&points, f));
    // The share of a body is that of its hull in the volume of all hulls.
    let volume = |b: &CreatedBody| {
        let part = &mesh_of(&b.shapes.visuals[0]).unwrap().mesh().unwrap().mesh;
        part.mass_properties_unchecked(true, 1.).unwrap().mass
    };
    let total: f64 = bodies.iter().map(volume).sum();
    for b in &bodies {
        assert!((b.mass - 12.5 * volume(b) / total).abs() < 1e-12);
    }
    assert!(split(0., false).is_none() && split(f64::NAN, true).is_none());
}

/// Invalid input is rejected and leaves the shapes as they are.
#[test]
fn rejected_creators_change_nothing() {
    let m = &nsc();
    let f = Frame::IDENTITY;
    let mut s = BodyShapes::default();
    s.add_sphere_geometry(m, 1., f, DEFAULT_VISUAL).unwrap();
    let bad = Material {
        diffuse: Color {
            r: 2.,
            g: 0.,
            b: 0.,
        },
        opacity: 1.,
    };
    let nan = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    let one = Vec3::new(1., 1., 1.);
    assert!(s.add_sphere_geometry(m, -1., f, None).is_none());
    assert!(s.add_sphere_geometry(m, 1., f, Some(bad)).is_none());
    assert!(s.add_box_geometry(m, one, nan, None).is_none());
    assert!(s
        .add_box_container(m, f, one, 0.1, [3, 1, 1], None)
        .is_none());
    assert!(s
        .add_box_container(m, f, one, 0.1, [2, 2, -2], None)
        .is_none());
    assert!(s
        .add_triangle_mesh_geometry(m, "v 0 0 0\n", "a", f, None)
        .is_none());
    assert!(s
        .add_visualization_cylinder(Vec3::X, Vec3::Y, -1., None)
        .is_none());
    let many = format!("{OBJ}{}", "f 1 2 3\n".repeat(1 << 15));
    assert!(load_convex_mesh(&many, f, FINE, false).is_none());
    let hulls = [vec![Vec3::X], vec![Vec3::new(f64::NAN, 0., 0.)]];
    let look = DEFAULT_VISUAL.unwrap();
    assert!(s
        .add_convex_hulls_collision_model(m, asset(), &hulls, f, look)
        .is_none());
    assert_eq!((s.collision.num_shapes(), s.visuals.len()), (1, 1));
    let ring = |n| {
        let c = CylindricalContainer::new(1., 1., 0.1, n);
        CreatedBody::create_cylindrical_container_from_boxes(m, &c)
    };
    assert!(ring(2).is_none() && ring(65537).is_none() && ring(3).is_some());
    assert!(CreatedBody::create_box_container(m, &BoxContainer::new(one, -0.1)).is_none());
}

#[test]
fn mesh_sweep_follows_the_vertex_transform_before_union() {
    let mesh = ConnectedAsset::from_mesh(
        TriangleMesh::new(
            vec![
                Vec3::new(-0.5, -0.5, 0.1),
                Vec3::new(0.5, -0.5, 0.1),
                Vec3::new(0.5, 0.5, 0.1),
                Vec3::new(-0.5, 0.5, 0.1),
            ],
            vec![[0, 1, 2], [0, 2, 3]],
        )
        .unwrap(),
    );
    let floor = |r| {
        TrimeshShape::new(
            Vec3::new(0.05, 0.03, 0.049),
            Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
            &mesh,
            Vec3::ZERO,
            0.5,
            r,
            0,
        )
    };
    assert!(floor(-0.001).is_none());
    for radius in [0., 0.001] {
        let mut g = BodyGeometry::default();
        g.coll_meshes.push(floor(radius).unwrap());
        let raw = g.coll_meshes[0].mesh.mesh.bounds();
        assert!(close(raw.min, Vec3::new(-0.2, -0.22, 0.099)));
        assert!(close(raw.max, Vec3::new(0.3, 0.28, 0.099)));
        assert_eq!(g.calculate_aabb(true), raw);
        let swept = g.calculate_aabb(false);
        let offset = Vec3::new(radius, radius, radius);
        assert_eq!(swept.min, raw.min - offset);
        assert_eq!(swept.max, raw.max + offset);
        assert_eq!(swept.max.z >= 0.0995, radius > 0.);
        g.coll_spheres
            .push(SphereShape::new(Vec3::new(1., 0., 0.099), 0.01, 0));
        let mixed = g.calculate_aabb(false);
        assert_eq!(mixed.max.x, 1.01);
        assert_eq!(mixed.min.x, swept.min.x);
    }
}
