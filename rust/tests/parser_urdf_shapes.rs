//! What `Parser::populate` attaches to the bodies, the queries, the prints and `Parser::custom_process` against the
//! compiled ChParserURDF: src/tests/rust/parser-urdf-shapes.sh. The other tests hold the documented defaults and the
//! refused input.
use chrono_rs::{
    collision::shape::ShapeGeometry,
    geometry::Aabb,
    joints::Joint,
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{ContactMaterial, ContactMaterialData},
        Body, System,
    },
    urdf::{
        ActuationType, CustomProcessor, MeshCollisionType, Parser, PopulatedBody, Population,
        Shape, XmlContent, XmlElement, MAX_MESH_BYTES, MAX_MESH_ELEMENTS, MAX_SHAPES,
    },
};
use std::collections::BTreeMap;

const MODEL: &str = include_str!("parser-urdf-shapes.urdf");
const WEDGE: &str = include_str!("parser-urdf-shapes.obj");
const CSV: &str = include_str!("parser-urdf-shapes.csv");

/// Declared before the comparison: closed form with lengths below 3 m. Largest measured error 1.1e-15.
const BOUND: f64 = 1e-14;

const CORNERS: [[f32; 3]; 4] = [[0., 0., 0.], [0.1, 0., 0.], [0., 0.2, 0.], [0., 0., 0.3]];
const FACETS: [[usize; 3]; 4] = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];

fn tetra() -> Vec<u8> {
    let mut out = vec![0; 80];
    out.extend(4_u32.to_le_bytes());
    for facet in FACETS {
        out.extend([0; 12]);
        out.extend(
            facet
                .iter()
                .flat_map(|&i| CORNERS[i])
                .flat_map(f32::to_le_bytes),
        );
        out.extend([0; 2]);
    }
    out
}

fn tetra_text() -> String {
    let mut out = String::from("solid tetra\n");
    for facet in FACETS {
        out.push_str("facet normal 0 0 0\nouter loop\n");
        for [x, y, z] in facet.map(|i| CORNERS[i]) {
            out.push_str(&format!("vertex {x} {y} {z}\n"));
        }
        out.push_str("endloop\nendfacet\n");
    }
    out + "endsolid tetra\n"
}

fn parser(text: &str, quirks: bool) -> Parser {
    let mut parser = Parser::new("shapes.urdf", text).unwrap();
    parser.set_compiled_quirks(quirks).unwrap();
    for (name, bytes) in [
        ("wedge.obj", WEDGE.as_bytes()),
        ("file://parts/tetra.stl", &tetra()),
        ("slab.dae", b"no mesh"),
    ] {
        if text.contains(name) {
            parser.add_mesh(name, bytes).unwrap();
        }
    }
    parser
}

fn pose(z: f64) -> Frame {
    Frame::new(
        Vec3::new(0.1, -0.2, z),
        Quat::from_axis_angle(Vec3::X, 0.2) * Quat::from_axis_angle(Vec3::Z, 0.4),
    )
}

fn nsc() -> System {
    let mut system = System::new(Vec3::ZERO);
    assert!(system.set_nsc(Some(Default::default())));
    system
}

fn smc() -> System {
    let mut system = System::new(Vec3::ZERO);
    assert!(system.set_smc(Some(Default::default())));
    system
}

const RUBBER: ContactMaterialData = ContactMaterialData {
    mu: 0.9,
    cr: 0.4,
    young: 3e6,
    poisson: 0.45,
    kn: 1e5,
    gn: 30.,
    kt: 2e4,
    gt: 7.,
};
const ICE: ContactMaterialData = ContactMaterialData {
    mu: 0.05,
    cr: 0.1,
    young: 9e9,
    poisson: 0.33,
    kn: 3e5,
    gn: 11.,
    kt: 4e4,
    gt: 13.,
};

/// The processor of the generator: keep the text of each element, then mark it.
struct Mark(String);

impl CustomProcessor for Mark {
    fn process(&mut self, element: &mut XmlElement, system: &mut System) {
        self.0.push_str(&element.print());
        element.set_attribute("bodies", &system.bodies().len().to_string());
        element.content.push(XmlContent::Element(XmlElement {
            name: "note".into(),
            attributes: vec![],
            content: vec![XmlContent::Text("a < b & \"c\"".into())],
        }));
    }
}

struct Replay {
    system: System,
    parser: Parser,
    rows: usize,
    worst: f64,
    lines: BTreeMap<usize, Vec<String>>,
    /// The parser of the first robot in case 4.
    first: Option<Parser>,
    ends: Vec<(String, [usize; 2])>,
}

impl Replay {
    fn case(&mut self, case: usize, method: usize) {
        if case < 4 {
            self.system = if method == 1 { smc() } else { nsc() };
            self.ends.clear();
        }
        let mut p = parser(MODEL, true);
        p.set_root_init_pose(pose(if case == 4 { 1.5 } else { 0.5 }))
            .unwrap();
        if case == 1 {
            p.set_default_contact_material(ICE).unwrap();
            p.set_body_contact_material("arm", RUBBER).unwrap();
            p.set_body_contact_material("tip", ContactMaterialData::default())
                .unwrap();
        }
        if case == 2 {
            p.set_all_bodies_mesh_collision_type(MeshCollisionType::ConvexHull)
                .unwrap();
            p.enable_collision_visualization().unwrap();
        }
        if case == 3 {
            for (body, kind) in [
                ("base", MeshCollisionType::NodeCloud),
                ("slab", MeshCollisionType::NodeCloud),
                ("tip", MeshCollisionType::ConvexHull),
            ] {
                p.set_body_mesh_collision_type(body, kind).unwrap();
            }
            p.set_joint_actuation_type("hinge", ActuationType::Speed)
                .unwrap();
        }
        p.populate(&mut self.system).unwrap();
        for made in &p.population().unwrap().joints {
            let name = p.model().joints[made.joint].name.clone();
            self.ends.push((name, made.bodies));
        }
        let split = |text: String| text.lines().map(str::to_owned).collect::<Vec<_>>();
        let warnings = p.population().unwrap().warnings.concat();
        let bodies = p.print_chrono_bodies(&self.system);
        self.lines = BTreeMap::from([
            (0, split(warnings)),
            (1, split(bodies.clone())),
            (2, split(p.print_chrono_joints())),
            // The stream of the second print is left aligned.
            (
                3,
                split(bodies.replace("                       base", "  base                     ")),
            ),
        ]);
        if case == 0 {
            let mut mark = Mark(String::new());
            let document = p
                .custom_process("gazebo", &mut mark, &mut self.system)
                .unwrap();
            self.lines.insert(4, split(mark.0));
            self.lines.insert(5, split(document.print()));
        }
        self.first = Some(std::mem::replace(&mut self.parser, p));
    }

    fn same(&mut self, actual: &[f64], expected: &[f64]) {
        assert_eq!(actual.len(), expected.len(), "row {}", self.rows);
        for (a, b) in actual.iter().zip(expected) {
            // The empty box holds the largest double.
            let scale = if b.abs() > 1e3 { b.abs() } else { 1. };
            let difference = (a - b).abs() / scale;
            assert!(difference <= BOUND, "row {}: {a} {b}", self.rows);
            self.worst = self.worst.max(difference);
        }
    }

    fn row(&mut self, line: &str) {
        self.rows += 1;
        if let Some(text) = line.strip_prefix("text,") {
            let (_, rest) = text.split_once(',').unwrap();
            let (kind, text) = rest.split_once(',').unwrap();
            let kind = self.lines.get_mut(&kind.parse().unwrap()).unwrap();
            assert_eq!(kind.remove(0), text, "row {}", self.rows);
            return;
        }
        let f: Vec<&str> = line.split(',').collect();
        let from = |i: usize| -> Vec<f64> { f[i..].iter().map(|x| x.parse().unwrap()).collect() };
        let index = |i: usize| f[i].parse::<usize>().unwrap();
        // The bodies of the first robot, with what the second one has given them.
        let link = f.get(2).and_then(|name| name.strip_prefix("first_"));
        let body = match link {
            Some(name) => {
                let first = self.first.as_ref().unwrap();
                Some(joined(first, self.parser.population().unwrap(), name))
            }
            None => self
                .parser
                .populated_body(f.get(2).copied().unwrap_or_default())
                .cloned(),
        };
        let body = body.as_ref();
        let (actual, expected) = match f[0] {
            "case" => {
                assert!(self.lines.values().all(Vec::is_empty));
                self.case(index(1), index(2));
                return;
            }
            "visual" => {
                let v = &body.unwrap().visuals[index(3)];
                let expected: Vec<f64> = f[5..12].iter().map(|x| x.parse().unwrap()).collect();
                let mut actual = frame(v.frame, &expected[3..]);
                let mut rest = &f[12..];
                let mut take = |n: usize| -> Vec<f64> {
                    let (now, later) = rest.split_at(n);
                    rest = later;
                    now.iter().map(|x| x.parse().unwrap()).collect()
                };
                let mut wanted = expected.clone();
                match &v.shape {
                    Shape::Box { size } => {
                        assert_eq!(f[4], "0");
                        actual.extend([size.x, size.y, size.z]);
                        wanted.extend(take(3));
                    }
                    Shape::Cylinder { radius, length } => {
                        assert_eq!(f[4], "1");
                        actual.extend([*radius, *length]);
                        wanted.extend(take(2));
                    }
                    Shape::Sphere { radius } => {
                        assert_eq!(f[4], "2");
                        actual.push(*radius);
                        wanted.extend(take(1));
                    }
                    Shape::Mesh {
                        filename, scale, ..
                    } => {
                        assert_eq!(f[4], "3");
                        assert_eq!(filename, f[12]);
                        rest = &f[13..];
                        actual.extend([scale.x, scale.y, scale.z]);
                        let (now, later) = rest.split_at(3);
                        rest = later;
                        wanted.extend(now.iter().map(|x| x.parse::<f64>().unwrap()));
                    }
                    Shape::Unsupported => panic!(),
                }
                match v.color {
                    Some(color) => {
                        actual.extend(color.map(f64::from));
                        wanted.extend(rest[..3].iter().map(|x| x.parse::<f64>().unwrap()));
                        assert_eq!(v.texture.as_deref().unwrap_or_default(), rest[3]);
                    }
                    None => assert!(rest.is_empty()),
                }
                (actual, wanted)
            }
            "collision" => {
                let model = body.unwrap().collision.as_ref().unwrap();
                let shape = model.shape_instance(index(3)).unwrap();
                assert_eq!(shape.shape.kind().code() as usize, index(4));
                let expected = from(5);
                let mut actual = frame(shape.frame, &expected[3..7]);
                match shape.shape.geometry() {
                    ShapeGeometry::Box(Some(b)) => {
                        let l = b.lengths();
                        actual.extend([l.x, l.y, l.z]);
                    }
                    ShapeGeometry::Cylinder(Some(c)) => actual.extend([c.radius(), c.height()]),
                    ShapeGeometry::Sphere(Some(s)) => actual.push(s.radius()),
                    ShapeGeometry::TriangleMesh { radius, .. } => actual.push(*radius),
                    ShapeGeometry::ConvexHull(_) => {}
                    _ => panic!(),
                }
                match shape.shape.material().unwrap() {
                    ContactMaterial::Nsc(m) => {
                        let f = &m.friction;
                        actual.extend([f.static_friction, f.restitution].map(f64::from));
                    }
                    ContactMaterial::Smc(m) => {
                        let f = &m.friction;
                        let all = [f.static_friction, f.restitution, m.young_modulus];
                        actual.extend(all.map(f64::from));
                        actual.extend([m.poisson_ratio, m.kn, m.gn, m.kt, m.gt].map(f64::from));
                    }
                }
                (actual, expected)
            }
            "point" => {
                let model = body.unwrap().collision.as_ref().unwrap();
                let shape = model.shape_instance(index(3)).unwrap();
                let points = match shape.shape.geometry() {
                    ShapeGeometry::TriangleMesh { mesh: Some(m), .. } => m.vertices(),
                    ShapeGeometry::ConvexHull(points) => points,
                    _ => panic!(),
                };
                let p = points[index(4)];
                (vec![p.x, p.y, p.z], from(5))
            }
            "bounds" => {
                let model = body.unwrap().collision.as_ref().unwrap();
                (corners(model.bounding_box(true)), from(3))
            }
            "geometry" => {
                let g = self.parser.collision_geometry(f[2]).unwrap();
                let counts = [
                    g.coll_boxes.len(),
                    g.coll_cylinders.len(),
                    g.coll_spheres.len(),
                    g.coll_meshes.len(),
                ];
                let mut actual = counts.map(|n| n as f64).to_vec();
                let m = &g.materials[0];
                let values = [m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt];
                actual.extend(values.map(f64::from));
                (actual, from(3))
            }
            "gbox" => {
                let s = &self.parser.collision_geometry(f[2]).unwrap().coll_boxes[0];
                let expected = from(3);
                let mut actual = frame(Frame::new(s.pos, s.rot), &expected[3..7]);
                actual.extend([s.dims.x, s.dims.y, s.dims.z]);
                (actual, expected)
            }
            "gpoint" => {
                let s = &self.parser.collision_geometry(f[2]).unwrap().coll_meshes[index(3)];
                let p = s.mesh.mesh.vertices()[index(4)];
                (vec![p.x, p.y, p.z], from(5))
            }
            "aabb" => {
                let made = self.parser.population().unwrap();
                let mut actual = corners(made.visualization_box);
                actual.extend(corners(made.collision_box));
                (actual, from(2))
            }
            "query" => {
                let id = self.parser.body(f[2], &self.system);
                let tag = id.map_or(-1, |id| self.system.bodies()[id].tag());
                assert_eq!(tag.to_string(), f[3], "row {}", self.rows);
                let made = &self.parser.population().unwrap().joints;
                let link = self.parser.link(f[2]);
                let place = |l: usize| made.iter().position(|j| j.joint == l).unwrap() as i32;
                let tag = link.map_or(-1, |l| place(l.joint));
                assert_eq!(tag.to_string(), f[4]);
                let motor = self.parser.motor(f[2]).is_some();
                assert_eq!(usize::from(motor), index(5));
                let geometry = self.parser.collision_geometry(f[2]).is_some();
                assert_eq!(usize::from(geometry), index(6));
                return;
            }
            "ends" => {
                let (name, bodies) = self.ends.remove(0);
                assert_eq!((name.as_str(), bodies), (f[2], [index(3), index(4)]));
                self.ends.push((name, bodies));
                return;
            }
            other => panic!("unknown row {other}"),
        };
        self.same(&actual, &expected);
    }
}

/// The body `name` of the first robot after `second` was added.
fn joined(first: &Parser, second: &Population, name: &str) -> PopulatedBody {
    let mut body = first.populated_body(name).unwrap().clone();
    let more = second.merged.iter().find(|b| b.id == body.id);
    if let Some(more) = more {
        assert_eq!(more.geometry.coll_spheres.len(), 0);
        body.visuals.extend(more.visuals.iter().cloned());
        if let Some(shapes) = &more.collision {
            let model = body.collision.as_mut().unwrap();
            for shape in (0..).map_while(|i| shapes.shape_instance(i)) {
                assert!(model.add_shape(shape.shape.clone(), shape.frame));
            }
        }
    }
    body
}

fn frame(f: Frame, like: &[f64]) -> Vec<f64> {
    let q = f.rotation;
    let s = if q.w * like[0] + q.x * like[1] + q.y * like[2] + q.z * like[3] < 0. {
        -1.
    } else {
        1.
    };
    let p = f.position;
    vec![p.x, p.y, p.z, s * q.w, s * q.x, s * q.y, s * q.z]
}

fn corners(b: Aabb) -> Vec<f64> {
    vec![b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
}

#[test]
fn shapes_queries_and_prints_as_compiled() {
    let mut replay = Replay {
        system: nsc(),
        parser: parser(MODEL, true),
        rows: 0,
        worst: 0.,
        lines: BTreeMap::new(),
        first: None,
        ends: Vec::new(),
    };
    for line in CSV.lines() {
        replay.row(line);
    }
    assert!(replay.lines.values().all(Vec::is_empty));
    assert_eq!(replay.rows, CSV.lines().count());
    println!(
        "{} rows, largest difference {:.1e}",
        replay.rows, replay.worst
    );
    // The first robot has not changed; the shapes of its links without inertia came from the second one.
    let merged = &replay.parser.population().unwrap().merged;
    let names = merged
        .iter()
        .map(|b| replay.parser.model().links[b.link].name.as_str());
    assert_eq!(names.collect::<Vec<_>>(), ["arm"]);
    // The replay fails for a changed value.
    let changed = std::panic::catch_unwind(|| {
        let mut replay = Replay {
            system: nsc(),
            parser: parser(MODEL, true),
            rows: 0,
            worst: 0.,
            lines: BTreeMap::new(),
            first: None,
            ends: Vec::new(),
        };
        replay.same(&[1.], &[1. + 1e-13]);
    });
    assert!(changed.is_err());
}

/// Two welded links: `base` with `first` and `child` with `second` as their collision elements.
fn pair(first: &str, second: &str, child_inertia: bool) -> String {
    let inertia = "<inertial><origin xyz='0 0.5 0'/><mass value='1'/><inertia ixx='1' ixy='0' ixz='0' iyy='1' iyz='0' izz='1'/></inertial>";
    let child = if child_inertia { inertia } else { "" };
    format!(
        "<robot name='pair'><link name='base'>{inertia}{first}</link><link name='child'>{child}{second}</link>
         <joint name='weld' type='fixed'><parent link='base'/><child link='child'/><origin xyz='1 0 0'/></joint></robot>"
    )
}

const TURNED_WEDGE: &str = "<collision><origin xyz='0 0 1' rpy='0 0 1.5707963267948966'/><geometry><mesh filename='wedge.obj' scale='2 1 1'/></geometry></collision>";
const BALL: &str = "<collision><geometry><sphere radius='0.5'/></geometry></collision>";

fn populated(text: &str, quirks: bool) -> (Parser, System) {
    let (mut parser, mut system) = (parser(text, quirks), nsc());
    parser.populate(&mut system).unwrap();
    (parser, system)
}

/// Largest measured distance 8.5e-9: C++ keeps the size of a shape in single precision.
fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).norm() < 5e-8
}

#[test]
fn a_collision_mesh_is_scaled_and_placed_once() {
    let text = pair(TURNED_WEDGE, "", true);
    for (quirks, lo, hi) in [
        // The turned wedge includes its 2 mm sweep. Compiled quirks keep the original vertex bounds.
        (
            false,
            Vec3::new(-0.102, -0.002, 0.998),
            Vec3::new(0.002, 0.402, 1.152),
        ),
        // ChParserURDF.cpp:462: not scaled, turned by half a turn and lifted twice.
        (true, Vec3::new(-0.2, -0.1, 2.), Vec3::new(0., 0., 2.15)),
    ] {
        let (parser, _) = populated(&text, quirks);
        let body = parser.populated_body("base").unwrap();
        let bounds = body.collision.as_ref().unwrap().bounding_box(true);
        assert!(near(bounds.min, lo) && near(bounds.max, hi), "{bounds:?}");
    }
}

#[test]
fn the_geometry_of_a_body_keeps_the_shapes_of_merged_links() {
    let text = pair(BALL, TURNED_WEDGE, false);
    for (quirks, balls) in [(false, 1), (true, 0)] {
        let (parser, _) = populated(&text, quirks);
        let geometry = parser.collision_geometry("base").unwrap();
        assert_eq!(geometry.coll_spheres.len(), balls);
        assert_eq!(geometry.coll_meshes.len(), 1);
        assert!(parser.collision_geometry("child").is_none());
        let model = parser.populated_body("base").unwrap().collision.as_ref();
        assert_eq!(model.unwrap().num_shapes(), 2);
    }
}

#[test]
fn bounding_boxes_follow_the_link_frame() {
    let ball = BALL.replace("collision", "visual");
    let mesh = TURNED_WEDGE.replace("collision", "visual");
    let text = pair(&(BALL.to_owned() + &ball), &mesh, false);
    let (parser, _) = populated(&text, false);
    let made = parser.population().unwrap();
    let half = Vec3::new(0.5, 0.5, 0.5);
    assert!(near(made.collision_box.min, -half) && near(made.collision_box.max, half));
    // The child is at x = 1 and its wedge spans 0.9..1 x 0..0.4 x 1..1.15.
    assert!(near(made.visualization_box.min, -half));
    assert!(near(made.visualization_box.max, Vec3::new(1., 0.5, 1.15)));
    // ChParserURDF.cpp:275: the boxes are moved by the centre of mass, 0.5 m along Y.
    let (parser, _) = populated(&text, true);
    let made = parser.population().unwrap();
    assert!(near(made.collision_box.min, Vec3::new(-0.5, 0., -0.5)));
    assert!(near(made.collision_box.max, Vec3::new(0.5, 1., 0.5)));
}

#[test]
fn an_ascii_stl_file_makes_a_shape() {
    let mesh = "<collision><geometry><mesh filename='part.STL'/></geometry></collision>";
    let text = pair(mesh, "", true);
    for (quirks, contents, shapes) in [
        (false, tetra_text().into_bytes(), 1),
        (false, tetra(), 1),
        (true, tetra(), 1),
        // C++ reads the text as a binary file and frees memory that it has not allocated.
        (true, tetra_text().into_bytes(), 0),
    ] {
        let mut parser = parser(&text, quirks);
        parser.add_mesh("part.STL", &contents).unwrap();
        parser.populate(&mut nsc()).unwrap();
        let model = parser.populated_body("base").unwrap().collision.as_ref();
        assert_eq!(model.map_or(0, |m| m.num_shapes()), shapes);
        let warnings = parser.population().unwrap().warnings.len();
        assert_eq!(warnings, 1 - shapes);
    }
}

#[test]
fn a_second_robot_has_its_own_joints() {
    let text = pair(BALL, BALL, true);
    for (quirks, bodies) in [(false, [2, 3]), (true, [0, 1])] {
        let (first, mut system) = populated(&text, quirks);
        let mut second = parser(&text, quirks);
        second.populate(&mut system).unwrap();
        assert_eq!(first.link("weld").unwrap().bodies, [0, 1]);
        // ChParserURDF.cpp:575 finds the bodies of the first robot.
        assert_eq!(second.link("weld").unwrap().bodies, bodies);
        assert_eq!(second.body("child", &system), Some(bodies[1]));
        assert_eq!(second.root_body(), Some(2));
        assert_eq!(second.link("weld").unwrap().rows, 1..2);
    }
}

#[test]
fn a_sole_centred_shape_reaches_the_contacts() {
    let (made, system) = populated(&pair(BALL, TURNED_WEDGE, true), false);
    let [ball, wedge] = ["base", "child"].map(|name| made.body(name, &system).unwrap());
    assert_eq!(system.bodies()[ball].radius, 0.5);
    assert_eq!(
        system.bodies()[ball].material.friction,
        Some(f64::from(0.8_f32))
    );
    // The wedge is not at the frame of its link.
    assert!(system.bodies()[wedge].mesh.is_none());
    // At that frame it takes part with the sweep radius of ChParserURDF.cpp:467.
    let centred = "<collision><geometry><mesh filename='wedge.obj'/></geometry></collision>";
    let (_, system) = populated(&pair(BALL, centred, true), false);
    assert!(system.bodies()[wedge].mesh.is_some());
    assert_eq!(system.bodies()[wedge].mesh_sweep_radius, 0.002);
    // Every value of the material reaches the body.
    let mut p = parser(&pair(BALL, "", true), false);
    p.set_body_contact_material("base", ICE).unwrap();
    let mut soft = smc();
    p.populate(&mut soft).unwrap();
    let body = &soft.bodies()[0];
    let (hertz, smc) = (&body.hertz_material, &body.smc_material);
    assert_eq!(body.material.friction, Some(f64::from(ICE.mu)));
    assert_eq!(body.material.restitution, Some(f64::from(ICE.cr)));
    assert_eq!(
        [hertz.young, hertz.poisson, smc.kn, smc.gn, smc.kt, smc.gt],
        [ICE.young, ICE.poisson, ICE.kn, ICE.gn, ICE.kt, ICE.gt].map(f64::from)
    );
    // Alone, the ball rests on a box once its collision is on, as after ChBody::EnableCollision.
    let inertia = "<inertia ixx='1' ixy='0' ixz='0' iyy='1' iyz='0' izz='1'/>";
    let alone = format!(
        "<robot name='r'><link name='ball'><inertial><mass value='1'/>{inertia}</inertial>{BALL}</link></robot>"
    );
    let (_, mut system) = populated(&alone, false);
    let ball = 0;
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -1.), Vec3::new(9., 9., 1.)).unwrap();
    floor.fixed = true;
    system.add_body(floor);
    system.gravity = Vec3::new(0., 0., -9.81);
    let mut falling = system.clone();
    system.body_mut(ball).unwrap().collide = true;
    for _ in 0..50 {
        system.step(1e-3).unwrap();
        falling.step(1e-3).unwrap();
    }
    // Measured 3.8e-6 m/s, against 0.49 m/s without the contact.
    assert!(system.bodies()[ball].velocity.norm() < 2e-5);
    assert!(falling.bodies()[ball].velocity.z < -0.4);
}

#[test]
fn chains_of_links_without_inertia_end_at_one_body() {
    // C++ reads a null body here (ChParserURDF.cpp:520).
    let text = "<robot name='chain'><link name='ground'/>
        <link name='a'><collision><geometry><sphere radius='1'/></geometry></collision></link>
        <link name='b'><collision><geometry><sphere radius='2'/></geometry></collision></link>
        <link name='c'><inertial><mass value='1'/><inertia ixx='1' ixy='0' ixz='0' iyy='1' iyz='0' izz='1'/></inertial></link>
        <joint name='ga' type='fixed'><parent link='ground'/><child link='a'/><origin xyz='1 0 0' rpy='0 0 1.5707963267948966'/></joint>
        <joint name='ab' type='fixed'><parent link='a'/><child link='b'/><origin xyz='2 0 0'/></joint>
        <joint name='bc' type='floating'><parent link='b'/><child link='c'/><origin xyz='0 0 3'/></joint></robot>";
    let (parser, system) = populated(text, false);
    let ground = parser.populated_body("ground").unwrap();
    let model = ground.collision.as_ref().unwrap();
    let at = |i: usize| model.shape_instance(i).unwrap().frame.position;
    assert!(near(at(0), Vec3::X) && near(at(1), Vec3::new(1., 2., 0.)));
    let link = parser.link("bc").unwrap();
    assert_eq!((link.bodies, link.rows.clone()), ([0, 1], 0..0));
    assert!(near(link.frame.position, Vec3::new(1., 2., 3.)));
    let ground = &system.bodies()[0];
    assert!(ground.fixed && ground.mass() == 1.);
}

#[test]
fn stops_beyond_half_a_turn_do_not_act() {
    let model = |lower: f64, upper: f64| {
        MODEL.replace(
            "lower=\"-1\" upper=\"2\"",
            &format!("lower='{lower}' upper='{upper}'"),
        )
    };
    for (lower, upper, rows) in [(-1., 2., 3), (-4., 2., 2), (-6.3, 6.3, 1)] {
        let (parser, system) = populated(&model(lower, upper), false);
        let made = parser.link("hinge").unwrap();
        assert_eq!(made.rows.len(), rows);
        let joints = &system.joints[made.rows.clone()];
        assert!(joints[1..].iter().all(|j| matches!(j, Joint::Drive(_))));
        let (parser, _) = populated(&model(lower, upper), true);
        assert_eq!(parser.link("hinge").unwrap().rows.len(), 3);
    }
}

/// A refused call leaves the system without bodies and joints and the parser ready for another call.
fn refused(parser: &mut Parser) -> String {
    let mut system = nsc();
    let error = parser.populate(&mut system).unwrap_err();
    assert!(system.bodies().is_empty() && system.joints.is_empty());
    assert!(parser.population().is_none() && parser.root_body().is_none());
    error
}

#[test]
fn refused_models_leave_the_system_as_it_was() {
    let weld = pair(BALL, BALL, false).replace("type='fixed'", "type='floating'");
    assert!(refused(&mut parser(&weld, false)).contains("not welded"));
    let light = pair(BALL, "", true).replacen("ixx='1'", "ixx='1e-9'", 1);
    assert!(refused(&mut parser(&light, false)).contains("no inertia"));
    let tensor = pair(BALL, "", true).replacen("ixy='0'", "ixy='5'", 1);
    assert!(refused(&mut parser(&tensor, false)).contains("inertia"));
    let far = pair(BALL, "", true).replace("xyz='1 0 0'", "xyz='1e308 1e308 1e308'");
    let mut moved = parser(&far, false);
    moved
        .set_root_init_pose(Frame::new(Vec3::new(1e308, 1e308, 1e308), Quat::IDENTITY))
        .unwrap();
    refused(&mut moved);
    let limits = MODEL.replace("lower=\"-1\" upper=\"2\"", "lower='2' upper='-1'");
    assert!(refused(&mut parser(&limits, false)).contains("reversed"));
    let mut broken = parser(&pair(TURNED_WEDGE, "", true), false);
    broken.add_mesh("wedge.obj", b"v 0 0\nf 1 2 3\n").unwrap();
    assert!(refused(&mut broken).contains("wedge.obj"));
    // The same parser builds the system once the file is good.
    broken.add_mesh("wedge.obj", WEDGE.as_bytes()).unwrap();
    let mut system = nsc();
    broken.populate(&mut system).unwrap();
    assert!(broken.populate(&mut system).is_err());
    assert_eq!(system.bodies().len(), 2);
}

#[test]
fn settings_are_checked_and_end_with_the_build() {
    let mut p = parser(MODEL, false);
    let nan = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    let zero = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(0., 0., 0., 0.),
    };
    assert!(p.set_root_init_pose(nan).is_err() && p.set_root_init_pose(zero).is_err());
    let bad = [
        ContactMaterialData {
            mu: f32::NAN,
            ..ICE
        },
        ContactMaterialData { mu: -1., ..ICE },
        ContactMaterialData { young: -1., ..ICE },
    ];
    for data in bad {
        assert!(p.set_default_contact_material(data).is_err());
        assert!(p.set_body_contact_material("arm", data).is_err());
    }
    assert!(p.set_body_contact_material("none", ICE).is_err());
    let hull = MeshCollisionType::ConvexHull;
    assert!(p.set_body_mesh_collision_type("none", hull).is_err());
    assert!(p.add_mesh("other.obj", b"").is_err());
    let system = &mut nsc();
    let law = Modulation::Constant(1.);
    assert!(p.set_motor_function("hinge", law, system).is_err());
    assert!(p.link("hinge").is_none() && p.body("arm", system).is_none());
    let mut nothing = |_: &mut XmlElement, _: &mut System| {};
    assert!(p.custom_process("gazebo", &mut nothing, system).is_err());
    assert_eq!(
        p.print_chrono_bodies(system),
        "Body list in Chrono system\n\n"
    );
    assert_eq!(p.print_chrono_joints(), "Joint list in Chrono system\n\n");

    // None of the refused calls has changed the model.
    p.populate(system).unwrap();
    let (other, _) = populated(MODEL, false);
    let texts = [&p, &other].map(|p| format!("{:?}", p.population().unwrap().collision_box));
    assert_eq!(texts[0], texts[1]);
    assert_eq!(
        p.collision_geometry("arm").unwrap().materials,
        [ContactMaterialData::default()]
    );

    assert!(p.set_root_init_pose(Frame::IDENTITY).is_err());
    assert!(p.set_default_contact_material(ICE).is_err());
    assert!(p.set_body_contact_material("arm", ICE).is_err());
    assert!(p.set_body_mesh_collision_type("arm", hull).is_err());
    assert!(p.set_all_bodies_mesh_collision_type(hull).is_err());
    assert!(p.enable_collision_visualization().is_err());
    assert!(p.set_compiled_quirks(true).is_err());
    assert!(p.add_mesh("wedge.obj", b"").is_err());
    let speed = ActuationType::Speed;
    assert!(p.set_joint_actuation_type("hinge", speed).is_err());
    assert!(p.set_all_joints_actuation_type(speed).is_err());
}

#[test]
fn motor_functions_are_checked() {
    let step = Modulation::SineStep {
        start: 0.,
        end: 1.,
        from: 0.,
        to: 1.,
    };
    for kind in [
        ActuationType::Position,
        ActuationType::Speed,
        ActuationType::Force,
    ] {
        let mut p = parser(MODEL, false);
        p.set_joint_actuation_type("hinge", kind).unwrap();
        let mut system = nsc();
        p.populate(&mut system).unwrap();
        let before = format!("{:?}", system.joints);
        for law in [
            Modulation::Constant(f64::NAN),
            Modulation::Ramp {
                intercept: f64::INFINITY,
                slope: 0.,
            },
        ] {
            assert!(p.set_motor_function("hinge", law, &mut system).is_err());
        }
        // A position needs the derivative of its function.
        let accepted = p.set_motor_function("hinge", step, &mut system).is_ok();
        assert_eq!(accepted, kind != ActuationType::Position);
        let law = Modulation::Constant(0.);
        for name in ["none", "shelf", "rail_of_the_extra_long_bare_link", "weld"] {
            assert!(p.set_motor_function(name, law, &mut system).is_err());
        }
        assert_eq!(format!("{:?}", system.joints), before);
        // A system without the joints of the parser.
        assert!(p.set_motor_function("hinge", law, &mut nsc()).is_err());
    }
}

#[test]
fn a_joint_reads_only_the_limits_that_it_uses() {
    // Exporters keep the limit element when they lock a joint; urdfdom and ChParserURDF take it as it is.
    let model = |kind: &str| {
        let text = MODEL.replace("lower=\"-1\" upper=\"2\"", "lower='2' upper='-1'");
        text.replacen("type=\"revolute\"", &format!("type=\"{kind}\""), 1)
    };
    for kind in ["fixed", "floating", "planar", "continuous"] {
        for quirks in [false, true] {
            populated(&model(kind), quirks);
        }
    }
    // A motor has no stops.
    for kind in ["revolute", "prismatic"] {
        let mut p = parser(&model(kind), false);
        assert!(refused(&mut p).contains("reversed"));
        p.set_joint_actuation_type("hinge", ActuationType::Speed)
            .unwrap();
        p.populate(&mut nsc()).unwrap();
    }
    // Omitted limits are zero and hold the joint in place.
    let omitted = MODEL.replace("lower=\"-1\" upper=\"2\"", "");
    for kind in ["revolute", "prismatic"] {
        let text = omitted.replacen("type=\"revolute\"", &format!("type=\"{kind}\""), 1);
        let (p, mut system) = populated(&text, false);
        system.gravity = Vec3::new(0., 3., -9.);
        let made = p.link("hinge").unwrap().bodies;
        let relative = |s: &System| {
            let [a, b] = made.map(|i| s.bodies()[i].reference_moving_frame().frame);
            a.inverse() * b
        };
        let before = relative(&system);
        system.body_mut(made[1]).unwrap().velocity = Vec3::new(0.3, 0.2, 0.1);
        (0..20).for_each(|_| system.step(1e-3).unwrap());
        let after = relative(&system);
        let turn = (before.rotation.conjugate() * after.rotation).w.abs();
        assert!((after.position - before.position).norm() < 1e-4, "{kind}");
        assert!(turn > 1. - 1e-8, "{kind}: {turn}");
    }
}

#[test]
fn a_ball_beside_the_centre_of_mass_rests_on_its_link_frame() {
    let ball = pair(BALL, "", true);
    let (p, mut system) = populated(&ball, false);
    let id = p.body("base", &system).unwrap();
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -1.), Vec3::new(9., 9., 1.)).unwrap();
    floor.fixed = true;
    system.add_body(floor);
    system.body_mut(id).unwrap().collide = true;
    system.gravity = Vec3::new(0., 0., -9.81);
    system.step(1e-3).unwrap();
    let contacts = system.contact_reports();
    assert_eq!(contacts.len(), 1);
    // The ball of 0.5 m around the link frame overlaps the floor by 0.5 m below that frame.
    let point = contacts[0].hit.contact.point_b;
    assert!(point.x.abs() < 1e-9 && point.y.abs() < 1e-9, "{point:?}");
}

#[test]
fn a_file_name_follows_the_folder_of_the_model() {
    let text = "<robot name='r'><link name='a'/></robot>";
    let p = Parser::new("robots/arm/arm.urdf", text).unwrap();
    for (name, resolved) in [
        ("meshes/a.obj", "robots/arm/meshes/a.obj"),
        ("file://meshes/a.obj", "robots/arm/meshes/a.obj"),
        ("/data/a.obj", "/data/a.obj"),
        ("file:///data/a.obj", "/data/a.obj"),
        ("package://arm/a.obj", "package://arm/a.obj"),
    ] {
        assert_eq!(p.resolve_filename(name), resolved);
    }
    let p = Parser::new("arm.urdf", text).unwrap();
    assert_eq!(p.resolve_filename("file://a.obj"), "a.obj");
}

#[test]
fn the_root_pose_takes_a_rotation_of_any_length() {
    let made = |length: f64| {
        let mut p = parser(&pair("", "", true), false);
        let pose = pose(1.);
        let q = pose.rotation;
        let rotation = Quat::new(q.w * length, q.x * length, q.y * length, q.z * length);
        p.set_root_init_pose(Frame {
            position: pose.position,
            rotation,
        })
        .unwrap();
        let mut system = nsc();
        p.populate(&mut system).unwrap();
        let frames = system.bodies().iter().map(|b| b.reference_moving_frame());
        frames.map(|f| f.frame).collect::<Vec<_>>()
    };
    let unit = made(1.);
    for (a, b) in unit.iter().zip(made(3.)) {
        assert!(near(a.position, b.position));
        assert!(near(a.rotation.rotate(Vec3::X), b.rotation.rotate(Vec3::X)));
        assert!(near(a.rotation.rotate(Vec3::Y), b.rotation.rotate(Vec3::Y)));
    }
}

#[test]
fn a_link_at_the_inertia_threshold_has_a_body() {
    let model = |mass: &str, moment: &str| {
        format!(
            "<robot name='r'><link name='a'/><link name='b'><inertial><mass value='{mass}'/><inertia ixx='1e-6' ixy='0' \
             ixz='0' iyy='{moment}' iyz='0' izz='1e-6'/></inertial></link><joint name='j' type='fixed'><parent link='a'/>\
             <child link='b'/></joint></robot>"
        )
    };
    for (mass, moment, bodies) in [
        ("1e-6", "1e-6", 2),
        ("9.9e-7", "1e-6", 1),
        ("1e-6", "9.9e-7", 1),
    ] {
        let (_, system) = populated(&model(mass, moment), false);
        assert_eq!(system.bodies().len(), bodies, "{mass} {moment}");
    }
}

#[test]
fn every_kind_of_motor_is_printed_as_actuated() {
    for kind in ["revolute", "prismatic"] {
        for actuation in [
            ActuationType::Position,
            ActuationType::Speed,
            ActuationType::Force,
        ] {
            let text = MODEL.replacen("type=\"revolute\"", &format!("type=\"{kind}\""), 1);
            let mut p = parser(&text, false);
            p.set_joint_actuation_type("hinge", actuation).unwrap();
            p.populate(&mut nsc()).unwrap();
            let print = p.print_chrono_joints();
            let mut lines = print.lines().filter(|l| l.contains("hinge"));
            assert!(lines.next().unwrap().ends_with("Actuated? Y"), "{kind}");
        }
    }
}

#[test]
fn a_custom_change_that_is_not_xml_is_refused() {
    let text = "<robot name='r'><link name='a'/><gazebo/></robot>";
    let (p, mut system) = populated(text, false);
    for bad in ["a-->b", "\u{1}"] {
        let mut change = |element: &mut XmlElement, _: &mut System| {
            element.content.push(XmlContent::Comment(bad.into()));
        };
        assert!(p
            .custom_process("gazebo", &mut change, &mut system)
            .is_err());
    }
}

/// A flat strip of `n` triangles with `n + 2` vertices.
fn strip(n: usize) -> String {
    let mut out = String::new();
    for i in 0..n + 2 {
        out.push_str(&format!("v {} {} 0\n", i / 2, i % 2));
    }
    for i in 1..=n {
        out.push_str(&format!("f {} {} {}\n", i, i + 1, i + 2));
    }
    out
}

#[test]
fn mesh_limits() {
    let mesh = "<collision><geometry><mesh filename='wedge.obj'/></geometry></collision>";
    // Two uses of one file count twice.
    let text = pair(mesh, mesh, true);
    for (n, good) in [
        (MAX_MESH_ELEMENTS / 2 - 2, true),
        (MAX_MESH_ELEMENTS / 2 - 1, false),
    ] {
        let mut p = parser(&text, false);
        p.add_mesh("wedge.obj", strip(n).as_bytes()).unwrap();
        if good {
            p.populate(&mut nsc()).unwrap();
        } else {
            assert!(refused(&mut p).contains("exceed"));
        }
    }
    for (n, good) in [(MAX_SHAPES / 2 - 3, true), (MAX_SHAPES / 2 - 2, false)] {
        let mut p = parser(&text, false);
        p.set_all_bodies_mesh_collision_type(MeshCollisionType::NodeCloud)
            .unwrap();
        p.add_mesh("wedge.obj", strip(n).as_bytes()).unwrap();
        if good {
            p.populate(&mut nsc()).unwrap();
        } else {
            assert!(refused(&mut p).contains("shapes"));
        }
    }
    // Long file names count for every use.
    let names = |n: usize| {
        let mesh = "<visual><geometry><mesh filename='NAME'/></geometry></visual>";
        pair(&mesh.replace("NAME", &"n".repeat(n)), "", true)
    };
    let own = "shapes.urdf".len();
    parser(&names((1 << 20) - own), false)
        .populate(&mut nsc())
        .unwrap();
    assert!(refused(&mut parser(&names((1 << 20) + 1 - own), false)).contains("names"));
    let mut p = parser(&pair(mesh, "", true), false);
    let mut bytes = vec![b'#'; MAX_MESH_BYTES];
    p.add_mesh("wedge.obj", &bytes).unwrap();
    bytes.push(b'#');
    assert!(p.add_mesh("wedge.obj", &bytes).is_err());
    // Replacing a file gives its bytes back.
    p.add_mesh("wedge.obj", WEDGE.as_bytes()).unwrap();
    p.populate(&mut nsc()).unwrap();
}
