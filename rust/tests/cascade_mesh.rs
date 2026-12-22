//! Tessellation of STEP shapes against ChCascadeMeshTools::
//! FillTriangleMeshFromCascade and the exact BRepGProp area and volume,
//! from cascade-mesh.sh. The triangles differ from OCCT's by design: the
//! replay checks closure and the bounds that the deflection implies.
use chrono_rs::math::Vec3;
use chrono_rs::step;
use chrono_rs::surface::TriangleMesh;
use std::collections::BTreeMap;

const FILES: [&str; 2] = [
    include_str!("../../data/cascade/assembly.stp"),
    include_str!("../../data/cascade/IRB7600_23_500_m2000_rev1_01_decorated.stp"),
];

fn rows() -> Vec<Vec<f64>> {
    include_str!("cascade-mesh.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

/// Each directed edge once, and its reverse once: written apart from
/// TriangleMesh::is_closed so that the two checks cannot share a fault.
fn watertight(mesh: &TriangleMesh) -> bool {
    let mut directed = BTreeMap::new();
    for f in mesh.faces() {
        if f[0] == f[1] || f[1] == f[2] || f[0] == f[2] {
            return false;
        }
        for k in 0..3 {
            *directed.entry((f[k], f[(k + 1) % 3])).or_insert(0) += 1;
        }
    }
    directed
        .iter()
        .all(|(&(a, b), &n)| n == 1 && directed.get(&(b, a)) == Some(&1))
}

// Volume bound: every point of the surface lies within the deflection of
// the mesh, so the enclosed volumes differ by at most area × deflection.
// The probes sample the deviation; the bound holds with this margin.
const MARGIN: f64 = 1.;

#[test]
fn closed_meshes_within_the_deflection_bound() {
    let rows = rows();
    assert_eq!(rows.len(), 129);
    let mut worst = 0f64;
    let mut cpp_worst = 0f64;
    let (mut area_worst, mut cpp_area) = (0f64, 0f64);
    let mut checked = 0;
    let mut refused = vec![];
    for r in &rows {
        assert_eq!(r.len(), 11);
        let (file, index, deflection, angular) = (r[0] as usize, r[1] as usize, r[2], r[3]);
        let (area, volume) = (r[8], r[9]);
        let settings = step::Triangulate::new(deflection, false, angular).unwrap();
        let Some(mesh) = step::tessellate(FILES[file], index, &settings) else {
            refused.push((file, index, deflection));
            continue;
        };
        assert!(watertight(&mesh) && mesh.is_closed(), "{r:?}");
        let error = (mesh.signed_volume() - volume).abs() / (area * deflection);
        assert!(error <= MARGIN, "{r:?} {}", mesh.signed_volume());
        worst = worst.max(error);
        cpp_worst = cpp_worst.max((r[7] - volume).abs() / (area * deflection));
        // The area has no bound in the deflection alone (it depends on the
        // curvature radii); it is reported next to Chrono's.
        area_worst = area_worst.max((mesh.area() / area - 1.).abs());
        if (mesh.area() / area - 1.).abs() > 0.02 {
            eprintln!(
                "area {file} {index} {deflection} {} {} faces {}",
                mesh.area(),
                area,
                mesh.faces().len()
            );
        }
        cpp_area = cpp_area.max((r[6] / area - 1.).abs());
        checked += 1;
    }
    eprintln!(
        "checked {checked}, worst volume error {worst:.3} (Chrono {cpp_worst:.3}) of area x \
         deflection, worst relative area error {area_worst:.2e} (Chrono {cpp_area:.2e}), \
         refused {refused:?}"
    );
    assert!(refused.is_empty());
}

#[test]
fn rejects_settings_and_indices_without_output() {
    let text = FILES[0];
    for (d, a) in [
        (0., 0.5),
        (f64::NAN, 0.5),
        (2e3, 0.5),
        (1e-3, 0.),
        (1e-3, 4.),
        (1e-8, 0.5),
    ] {
        assert!(step::Triangulate::new(d, false, a).is_none());
    }
    let settings = step::Triangulate::default();
    assert_eq!(settings, step::Triangulate::new(0.05, false, 0.5).unwrap());
    assert!(step::tessellate(text, 3, &settings).is_none());
    assert!(step::tessellate(&text.replace("CLOSED_SHELL", "OPEN_SHELL"), 1, &settings).is_none());
    // A relative deflection scales with the largest side of the box.
    let relative = step::Triangulate::new(0.01, true, 0.5).unwrap();
    let absolute = step::Triangulate::new(0.01 * 0.18, false, 0.5).unwrap();
    let a = step::tessellate(text, 1, &relative).unwrap();
    let b = step::tessellate(text, 1, &absolute).unwrap();
    let size = |m: &TriangleMesh| {
        let (lo, hi) = m.vertices().iter().fold(
            (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY)),
            |(lo, hi), &p| (lo.min(p), hi.max(p)),
        );
        let d = hi - lo;
        d.x.max(d.y).max(d.z)
    };
    assert!((size(&a) - 0.18).abs() < 1e-9, "{}", size(&a));
    assert_eq!(a.faces(), b.faces());
}

// A can (radius R, height H) and a dome (radius R) in the length unit of
// UNIT, with coordinates in that unit: one ADVANCED_BREP each, analytic
// faces only. The cylinder has two winding loops (a band), the sphere one
// loop and a pole.
const R: f64 = 0.05;
const H: f64 = 0.1;

fn primitives(unit: &str, per_metre: f64) -> String {
    let (r, h) = (R * per_metre, H * per_metre);
    let length = match unit {
        "m" => "#21 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.) );".to_string(),
        "mm" => "#21 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );".to_string(),
        _ => "#21 = ( CONVERSION_BASED_UNIT('INCH',#26) LENGTH_UNIT() NAMED_UNIT(#28) );
#26 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#27);
#27 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#28 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);"
            .to_string(),
    };
    let mut text = format!(
        "ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('','',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('');
#5 = PRODUCT_DEFINITION_CONTEXT('',#1,'design');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#20 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#25)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#21,#22,#23)) REPRESENTATION_CONTEXT('','') );
{length}
#22 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#23 = ( NAMED_UNIT(*) SOLID_ANGLE_UNIT() SI_UNIT($,.STERADIAN.) );
#25 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-7),#21,'','');
#40 = CARTESIAN_POINT('',(0.,0.,0.));
#41 = CARTESIAN_POINT('',(0.,0.,{h:?}));
#44 = DIRECTION('',(0.,0.,1.));
#45 = DIRECTION('',(1.,0.,0.));
#46 = AXIS2_PLACEMENT_3D('',#40,#44,#45);
#47 = AXIS2_PLACEMENT_3D('',#41,#44,#45);
"
    );
    // The two products differ in their faces only.
    for (k, name) in [(0, "can"), (100, "dome")] {
        let e = |n: u32| n + k;
        text += &format!(
            "#{} = PRODUCT('{name}','{name}','',(#2));
#{} = PRODUCT_DEFINITION_FORMATION('','',#{});
#{} = PRODUCT_DEFINITION('design','',#{},#5);
#{} = PRODUCT_DEFINITION_SHAPE('','',#{});
#{} = SHAPE_DEFINITION_REPRESENTATION(#{},#{});
#{} = ADVANCED_BREP_SHAPE_REPRESENTATION('{name}',(#{}),#20);
#{} = MANIFOLD_SOLID_BREP('',#{});
#{} = CARTESIAN_POINT('',({r:?},0.,0.));
#{} = VERTEX_POINT('',#{});
#{} = CIRCLE('',#46,{r:?});
#{} = EDGE_CURVE('',#{},#{},#{},.T.);
#{} = ORIENTED_EDGE('',*,*,#{},.T.);
#{} = ORIENTED_EDGE('',*,*,#{},.F.);
#{} = EDGE_LOOP('',(#{}));
#{} = FACE_OUTER_BOUND('',#{},.T.);
#{} = PLANE('',#46);
#{} = ADVANCED_FACE('',(#{}),#{},.F.);
#{} = EDGE_LOOP('',(#{}));
#{} = FACE_BOUND('',#{},.T.);
",
            e(3),
            e(4),
            e(3),
            e(6),
            e(4),
            e(7),
            e(6),
            e(8),
            e(7),
            e(9),
            e(9),
            e(10),
            e(10),
            e(11),
            e(42),
            e(50),
            e(42),
            e(52),
            e(54),
            e(50),
            e(50),
            e(52),
            e(56),
            e(54),
            e(57),
            e(54),
            e(60),
            e(57),
            e(61),
            e(60),
            e(62),
            e(30),
            e(61),
            e(62),
            e(68),
            e(56),
            e(67),
            e(68),
        );
    }
    text += &format!(
        "#11 = CLOSED_SHELL('',(#30,#31,#32));
#43 = CARTESIAN_POINT('',({r:?},0.,{h:?}));
#51 = VERTEX_POINT('',#43);
#53 = CIRCLE('',#47,{r:?});
#55 = EDGE_CURVE('',#51,#51,#53,.T.);
#58 = ORIENTED_EDGE('',*,*,#55,.T.);
#59 = ORIENTED_EDGE('',*,*,#55,.F.);
#63 = EDGE_LOOP('',(#58));
#64 = FACE_OUTER_BOUND('',#63,.T.);
#65 = PLANE('',#47);
#31 = ADVANCED_FACE('',(#64),#65,.T.);
#66 = CYLINDRICAL_SURFACE('',#46,{r:?});
#70 = EDGE_LOOP('',(#59));
#69 = FACE_BOUND('',#70,.T.);
#32 = ADVANCED_FACE('',(#67,#69),#66,.T.);
#111 = CLOSED_SHELL('',(#130,#131));
#166 = SPHERICAL_SURFACE('',#46,{r:?});
#131 = ADVANCED_FACE('',(#167),#166,.T.);
ENDSEC;
END-ISO-10303-21;
"
    );
    text
}

// Distance from a point to the nearest exact face of the can or dome.
fn off_surface(dome: bool, p: Vec3) -> f64 {
    let rho = p.x.hypot(p.y);
    if dome {
        p.z.abs().min((p.norm() - R).abs())
    } else {
        p.z.abs().min((p.z - H).abs()).min((rho - R).abs())
    }
}

#[test]
fn chord_error_volume_and_length_unit_of_primitives() {
    let exact = [
        std::f64::consts::PI * R * R * H,
        2. / 3. * std::f64::consts::PI * R.powi(3),
    ];
    let texts = [("m", 1.), ("mm", 1000.), ("inch", 1. / 0.0254)].map(|(u, k)| primitives(u, k));
    for text in &texts {
        let shapes = step::parse(text).unwrap();
        assert_eq!(
            shapes.iter().map(|s| s.path.as_str()).collect::<Vec<_>>(),
            ["can", "dome"]
        );
        for (s, v) in shapes.iter().zip(exact) {
            assert!((s.volume / v - 1.).abs() < 1e-12, "{} {}", s.volume, v);
        }
    }
    for (deflection, angular) in [(1e-3, 0.5), (1e-4, 0.5), (2e-3, 0.1)] {
        let settings = step::Triangulate::new(deflection, false, angular).unwrap();
        for (index, &volume) in exact.iter().enumerate() {
            // The same part in metres, millimetres and inches: each mesh,
            // in metres, meets the bounds. Cocircular quads of the cylinder
            // can flip either way after rounding, so triangles may differ.
            for text in &texts {
                let mesh = &step::tessellate(text, index, &settings).unwrap();
                assert!(watertight(mesh));
                let mut chord = 0f64;
                let v = mesh.vertices();
                for f in mesh.faces() {
                    for w in [
                        [0.5, 0.5, 0.],
                        [0., 0.5, 0.5],
                        [0.5, 0., 0.5],
                        [1. / 3.; 3],
                        [0.25, 0.25, 0.5],
                        [0.1, 0.1, 0.8],
                    ] {
                        let p = v[f[0]] * w[0] + v[f[1]] * w[1] + v[f[2]] * w[2];
                        chord = chord.max(off_surface(index == 1, p));
                    }
                }
                for p in v {
                    assert!(off_surface(index == 1, *p) < 1e-15);
                }
                assert!(chord <= deflection, "{index} {deflection} {chord}");
                let area = if index == 0 {
                    2. * std::f64::consts::PI * R * (R + H)
                } else {
                    3. * std::f64::consts::PI * R * R
                };
                let error = (mesh.signed_volume() - volume).abs();
                assert!(error <= area * deflection, "{error}");
                // Bisected interiors: the mesh is finer where the deflection is.
                eprintln!(
                    "{index} {deflection} {angular} chord {chord:.3e} triangles {}",
                    mesh.faces().len()
                );
            }
        }
    }
}

// The bottom disk of the can as a plane facing -Z with same_sense .T.
// instead of a plane facing +Z with same_sense .F.: one face, two
// encodings of its orientation, the same solid.
#[test]
fn flipped_same_sense_gives_the_same_solid() {
    let text = primitives("m", 1.);
    let flipped = text
        .replace("#62 = PLANE('',#46);", "#62 = PLANE('',#80);\n#80 = AXIS2_PLACEMENT_3D('',#40,#81,#45);\n#81 = DIRECTION('',(0.,0.,-1.));")
        .replace("#30 = ADVANCED_FACE('',(#61),#62,.F.);", "#30 = ADVANCED_FACE('',(#61),#62,.T.);");
    assert_ne!(flipped, text);
    let [a, b] = [&text, &flipped].map(|t| step::parse(t).unwrap());
    assert!(
        (a[0].volume - b[0].volume).abs() < 1e-15,
        "{} {}",
        a[0].volume,
        b[0].volume
    );
    assert!((a[0].center - b[0].center).norm() < 1e-15);
    let settings = step::Triangulate::new(1e-3, false, 0.5).unwrap();
    let [m, n] = [&text, &flipped].map(|t| step::tessellate(t, 0, &settings).unwrap());
    assert!(watertight(&n) && n.signed_volume() > 0.);
    assert!((m.signed_volume() - n.signed_volume()).abs() < 1e-12);
    // The sense flag alone flipped: the face points into the solid.
    let wrong = text.replace(
        "#30 = ADVANCED_FACE('',(#61),#62,.F.);",
        "#30 = ADVANCED_FACE('',(#61),#62,.T.);",
    );
    assert!(step::tessellate(&wrong, 0, &settings).is_none());
}

// A STEP real: a decimal point before the exponent.
fn real(x: f64) -> String {
    let s = format!("{x:?}");
    match s.split_once('e') {
        Some((m, e)) if m.contains('.') => format!("{m}E{e}"),
        Some((m, e)) => format!("{m}.E{e}"),
        None => s,
    }
}

// Small STEP texts written by hand: one product, metre units, entity ids
// in order of creation.
struct Text {
    lines: Vec<String>,
}

impl Text {
    fn new() -> Self {
        Self { lines: vec![] }
    }
    fn add(&mut self, entity: String) -> usize {
        self.lines.push(entity);
        self.lines.len() + 100
    }
    fn point(&mut self, p: Vec3) -> usize {
        let [x, y, z] = [p.x, p.y, p.z].map(real);
        self.add(format!("CARTESIAN_POINT('',({x},{y},{z}))"))
    }
    fn direction(&mut self, d: Vec3) -> usize {
        let [x, y, z] = [d.x, d.y, d.z].map(real);
        self.add(format!("DIRECTION('',({x},{y},{z}))"))
    }
    fn axis(&mut self, o: Vec3, z: Vec3, x: Vec3) -> usize {
        let (o, z, x) = (self.point(o), self.direction(z), self.direction(x));
        self.add(format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }
    fn vertex(&mut self, p: Vec3) -> usize {
        let p = self.point(p);
        self.add(format!("VERTEX_POINT('',#{p})"))
    }
    fn line(&mut self, a: (usize, Vec3), b: (usize, Vec3)) -> usize {
        let (p, d) = (self.point(a.1), self.direction((b.1 - a.1).normalized()));
        let v = self.add(format!("VECTOR('',#{d},{})", real((b.1 - a.1).norm())));
        let l = self.add(format!("LINE('',#{p},#{v})"));
        self.add(format!("EDGE_CURVE('',#{},#{},#{l},.T.)", a.0, b.0))
    }
    fn edge(&mut self, a: usize, b: usize, curve: usize) -> usize {
        self.add(format!("EDGE_CURVE('',#{a},#{b},#{curve},.T.)"))
    }
    // A loop of (edge, along) pairs, as a bound with its flag.
    fn bound(&mut self, edges: &[(usize, bool)], outer: bool, flag: bool) -> usize {
        let ids: Vec<String> = edges
            .iter()
            .map(|&(e, along)| {
                let s = if along { ".T." } else { ".F." };
                format!("#{}", self.add(format!("ORIENTED_EDGE('',*,*,#{e},{s})")))
            })
            .collect();
        let l = self.add(format!("EDGE_LOOP('',({}))", ids.join(",")));
        let kind = if outer {
            "FACE_OUTER_BOUND"
        } else {
            "FACE_BOUND"
        };
        let f = if flag { ".T." } else { ".F." };
        self.add(format!("{kind}('',#{l},{f})"))
    }
    fn face(&mut self, bounds: &[usize], surface: usize, same: bool) -> usize {
        let b: Vec<String> = bounds.iter().map(|b| format!("#{b}")).collect();
        let s = if same { ".T." } else { ".F." };
        self.add(format!(
            "ADVANCED_FACE('',({}),#{surface},{s})",
            b.join(",")
        ))
    }
    fn shell(&mut self, faces: &[usize]) -> usize {
        let f: Vec<String> = faces.iter().map(|b| format!("#{b}")).collect();
        self.add(format!("CLOSED_SHELL('',({}))", f.join(",")))
    }
    // Planar faces from vertex loops (first loop outer), each face facing
    // the outward normal of its outer loop; `flip` reverses all loops of a
    // shell (a shell facing inward).
    // `reverse` writes each loop backwards under a FACE_BOUND flag .F.;
    // `special` puts one face on another surface, same_sense .T..
    fn polyhedron_with(
        &mut self,
        points: &[Vec3],
        faces: &[Vec<Vec<usize>>],
        flip: bool,
        reverse: bool,
    ) -> usize {
        self.polyhedron_on(points, faces, flip, reverse, None)
    }
    fn polyhedron_on(
        &mut self,
        points: &[Vec3],
        faces: &[Vec<Vec<usize>>],
        flip: bool,
        reverse: bool,
        special: Option<(usize, usize)>,
    ) -> usize {
        let ids: Vec<usize> = points.iter().map(|&p| self.vertex(p)).collect();
        let mut edges = BTreeMap::new();
        let mut out = vec![];
        for (index, face) in faces.iter().enumerate() {
            let outer = &face[0];
            let mut n = Vec3::ZERO;
            for k in 0..outer.len() {
                let (a, b) = (points[outer[k]], points[outer[(k + 1) % outer.len()]]);
                n += a.cross(b);
            }
            let n = n.normalized() * if flip { -1. } else { 1. };
            let x = (points[outer[1]] - points[outer[0]]).normalized();
            let plane = self.axis(points[outer[0]], n, x);
            let plane = match special {
                Some((i, surface)) if i == index => surface,
                _ => self.add(format!("PLANE('',#{plane})")),
            };
            let mut bounds = vec![];
            for (k, ring) in face.iter().enumerate() {
                let mut list = vec![];
                for j in 0..ring.len() {
                    let (a, b) = (ring[j], ring[(j + 1) % ring.len()]);
                    let key = (a.min(b), a.max(b));
                    let e = match edges.get(&key) {
                        Some(&e) => e,
                        None => {
                            let e =
                                self.line((ids[key.0], points[key.0]), (ids[key.1], points[key.1]));
                            edges.insert(key, e);
                            e
                        }
                    };
                    list.push((e, (a < b) != flip));
                }
                if flip != reverse {
                    list.reverse();
                }
                if reverse {
                    for e in &mut list {
                        e.1 = !e.1;
                    }
                }
                bounds.push(self.bound(&list, k == 0, !reverse));
            }
            out.push(self.face(&bounds, plane, true));
        }
        self.shell(&out)
    }
    // The document with one product whose representation holds `items`.
    fn finish(mut self, items: &[usize]) -> String {
        let items: Vec<String> = items.iter().map(|b| format!("#{b}")).collect();
        let items = items.join(",");
        let mut text = String::from(
            "ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('','',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#3 = PRODUCT('part','part','',(#2));
#4 = PRODUCT_DEFINITION_FORMATION('','',#3);
#5 = PRODUCT_DEFINITION_CONTEXT('',#1,'design');
#6 = PRODUCT_DEFINITION('design','',#4,#5);
#7 = PRODUCT_DEFINITION_SHAPE('','',#6);
#8 = SHAPE_DEFINITION_REPRESENTATION(#7,#9);
#20 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#25)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#21,#22,#23)) REPRESENTATION_CONTEXT('','') );
#21 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.) );
#22 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#23 = ( NAMED_UNIT(*) SOLID_ANGLE_UNIT() SI_UNIT($,.STERADIAN.) );
#25 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-7),#21,'','');
",
        );
        text += &format!("#9 = ADVANCED_BREP_SHAPE_REPRESENTATION('part',({items}),#20);\n");
        for (k, l) in self.lines.drain(..).enumerate() {
            text += &format!("#{} = {l};\n", k + 101);
        }
        text + "ENDSEC;\nEND-ISO-10303-21;\n"
    }
}

fn cube(lo: f64, hi: f64) -> (Vec<Vec3>, Vec<Vec<Vec<usize>>>) {
    let p = (0..8)
        .map(|i| {
            let c = |b: usize| if i >> b & 1 == 1 { hi } else { lo };
            Vec3::new(c(0), c(1), c(2))
        })
        .collect();
    // Outward loops (counter-clockwise seen from outside).
    let f = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    (p, f.iter().map(|r| vec![r.to_vec()]).collect())
}

fn mesh_of(text: &str, deflection: f64) -> Option<TriangleMesh> {
    let settings = step::Triangulate::new(deflection, false, 0.5).unwrap();
    step::tessellate(text, 0, &settings)
}

// A unit cube with a cube cavity: the outer shell, the void shell written
// facing out or in, its ORIENTED_CLOSED_SHELL flag either way, and the
// loops written reversed with FACE_BOUND .F.: one solid each time, closed,
// its cavity facing inward.
#[test]
fn cavity_faces_inward_for_every_flag() {
    for (flip, sense, reverse) in [
        (false, true, false),
        (true, true, false),
        (false, false, false),
        (true, false, true),
        (false, true, true),
    ] {
        let mut t = Text::new();
        let (p, f) = cube(0., 1.);
        let outer = t.polyhedron_with(&p, &f, false, reverse);
        let (p, f) = cube(0.25, 0.75);
        let inner = t.polyhedron_with(&p, &f, flip, reverse);
        let s = if sense { ".T." } else { ".F." };
        let void = t.add(format!("ORIENTED_CLOSED_SHELL('',*,#{inner},{s})"));
        let solid = t.add(format!("BREP_WITH_VOIDS('',#{outer},(#{void}))"));
        let text = t.finish(&[solid]);
        let shapes = step::parse(&text).unwrap();
        assert!(
            (shapes[0].volume - 0.875).abs() < 1e-12,
            "{}",
            shapes[0].volume
        );
        let mesh = mesh_of(&text, 1e-3).unwrap();
        assert!(watertight(&mesh), "{flip} {sense} {reverse}");
        assert!((mesh.signed_volume() - 0.875).abs() < 1e-12);
        // The triangles of the cavity, alone, enclose a negative volume.
        let inside: Vec<[usize; 3]> = mesh
            .faces()
            .iter()
            .filter(|f| {
                f.iter()
                    .all(|&i| (mesh.vertices()[i] - Vec3::splat(0.5)).norm() < 0.5)
            })
            .copied()
            .collect();
        assert_eq!(inside.len(), 12);
        let cavity = TriangleMesh::new(mesh.vertices().to_vec(), inside).unwrap();
        assert!((cavity.signed_volume() + 0.125).abs() < 1e-12);
    }
}

// A box under a bicubic B-spline face z = h + a u v over the unit square
// (control points (i/3, j/3, h + a ij/9), straight boundary lines): the
// exact volume is h + a/4, and every probe lies within the deflection of
// the surface.
#[test]
fn exact_bicubic_face() {
    let (h, a) = (0.5, 0.8);
    for deflection in [1e-2, 1e-3, 1e-4] {
        let mut t = Text::new();
        let rows: Vec<String> = (0..4)
            .map(|i| {
                let row: Vec<String> = (0..4)
                    .map(|j| {
                        let (u, v) = (i as f64 / 3., j as f64 / 3.);
                        format!("#{}", t.point(Vec3::new(u, v, h + a * u * v)))
                    })
                    .collect();
                format!("({})", row.join(","))
            })
            .collect();
        let patch = t.add(format!(
            "B_SPLINE_SURFACE_WITH_KNOTS('',3,3,({}),.UNSPECIFIED.,.F.,.F.,.F.,(4,4),(4,4),(0.,1.),(0.,1.),.UNSPECIFIED.)",
            rows.join(",")
        ));
        let (mut p, f) = cube(0., 1.);
        for (k, q) in p.iter_mut().enumerate() {
            if k >= 4 {
                q.z = h + a * q.x * q.y;
            }
        }
        // Face 1 is the top, [4, 5, 7, 6].
        let shell = t.polyhedron_on(&p, &f, false, false, Some((1, patch)));
        let solid = t.add(format!("MANIFOLD_SOLID_BREP('',#{shell})"));
        let text = t.finish(&[solid]);
        let exact = h + a / 4.;
        let shapes = step::parse(&text).unwrap();
        assert!(
            (shapes[0].volume - exact).abs() < 1e-12,
            "{}",
            shapes[0].volume
        );
        let mesh = mesh_of(&text, deflection).unwrap();
        assert!(watertight(&mesh));
        let area = mesh.area();
        assert!((mesh.signed_volume() - exact).abs() <= area * deflection);
        let v = mesh.vertices();
        let mut chord = 0f64;
        for f in mesh.faces() {
            for w in [
                [0.5, 0.5, 0.],
                [0., 0.5, 0.5],
                [0.5, 0., 0.5],
                [1. / 3.; 3],
                [0.1, 0.1, 0.8],
            ] {
                let q = v[f[0]] * w[0] + v[f[1]] * w[1] + v[f[2]] * w[2];
                if q.z > h * 0.999 && q.x > 1e-9 && q.x < 1. - 1e-9 && q.y > 1e-9 && q.y < 1. - 1e-9
                {
                    // Vertical distance over the slope factor: the normal
                    // distance to first order.
                    let g = Vec3::new(-a * q.y, -a * q.x, 1.);
                    chord = chord.max((q.z - h - a * q.x * q.y).abs() / g.norm());
                }
            }
        }
        for q in v.iter().filter(|q| q.z > 0.) {
            assert!((q.z - h - a * q.x * q.y).abs() < 1e-12, "{q:?}");
        }
        assert!(chord <= deflection, "{deflection} {chord}");
        eprintln!(
            "bicubic {deflection} chord {chord:.3e} triangles {}",
            mesh.faces().len()
        );
    }
}

// A half ball x >= 0 bounded by a great circle through both poles: the
// trim of the sphere face runs through the poles and, for each reference
// direction of the sphere, through or along its seam.
#[test]
fn sphere_trim_through_poles_and_seam() {
    let r: f64 = 0.05;
    let exact = 2. / 3. * std::f64::consts::PI * r.powi(3);
    for (seam, start) in [
        (Vec3::X, Vec3::Z),
        (Vec3::Y, Vec3::Z),
        (Vec3::X, Vec3::Y),
        (Vec3::Y, Vec3::Y),
        (Vec3::new(0.6, 0.8, 0.), Vec3::new(0., 0.6, 0.8)),
    ] {
        let mut t = Text::new();
        let v = t.vertex(start * r);
        let circle = t.axis(Vec3::ZERO, Vec3::X, start);
        let circle = t.add(format!("CIRCLE('',#{circle},{r:?})"));
        let e = t.edge(v, v, circle);
        let sphere = t.axis(Vec3::ZERO, Vec3::Z, seam);
        let sphere = t.add(format!("SPHERICAL_SURFACE('',#{sphere},{r:?})"));
        let plane = t.axis(Vec3::ZERO, -Vec3::X, Vec3::Y);
        let plane = t.add(format!("PLANE('',#{plane})"));
        let b = t.bound(&[(e, true)], true, true);
        let curved = t.face(&[b], sphere, true);
        let b = t.bound(&[(e, false)], true, true);
        let flat = t.face(&[b], plane, true);
        let shell = t.shell(&[curved, flat]);
        let solid = t.add(format!("MANIFOLD_SOLID_BREP('',#{shell})"));
        let text = t.finish(&[solid]);
        for deflection in [1e-3, 1e-4] {
            let mesh = mesh_of(&text, deflection);
            let mesh = mesh.unwrap_or_else(|| panic!("{seam:?} {start:?} {deflection}"));
            assert!(watertight(&mesh), "{seam:?} {start:?} {deflection}");
            let area = 3. * std::f64::consts::PI * r * r;
            let error = (mesh.signed_volume() - exact).abs();
            assert!(error <= area * deflection, "{seam:?} {start:?} {error}");
            for q in mesh.vertices() {
                assert!(q.x >= -1e-15 && (q.norm() - r).abs() < 1e-15 || q.x.abs() < 1e-15);
            }
        }
    }
}

// A box with a pyramid pocket whose square opening touches the outer
// wire of the top face at one vertex: the mesh stays closed.
#[test]
fn hole_touching_its_outer_wire() {
    let (mut p, f) = cube(0., 1.);
    // 8: touching vertex on the front top edge; 9..11 the other corners
    // of the opening, 12 the apex.
    p.extend([
        Vec3::new(0.5, 0., 1.),
        Vec3::new(0.8, 0.3, 1.),
        Vec3::new(0.5, 0.6, 1.),
        Vec3::new(0.2, 0.3, 1.),
        Vec3::new(0.5, 0.3, 0.5),
    ]);
    let mut f = f;
    f[1] = vec![vec![4, 8, 5, 7, 6], vec![8, 11, 10, 9]];
    f[2] = vec![vec![0, 1, 5, 8, 4]];
    for (a, b) in [(8, 9), (9, 10), (10, 11), (11, 8)] {
        f.push(vec![vec![a, b, 12]]);
    }
    let mut t = Text::new();
    let shell = t.polyhedron_with(&p, &f, false, false);
    let solid = t.add(format!("MANIFOLD_SOLID_BREP('',#{shell})"));
    let text = t.finish(&[solid]);
    let exact = 1. - 0.18 * 0.5 / 3.;
    let shapes = step::parse(&text).unwrap();
    assert!(
        (shapes[0].volume - exact).abs() < 1e-12,
        "{}",
        shapes[0].volume
    );
    let mesh = mesh_of(&text, 1e-3).expect("touching hole refused");
    assert!(watertight(&mesh));
    assert!((mesh.signed_volume() - exact).abs() < 1e-12);
}

// A wedge 1e-4 m thick at its edge and a prism over a bow tie: the thin
// faces mesh closed; the self-intersecting loops are refused or closed.
#[test]
fn thin_and_self_intersecting_faces() {
    let prism = |base: &[[f64; 2]]| {
        let n = base.len();
        let mut p = vec![];
        for z in [0., 1.] {
            p.extend(base.iter().map(|q| Vec3::new(q[0], q[1], z)));
        }
        let mut f = vec![vec![(0..n).rev().collect()], vec![(n..2 * n).collect()]];
        for k in 0..n {
            let j = (k + 1) % n;
            f.push(vec![vec![k, j, n + j, n + k]]);
        }
        let mut t = Text::new();
        let shell = t.polyhedron_with(&p, &f, false, false);
        let solid = t.add(format!("MANIFOLD_SOLID_BREP('',#{shell})"));
        t.finish(&[solid])
    };
    let thin = prism(&[[0., 0.], [1., 0.], [1., 1e-4]]);
    let mesh = mesh_of(&thin, 1e-3).expect("thin wedge refused");
    assert!(watertight(&mesh));
    assert!((mesh.signed_volume() - 0.5e-4).abs() < 1e-15);
    // Below the merge limit (1e-5 m at this deflection) the corners of the
    // thin side merge: refused, or closed within area × deflection.
    for t in [2e-5, 5e-6] {
        if let Some(mesh) = mesh_of(&prism(&[[0., 0.], [1., 0.], [1., t]]), 1e-3) {
            assert!(watertight(&mesh), "{t}");
            let error = (mesh.signed_volume() - 0.5 * t).abs();
            assert!(error <= mesh.area() * 1e-3, "{t} {error}");
            eprintln!("wedge {t}: volume {:e}", mesh.signed_volume());
        }
    }
    let bow = prism(&[[0., 0.], [1., 1.], [1., 0.], [0., 2.]]);
    let begin = std::time::Instant::now();
    let bow = mesh_of(&bow, 1e-3);
    if let Some(mesh) = &bow {
        assert!(watertight(mesh));
    }
    eprintln!("bow tie meshed {} in {:?}", bow.is_some(), begin.elapsed());
}

// The can of `primitives` with its side face as a SURFACE_OF_REVOLUTION
// of a line about Z: the same solid, meshed closed within the bound.
#[test]
fn surface_of_revolution() {
    let text = primitives("m", 1.).replace(
        &format!("#66 = CYLINDRICAL_SURFACE('',#46,{R:?});"),
        &format!(
            "#66 = SURFACE_OF_REVOLUTION('',#90,#91);
#90 = LINE('',#92,#93);
#92 = CARTESIAN_POINT('',({R:?},0.,0.));
#93 = VECTOR('',#44,{H:?});
#91 = AXIS1_PLACEMENT('',#40,#44);"
        ),
    );
    assert!(text.contains("SURFACE_OF_REVOLUTION"));
    let exact = std::f64::consts::PI * R * R * H;
    let area = 2. * std::f64::consts::PI * R * (R + H);
    for deflection in [1e-3, 1e-4] {
        let mesh = mesh_of(&text, deflection).unwrap();
        assert!(watertight(&mesh));
        let error = (mesh.signed_volume() - exact).abs();
        assert!(error <= area * deflection, "{error}");
        for p in mesh.vertices() {
            assert!(off_surface(false, *p) < 1e-15, "{p:?}");
        }
    }
}

// The mesh of an assembly holds its components at their placements: the
// root mesh in world space is the union of the leaf meshes, each placed by
// its own frame (a rigid move leaves the volume alone, so the replay of
// the data files cannot see a wrong placement).
#[test]
fn assembly_mesh_places_its_components() {
    let text = FILES[0];
    let shapes = step::parse(text).unwrap();
    let settings = step::Triangulate::new(2e-3, false, 0.5).unwrap();
    let world = |index: usize| {
        let mesh = step::tessellate(text, index, &settings).unwrap();
        let frame = shapes[index].frame;
        let mut v: Vec<[f64; 3]> = mesh
            .vertices()
            .iter()
            .map(|&p| {
                let q = frame.transform_point(p);
                [q.x, q.y, q.z]
            })
            .collect();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        (v, mesh.faces().len())
    };
    let (root, root_faces) = world(0);
    let leaves: Vec<usize> = (0..shapes.len())
        .filter(|&i| !shapes.iter().any(|s| s.parent == Some(i)))
        .collect();
    assert_eq!(leaves.len(), 2);
    assert!(leaves
        .iter()
        .any(|&i| shapes[i].frame.position.norm() > 1e-3));
    let (mut union, mut faces) = (vec![], 0);
    for &i in &leaves {
        let (v, f) = world(i);
        union.extend(v);
        faces += f;
    }
    union.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert_eq!(faces, root_faces);
    assert_eq!(union.len(), root.len());
    for (a, b) in root.iter().zip(&union) {
        for k in 0..3 {
            assert!((a[k] - b[k]).abs() < 1e-12, "{a:?} {b:?}");
        }
    }
}
