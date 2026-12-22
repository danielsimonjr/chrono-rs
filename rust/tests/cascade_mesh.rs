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
