//! Replays field-glyphs.csv: ChVisualModelGlyphs::Update and
//! ChVisualModelMesh::Update of src/chrono/fea/multiphysics/ChDrawer.h, by
//! `chrono_rs::field::glyph_model::GlyphModel` and
//! `chrono_rs::field::drawer::MeshModel` with `compiled_quirks`: the glyphs
//! at nodes and material points, the values extrapolated from the points to
//! the vertices, and the colors.
//!
//! Tolerance: 3e-14 of the largest absolute entry of a row (at least 1;
//! measured 3.4e-15), the colors exact. The signs of eigenvectors are arbitrary, so each axis is compared up
//! to its sign, within 2e-14 (measured 2.9e-15).
use chrono_rs::color::{Color, Colormap};
use chrono_rs::field::deformation::PointTensor;
use chrono_rs::field::drawer::{Falsecolor, MeshModel, MAX_PROPERTIES};
use chrono_rs::field::fe_model::FieldModel;
use chrono_rs::field::generic_model::{ElementMatrices, GenericModel};
use chrono_rs::field::glyph_model::{GlyphData, GlyphMode, GlyphModel, GlyphValues, MAX_GLYPHS};
use chrono_rs::field::heat::{ThermalMaterial, ThermoelasticMaterial};
use chrono_rs::field::model::DeformationModel;
use chrono_rs::field::node_field::FieldKind;
use chrono_rs::field::stress::{Elastic, StressMaterial};
use chrono_rs::field::thermal_model::{ThermalModel, ThermoDeformationModel};
use chrono_rs::field::visual::{
    DataLocation, NodeQuantity, TensorScalar, VectorComponent, VisualExtractor,
};
use chrono_rs::glyphs::Glyphs;
use chrono_rs::math::{Quat, Vec3};

const TOLERANCE: f64 = 3e-14;
const COLOR: f64 = 0.;
const AXES: f64 = 2e-14;

fn rows() -> Vec<Vec<f64>> {
    include_str!("field-glyphs.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn flat(v: &[Vec3]) -> Vec<f64> {
    v.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

const TETRA: [usize; 4] = [0, 1, 2, 3];
const HEXA: [usize; 8] = [4, 5, 6, 7, 8, 9, 10, 11];

// The four models of the generator on the nodes of row 5.
struct Models<'a> {
    nodes: Vec<&'a [f64]>,
    points: Vec<&'a [f64]>,
}

type Generic = GenericModel<ElementMatrices>;

impl<'a> Models<'a> {
    fn new(rows: &'a [Vec<f64>]) -> Self {
        let find = |tag, width| rows.iter().find(|r| r[0] == tag).unwrap()[2..].chunks(width);
        Self {
            nodes: find(5., 10).collect(),
            points: find(6., 4).collect(),
        }
    }

    fn thermal(&self, order: usize) -> ThermalModel {
        let mut m = ThermalModel::new(ThermalMaterial::default());
        for n in &self.nodes {
            m.add_node(vec3(n), n[9]).unwrap();
        }
        m.add_tetrahedron(TETRA).unwrap();
        m.add_hexahedron(HEXA).unwrap();
        m.set_quadrature_order(1, Some(order)).unwrap();
        m
    }

    fn deformation(&self, order: usize) -> DeformationModel {
        let mut m = DeformationModel::new(stress()).unwrap();
        for (k, n) in self.nodes.iter().enumerate() {
            m.add_node(vec3(n)).unwrap();
            m.set_state(k, vec3(&n[3..]), vec3(&n[6..])).unwrap();
        }
        m.add_tetrahedron(TETRA).unwrap();
        m.add_hexahedron(HEXA).unwrap();
        m.set_quadrature_order(1, Some(order)).unwrap();
        m
    }

    fn thermo_deformation(&self, order: usize) -> ThermoDeformationModel {
        let mut material = ThermoelasticMaterial::new(stress(), ThermalMaterial::default());
        material.set_expansion(1e-4).unwrap();
        material.set_rest_temperature(300.).unwrap();
        let mut m = ThermoDeformationModel::new(&material).unwrap();
        for (k, n) in self.nodes.iter().enumerate() {
            m.add_node(vec3(n), n[9]).unwrap();
            m.set_state(k, vec3(&n[3..]), vec3(&n[6..])).unwrap();
        }
        m.add_tetrahedron(TETRA).unwrap();
        m.add_hexahedron(HEXA).unwrap();
        m.set_quadrature_order(1, Some(order)).unwrap();
        m
    }

    fn generic(&self) -> Generic {
        let kinds = [FieldKind::Temperature, FieldKind::Displacement3D];
        let mut m = GenericModel::new(&kinds, &kinds, false, ElementMatrices(vec![])).unwrap();
        for (k, n) in self.nodes.iter().enumerate() {
            m.add_node(vec3(n)).unwrap();
            let t = m.node_data_mut(0, k).unwrap();
            t.set_state_dt(&n[9..]).unwrap();
            let d = m.node_data_mut(1, k).unwrap();
            d.set_state(&n[3..6]).unwrap();
            d.set_state_dt(&n[6..9]).unwrap();
        }
        m.add_element(&TETRA).unwrap();
        m.add_element(&HEXA).unwrap();
        m.setup_initial();
        for (i, p) in self.points.iter().enumerate() {
            let (e, k) = if i == 0 { (0, 0) } else { (1, i - 1) };
            let states = m.point_states_mut(e, k).unwrap();
            states[0].set_state_dt(&p[..1]).unwrap();
            states[1].set_state(&p[1..]).unwrap();
        }
        m
    }
}

fn stress() -> StressMaterial {
    StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).unwrap())
}

fn extractor(code: usize, wrapper: usize) -> VisualExtractor {
    let x = match code {
        0..5 => VisualExtractor::Node(NodeQuantity::ALL[code]),
        5..10 => VisualExtractor::PointState(NodeQuantity::ALL[code - 5]),
        10 => VisualExtractor::HeatFlux,
        _ => VisualExtractor::Point(PointTensor::ALL[code - 11]),
    };
    match wrapper {
        0 => x,
        1..5 => VisualExtractor::vector_to_scalar(x, VectorComponent::ALL[wrapper - 1]).unwrap(),
        _ => VisualExtractor::tensor_to_scalar(x, TensorScalar::ALL[wrapper - 5]).unwrap(),
    }
}

// The answer of a visual model in the form of the rows.
struct Answer {
    mode: f64,
    names: usize,
    points: Vec<Vec3>,
    colors: Vec<Color>,
    values: Vec<GlyphValues>,
}

fn run(m: &impl FieldModel, spec: &[f64], quirks: bool) -> Answer {
    let colormap = (spec[5] >= 0.).then(|| Colormap::ALL[spec[5] as usize]);
    let color = Color::new(spec[6] as f32, spec[7] as f32, spec[8] as f32);
    let falsecolor = Falsecolor { color, colormap };
    let pos = VisualExtractor::Node(NodeQuantity::Pos);
    let props = spec[9..].chunks(4);
    let props = props.map(|p| (extractor(p[0] as usize, p[1] as usize), p[2], p[3]));
    if spec[1] == 1. {
        let mut g = GlyphModel::new();
        g.set_colormap(falsecolor);
        if spec[2] == 1. {
            g.add_position_extractor(pos).unwrap();
        }
        for (x, min, max) in props {
            g.add_property(x, min, max, "p").unwrap();
        }
        let d = g.update(m, quirks).unwrap();
        return Answer {
            mode: match d.mode {
                GlyphMode::Point => 0.,
                GlyphMode::Vector => 1.,
                GlyphMode::Tensor => 3.,
            },
            names: g.property_names(quirks).len(),
            points: d.points,
            colors: d.colors,
            values: d.properties,
        };
    }
    let mut g = MeshModel::new();
    g.set_colormap(falsecolor);
    if spec[2] == 1. {
        g.add_position_extractor(pos).unwrap();
    }
    g.set_shrink_elements(spec[3] != 0., spec[3]).unwrap();
    let mut order = Vec::new();
    for (x, min, max) in props {
        order.push(x.is_vector());
        if x.is_vector() {
            g.add_vector_property(x, min, max, "p").unwrap();
        } else {
            g.add_scalar_property(x, min, max, "p").unwrap();
        }
    }
    let d = g.update(m, quirks).unwrap();
    let (mut s, mut v) = (d.scalars.into_iter(), d.vectors.into_iter());
    let mut next = |vector| match vector {
        true => GlyphValues::Vectors(v.next().unwrap()),
        false => GlyphValues::Scalars(s.next().unwrap()),
    };
    Answer {
        mode: -1.,
        names: 0,
        points: d.mesh.vertices,
        colors: d.colors,
        values: order.into_iter().map(&mut next).collect(),
    }
}

fn answer(models: &Models, spec: &[f64], quirks: bool) -> Answer {
    let order = spec[4] as usize;
    match spec[0] {
        1. => run(&models.thermal(order), spec, quirks),
        2. => run(&models.deformation(order), spec, quirks),
        3. => run(&models.thermo_deformation(order), spec, quirks),
        _ => run(&models.generic(), spec, quirks),
    }
}

fn close(got: &[f64], want: &[f64], tolerance: f64, what: &str) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}");
    let scale = want.iter().fold(1f64, |m, v| m.max(v.abs()));
    let mut worst = 0f64;
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        let e = (g - w).abs() / scale;
        assert!(e <= tolerance, "{what} {k}: {g} against {w}");
        worst = worst.max(e);
    }
    worst
}

fn axes(q: Quat) -> [Vec3; 3] {
    [Vec3::X, Vec3::Y, Vec3::Z].map(|a| q.rotate(a))
}

#[test]
fn glyphs_and_meshes_match_the_classes() {
    let rows = rows();
    let models = Models::new(&rows);
    let (mut worst, mut worst_color, mut worst_axis) = (0f64, 0f64, 0f64);
    let mut compared = 3;
    for c in 1..=13 {
        let of = |tag: f64| rows.iter().filter(move |r| r[0] == tag && r[1] == c as f64);
        let one = |tag| &of(tag).next().unwrap()[2..];
        let a = answer(&models, one(0.), true);
        let n = a.points.len();
        assert_eq!(&[a.mode, n as f64, a.names as f64], one(1.), "case {c}");
        let what = format!("case {c}");
        worst = worst.max(close(&flat(&a.points), one(2.), TOLERANCE, &what));
        let colors = a.colors.iter().flat_map(|c| [c.r, c.g, c.b].map(f64::from));
        let colors: Vec<f64> = colors.collect();
        worst_color = worst_color.max(close(&colors, one(3.), COLOR, &what));
        compared += 4;
        assert_eq!(of(4.).count(), a.values.len(), "{what}");
        for (k, (got, want)) in a.values.iter().zip(of(4.)).enumerate() {
            let (want, what) = (&want[2..], format!("case {c} property {k}"));
            compared += 1;
            let got = match got {
                GlyphValues::Scalars(s) => s.clone(),
                GlyphValues::Vectors(v) => flat(v),
                GlyphValues::Tensors(t) => {
                    let mut eigenvalues = Vec::new();
                    assert_eq!(want.len(), 7 * t.len(), "{what}");
                    for ((v, q), w) in t.iter().zip(want.chunks(7)) {
                        eigenvalues.push(*v);
                        let r = Quat::new(w[3], w[4], w[5], w[6]);
                        if r.norm() == 0. {
                            assert_eq!(q.norm(), 0., "{what}");
                            continue;
                        }
                        assert!((q.norm() - 1.).abs() < 1e-14, "{what}");
                        for (a, b) in axes(*q).into_iter().zip(axes(r)) {
                            let e = (a - b).norm().min((a + b).norm());
                            assert!(e <= AXES, "{what}: axis {a:?} against {b:?}");
                            worst_axis = worst_axis.max(e);
                        }
                    }
                    let want: Vec<f64> = want.chunks(7).flat_map(|w| &w[..3]).copied().collect();
                    worst = worst.max(close(&flat(&eigenvalues), &want, TOLERANCE, &what));
                    continue;
                }
            };
            worst = worst.max(close(&got, want, TOLERANCE, &what));
        }
    }
    assert_eq!(compared, rows.len());
    println!("field_glyphs: {compared} rows, values {worst:.1e}, colors {worst_color:.1e}, axes {worst_axis:.1e}");
}

fn glyphs(m: &impl FieldModel, props: &[VisualExtractor], quirks: bool) -> GlyphData {
    let mut g = GlyphModel::new();
    g.set_colormap(Falsecolor {
        color: Color::BLACK,
        colormap: Some(Colormap::Plasma),
    });
    for x in props {
        g.add_property(x.clone(), 0., 10., "p").unwrap();
    }
    g.update(m, quirks).unwrap()
}

fn scalars(v: &GlyphValues) -> &[f64] {
    match v {
        GlyphValues::Scalars(s) => s,
        _ => panic!("not scalars"),
    }
}

#[test]
fn defaults_follow_the_documentation() {
    let rows = rows();
    let models = Models::new(&rows);
    let m = models.deformation(2);
    let pos = VisualExtractor::Node(NodeQuantity::Pos);
    let speed = VisualExtractor::Node(NodeQuantity::PosDt);
    // A new model of both classes is white.
    let white = Falsecolor::default().color;
    let row = rows.iter().find(|r| r[0] == 7.).unwrap();
    let rgb = [white.r, white.g, white.b].map(f64::from);
    assert_eq!([rgb, rgb].concat(), row[2..]);
    // A wrapper of node data draws the nodes, one of point data the points.
    let d = glyphs(&m, &[pos.length().unwrap()], false);
    assert_eq!((d.points.len(), d.mode), (13, GlyphMode::Point));
    for (k, (s, p)) in scalars(&d.properties[0])
        .iter()
        .zip(m.positions())
        .enumerate()
    {
        assert_eq!(*s, p.norm(), "node {k}");
        assert_eq!(d.colors[k], Colormap::Plasma.sample_range(*s, 0., 10.));
    }
    assert_eq!(glyphs(&m, &[pos.length().unwrap()], true).points.len(), 0);
    let cauchy = VisualExtractor::Point(PointTensor::StressCauchy);
    let mises = cauchy.von_mises().unwrap();
    let d = glyphs(&m, std::slice::from_ref(&mises), false);
    assert_eq!((d.points.len(), d.mode), (9, GlyphMode::Point));
    let q = glyphs(&m, std::slice::from_ref(&mises), true);
    assert_eq!(scalars(&d.properties[0]), &scalars(&q.properties[0])[13..]);
    // A scalar at the points without a wrapper is read there.
    let g = models.generic();
    let t = VisualExtractor::PointState(NodeQuantity::Temperature);
    let d = glyphs(&g, std::slice::from_ref(&t), false);
    let want: Vec<f64> = models.points.iter().map(|p| p[0]).collect();
    assert_eq!(scalars(&d.properties[0]), want);
    let d = glyphs(&g, std::slice::from_ref(&t), true);
    assert_eq!(scalars(&d.properties[0]), [0.; 9]);
    // The points of a generic model follow the quadrature order of its element.
    let mut fine = models.generic();
    fine.set_quadrature_order(1, Some(3)).unwrap();
    let stress = std::slice::from_ref(&mises);
    let points = glyphs(&models.deformation(3), stress, false).points;
    let d = glyphs(&fine, std::slice::from_ref(&t), false);
    assert_eq!((d.points.len(), d.points), (28, points));
    // A scalar of the nodes is not read at the points.
    let both = [VisualExtractor::Node(NodeQuantity::Temperature), t];
    let d = glyphs(&g, &both, false);
    assert_eq!(scalars(&d.properties[0])[13..], [0.; 9]);
    assert_eq!(scalars(&glyphs(&g, &both, true).properties[0])[13..], want);
    // Of two fields of one kind the later one gives the value at a node.
    let two = [FieldKind::Temperature; 2];
    let mut pair = GenericModel::new(&two, &[], false, ElementMatrices(vec![])).unwrap();
    let node = pair.add_node(Vec3::ZERO).unwrap();
    for (f, t) in [(0, 280.), (1, 310.)] {
        let d = pair.node_data_mut(f, node).unwrap();
        d.set_state_dt(&[t]).unwrap();
    }
    let d = glyphs(&pair, &both[..1], false);
    assert_eq!(scalars(&d.properties[0]), [310.]);
    // A tensor colors by the length of its eigenvalues.
    let strain = VisualExtractor::Point(PointTensor::GreenLagrangeStrain);
    let d = glyphs(&m, &[speed.clone(), strain.clone()], false);
    let GlyphValues::Tensors(t) = &d.properties[1] else {
        panic!("not tensors");
    };
    for (c, (v, _)) in d.colors.iter().zip(t) {
        assert_eq!(*c, Colormap::Plasma.sample_range(v.norm(), 0., 10.));
    }
    let q = glyphs(&m, std::slice::from_ref(&strain), true);
    assert!(q.colors.iter().all(|&c| c == Color::BLACK));
    // The batch of the renderer: the nodes have no axes.
    match d.glyphs() {
        Glyphs::Tensors(t) => assert_eq!(t.len(), 9),
        other => panic!("{other:?}"),
    }
    assert!(d.glyphs().irrlicht(0.01, 0.1, false).is_some());
    match glyphs(&m, std::slice::from_ref(&speed), false).glyphs() {
        Glyphs::Vectors(v) => assert_eq!((v.len(), v[3].1), (13, m.velocities()[3])),
        other => panic!("{other:?}"),
    }
    // The stress of the thermo-deformation model.
    let thermo = models.thermo_deformation(2);
    let has = |quirks| match &glyphs(&thermo, std::slice::from_ref(&cauchy), quirks).properties[0] {
        GlyphValues::Tensors(t) => t.iter().all(|(v, _)| v.norm() > 0.),
        _ => panic!("not tensors"),
    };
    assert!(has(false) && !has(true));
    // The names, with the spare "V" of the class.
    let mut g = GlyphModel::new();
    for (x, name) in [(&strain, "e"), (&speed, "v"), (&speed, "w"), (&mises, "s")] {
        g.add_property(x.clone(), 0., 1., name).unwrap();
    }
    assert_eq!(g.property_names(false), ["color", "e", "e", "v", "w", "s"]);
    let compiled = ["color", "e", "e", "v", "V", "w", "s"];
    assert_eq!(g.property_names(true), compiled);
}

#[test]
fn mesh_vectors_are_extrapolated() {
    // A temperature linear over the tetrahedron: its flux is constant and
    // reaches every corner; the class leaves it zero.
    let rows = rows();
    let m = Models::new(&rows).thermal(2);
    let flux = m.heat_flux_points(0).unwrap().unwrap()[0];
    let mut mesh = MeshModel::new();
    mesh.add_vector_property(VisualExtractor::HeatFlux, 0., 1., "q")
        .unwrap();
    let d = mesh.update(&m, false).unwrap();
    for q in &d.vectors[0][..4] {
        assert!((*q - flux).norm() <= 1e-13 * flux.norm(), "{q:?}");
    }
    let d = mesh.update(&m, true).unwrap();
    assert!(d.vectors[0].iter().all(|&q| q == Vec3::ZERO));
}

#[test]
fn rejections_leave_the_models_unchanged() {
    let mut g = GlyphModel::new();
    let mut m = MeshModel::new();
    let quaternion = VisualExtractor::Quaternion(DataLocation::MaterialPoint);
    let t = VisualExtractor::Node(NodeQuantity::Temperature);
    assert!(g.add_property(quaternion.clone(), 0., 1., "q").is_none());
    assert!(g.add_property(t.clone(), f64::NAN, 1., "t").is_none());
    assert!(g.add_position_extractor(t.clone()).is_none());
    assert!(g
        .add_position_extractor(VisualExtractor::HeatFlux)
        .is_none());
    assert!(m.add_scalar_property(quaternion, 0., 1., "q").is_none());
    assert!(m
        .add_scalar_property(t.clone(), 0., f64::INFINITY, "t")
        .is_none());
    assert_eq!((&g, &m), (&GlyphModel::new(), &MeshModel::new()));
    for _ in 0..MAX_PROPERTIES {
        g.add_property(t.clone(), 0., 1., "t").unwrap();
        m.add_scalar_property(t.clone(), 0., 1., "t").unwrap();
    }
    let before = (g.clone(), m.clone());
    assert!(g.add_property(t.clone(), 0., 1., "t").is_none());
    assert!(m.add_scalar_property(t, 0., 1., "t").is_none());
    let v = VisualExtractor::HeatFlux;
    assert!(m.add_vector_property(v.clone(), 0., 1., "v").is_none());
    assert_eq!((g, m), before);
    // One hexahedron of order 10 has 1,000 points: 32 fit, 33 do not.
    let mut model = ThermalModel::new(ThermalMaterial::default());
    for k in 0..34 {
        for (y, z) in [(0., 0.), (1., 0.), (1., 1.), (0., 1.)] {
            model.add_node(Vec3::new(f64::from(k), y, z), 300.).unwrap();
        }
    }
    let mut g = GlyphModel::new();
    g.add_property(v, 0., 1., "v").unwrap();
    for k in 0..33 {
        let id = model
            .add_hexahedron(std::array::from_fn(|i| 4 * k + i))
            .unwrap();
        model.set_quadrature_order(id, Some(10)).unwrap();
        let n = g.update(&model, false).map(|d| d.points.len());
        assert_eq!(n, (k < 32).then_some(1000 * (k + 1)));
    }
    assert_eq!(MAX_GLYPHS, 32768);
}

// 64 hexahedra of order 8 have 32,768 material points; one more is refused.
#[test]
fn glyph_limit_holds_at_its_last_value() {
    let rows = rows();
    let mut m = Models::new(&rows).thermal(8);
    for _ in 1..64 {
        let id = m.add_hexahedron(HEXA).unwrap();
        m.set_quadrature_order(id, Some(8)).unwrap();
    }
    let mut g = GlyphModel::new();
    g.add_property(VisualExtractor::HeatFlux, 0., 1., "q")
        .unwrap();
    // The tetrahedron of the model is the point above the limit.
    assert_eq!(g.update(&m, false), None);
    assert!(m.remove_element(0));
    assert_eq!(g.update(&m, false).unwrap().points.len(), MAX_GLYPHS);
}
