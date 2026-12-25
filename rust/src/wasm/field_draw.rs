//! WebAssembly access to `crate::field::drawer` and
//! `crate::field::glyph_model`: the mesh of ChVisualModelMesh and the
//! glyphs of ChVisualModelGlyphs of a field model, in one call.
use super::field_nodes::{input, publish, take_index, take_vec3};
use crate::color::{Color, Colormap};
use crate::field::deformation::{PointTensor, MAX_HEXAHEDRON_ORDER};
use crate::field::drawer::{Falsecolor, MeshModel, MAX_PROPERTIES};
use crate::field::fe_model::FieldModel;
use crate::field::generic_model::{ElementMatrices, GenericModel};
use crate::field::glyph_model::{GlyphMode, GlyphModel, GlyphValues};
use crate::field::heat::{ThermalMaterial, ThermoelasticMaterial};
use crate::field::model::{DeformationModel, MAX_ELEMENTS, MAX_NODES};
use crate::field::node_field::FieldKind;
use crate::field::stress::{Elastic, StressMaterial};
use crate::field::thermal_model::{ThermalModel, ThermoDeformationModel};
use crate::field::visual::{NodeQuantity, TensorScalar, VectorComponent, VisualExtractor};
use crate::math::Vec3;

/// Most values of the input: 8 MiB.
const MAX_INPUT: usize = 1 << 20;

/// The mesh or the glyphs of a field model. `model` is 1 ChFEModelThermal,
/// 2 ChFEModelDeformation, 3 ChFEModelThermoDeformation or 4 a
/// ChFEModelGeneric on a temperature and a displacement field whose
/// material keeps a temperature and a position at each point; the materials
/// of 1 to 3 are the default ones. Input: the node count N (at most
/// [MAX_NODES]) and per node its reference, position and speed (m, m/s) and
/// temperature (K); the element count (at most [MAX_ELEMENTS]) and each
/// element as its node count (4 or 8) and node indices; the quadrature
/// order of the hexahedra (0 for the default); the
/// expansion coefficient and rest temperature of model 3; for model 4 per
/// element and point its temperature and position; 1 for
/// AddPositionExtractor(ExtractPos()); the shrink factor of
/// SetShrinkElements (0 for none); the index of the colormap (−1 for none);
/// the color; the property count (at most [MAX_PROPERTIES]) and per
/// property its extractor (0 to 4 [NodeQuantity::ALL] of the nodes, 5 to 9
/// the same at the material points, 10 ExtractHeatFlux, 11 to 17
/// [PointTensor::ALL]), its wrapper (0 none, 1 to 4 X, Y, Z and Length of a
/// vector, 5 to 11 VonMises, Principal1 to 3 and I1 to I3 of a tensor), min
/// and max.
///
/// Output for the mesh: the vertex, triangle and normal counts; the vertex
/// index triples; the normal index triples; the vertices; the normals. For
/// glyphs: the draw mode (0 GLYPH_POINT, 1 GLYPH_VECTOR, 3 GLYPH_TENSOR),
/// the glyph count and the count of names with per name the index of its
/// property, −1 for "color" or −2 for "V"; the positions. Then for both the
/// colors, and per property its components per vertex or glyph (1, 3, or 7
/// for a tensor) and its values, the eigenvalues before the quaternion of a
/// tensor. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_drawer_query(model: u32, glyphs: bool, compiled_quirks: bool) -> usize {
    let Some(values) = input(MAX_INPUT) else {
        return 0;
    };
    if !values.iter().all(|v| v.is_finite()) {
        return 0;
    }
    answer(model, glyphs, compiled_quirks, &values).map_or(0, publish)
}

type Input<'a> = std::slice::Iter<'a, f64>;

struct Node {
    reference: Vec3,
    pos: Vec3,
    vel: Vec3,
    temperature: f64,
}

fn answer(model: u32, glyphs: bool, quirks: bool, values: &[f64]) -> Option<Vec<f64>> {
    let mut it = values.iter();
    let n = take_index(&mut it, MAX_NODES)?;
    let mut nodes = Vec::new();
    for _ in 0..n {
        nodes.push(Node {
            reference: take_vec3(&mut it)?,
            pos: take_vec3(&mut it)?,
            vel: take_vec3(&mut it)?,
            temperature: *it.next()?,
        });
    }
    let e = take_index(&mut it, MAX_ELEMENTS)?;
    let mut elements = Vec::new();
    for _ in 0..e {
        let count = take_index(&mut it, 8)?;
        let ids = (0..count).map(|_| take_index(&mut it, n.checked_sub(1)?));
        elements.push(ids.collect::<Option<Vec<usize>>>()?);
    }
    let order = match take_index(&mut it, MAX_HEXAHEDRON_ORDER)? {
        0 => None,
        order => Some(order),
    };
    let (expansion, rest) = (*it.next()?, *it.next()?);
    let stress = StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).ok()?);
    // The four models add their elements under the same names.
    macro_rules! add_elements {
        ($m:ident) => {
            for ids in &elements {
                if let Ok(four) = <[usize; 4]>::try_from(ids.as_slice()) {
                    $m.add_tetrahedron(four).ok()?;
                } else {
                    let eight = <[usize; 8]>::try_from(ids.as_slice()).ok()?;
                    let id = $m.add_hexahedron(eight).ok()?;
                    $m.set_quadrature_order(id, order).ok()?;
                }
            }
        };
    }
    match model {
        1 => {
            let mut m = ThermalModel::new(ThermalMaterial::default());
            for n in &nodes {
                m.add_node(n.reference, n.temperature).ok()?;
            }
            add_elements!(m);
            draw(&m, glyphs, quirks, it)
        }
        2 => {
            let mut m = DeformationModel::new(stress).ok()?;
            for (k, n) in nodes.iter().enumerate() {
                m.add_node(n.reference).ok()?;
                m.set_state(k, n.pos, n.vel).ok()?;
            }
            add_elements!(m);
            draw(&m, glyphs, quirks, it)
        }
        3 => {
            let mut material = ThermoelasticMaterial::new(stress, ThermalMaterial::default());
            material.set_expansion(expansion).ok()?;
            material.set_rest_temperature(rest).ok()?;
            let mut m = ThermoDeformationModel::new(&material).ok()?;
            for (k, n) in nodes.iter().enumerate() {
                m.add_node(n.reference, n.temperature).ok()?;
                m.set_state(k, n.pos, n.vel).ok()?;
            }
            add_elements!(m);
            draw(&m, glyphs, quirks, it)
        }
        4 => {
            let kinds = [FieldKind::Temperature, FieldKind::Displacement3D];
            let law = ElementMatrices(Vec::new());
            let mut m = GenericModel::new(&kinds, &kinds, false, law).ok()?;
            for (k, n) in nodes.iter().enumerate() {
                m.add_node(n.reference).ok()?;
                let t = m.node_data_mut(0, k)?;
                t.set_state_dt(&[n.temperature]).ok()?;
                let d = m.node_data_mut(1, k)?;
                d.set_state(&[n.pos.x, n.pos.y, n.pos.z]).ok()?;
                d.set_state_dt(&[n.vel.x, n.vel.y, n.vel.z]).ok()?;
            }
            for ids in &elements {
                let id = m.add_element(ids).ok()?;
                if ids.len() == 8 {
                    m.set_quadrature_order(id, order).ok()?;
                }
            }
            m.setup_initial();
            for id in 0..e {
                for k in 0..m.data_per_element(id)?.matpoints_data.len() {
                    let (temperature, p) = (*it.next()?, take_vec3(&mut it)?);
                    let [t, d] = m.point_states_mut(id, k)?.as_mut_array()?;
                    t.set_state_dt(&[temperature]).ok()?;
                    d.set_state(&[p.x, p.y, p.z]).ok()?;
                }
            }
            draw(&m, glyphs, quirks, it)
        }
        _ => None,
    }
}

fn extractor(it: &mut Input) -> Option<VisualExtractor> {
    let (code, wrapper) = (take_index(it, 17)?, take_index(it, 11)?);
    let x = match code {
        0..5 => VisualExtractor::Node(NodeQuantity::ALL[code]),
        5..10 => VisualExtractor::PointState(NodeQuantity::ALL[code - 5]),
        10 => VisualExtractor::HeatFlux,
        _ => VisualExtractor::Point(PointTensor::ALL[code - 11]),
    };
    match wrapper {
        0 => Some(x),
        1..5 => VisualExtractor::vector_to_scalar(x, VectorComponent::ALL[wrapper - 1]),
        _ => VisualExtractor::tensor_to_scalar(x, TensorScalar::ALL[wrapper - 5]),
    }
}

fn flat(v: &[Vec3]) -> impl Iterator<Item = f64> + '_ {
    v.iter().flat_map(|p| [p.x, p.y, p.z])
}

fn draw(model: &impl FieldModel, glyphs: bool, quirks: bool, mut it: Input) -> Option<Vec<f64>> {
    let position = take_index(&mut it, 1)? == 1;
    let shrink = *it.next()?;
    let colormap = match *it.next()? {
        -1. => None,
        i => {
            let i = take_index(&mut [i].iter(), Colormap::ALL.len() - 1)?;
            Some(Colormap::ALL[i])
        }
    };
    let c = take_vec3(&mut it)?;
    let color = Color::new(c.x as f32, c.y as f32, c.z as f32);
    let falsecolor = Falsecolor { color, colormap };
    let count = take_index(&mut it, MAX_PROPERTIES)?;
    let mut properties = Vec::new();
    for _ in 0..count {
        properties.push((extractor(&mut it)?, *it.next()?, *it.next()?));
    }
    if it.next().is_some() {
        return None;
    }
    let pos = position.then_some(VisualExtractor::Node(NodeQuantity::Pos));
    let mut out = Vec::new();
    let colors: Vec<Color>;
    let values: Vec<GlyphValues>;
    if glyphs {
        let mut g = GlyphModel::new();
        g.set_colormap(falsecolor);
        if let Some(pos) = pos {
            g.add_position_extractor(pos)?;
        }
        for (i, (x, min, max)) in properties.into_iter().enumerate() {
            g.add_property(x, min, max, &i.to_string())?;
        }
        let d = g.update(model, quirks)?;
        let mode = match d.mode {
            GlyphMode::Point => 0.,
            GlyphMode::Vector => 1.,
            GlyphMode::Tensor => 3.,
        };
        let names = g.property_names(quirks);
        out.extend([mode, d.points.len() as f64, names.len() as f64]);
        out.extend(names.into_iter().map(|name| match name {
            "color" => -1.,
            index => index.parse().unwrap_or(-2.),
        }));
        out.extend(flat(&d.points));
        (colors, values) = (d.colors, d.properties);
    } else {
        let mut m = MeshModel::new();
        m.set_colormap(falsecolor);
        if let Some(pos) = pos {
            m.add_position_extractor(pos)?;
        }
        m.set_shrink_elements(shrink != 0., shrink)?;
        let mut vector = Vec::new();
        for (x, min, max) in properties {
            vector.push(x.is_vector());
            if x.is_vector() {
                m.add_vector_property(x, min, max, "Vect")?;
            } else {
                m.add_scalar_property(x, min, max, "Scalar")?;
            }
        }
        let d = m.update(model, quirks)?;
        let mesh = &d.mesh;
        let sizes = [&mesh.vertices, &mesh.normals].map(|v| v.len() as f64);
        out.extend([sizes[0], mesh.vertex_indices.len() as f64, sizes[1]]);
        let indices = [&mesh.vertex_indices, &mesh.normal_indices];
        out.extend(indices.into_iter().flatten().flatten().map(|&i| i as f64));
        out.extend(flat(&mesh.vertices).chain(flat(&mesh.normals)));
        colors = d.colors;
        // Back in the order they were added.
        let (mut scalars, mut vectors) = (d.scalars.into_iter(), d.vectors.into_iter());
        let next = |vector| {
            Some(if vector {
                GlyphValues::Vectors(vectors.next()?)
            } else {
                GlyphValues::Scalars(scalars.next()?)
            })
        };
        values = vector.into_iter().map(next).collect::<Option<_>>()?;
    }
    out.extend(colors.iter().flat_map(|c| [c.r, c.g, c.b].map(f64::from)));
    for v in &values {
        match v {
            GlyphValues::Scalars(s) => {
                out.push(1.);
                out.extend(s);
            }
            GlyphValues::Vectors(v) => {
                out.push(3.);
                out.extend(flat(v));
            }
            GlyphValues::Tensors(t) => {
                out.push(7.);
                out.extend(
                    t.iter()
                        .flat_map(|(v, q)| [v.x, v.y, v.z, q.w, q.x, q.y, q.z]),
                );
            }
        }
    }
    Some(out)
}
