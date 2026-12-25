//! The triangle mesh of ChDrawer.h of src/chrono/fea/multiphysics:
//! ChDrawer with AutoComputeNormals, ChDrawerTetrahedron_4,
//! ChDrawerHexahedron_8, ChElementDrawerDispatcher and the mesh that
//! ChVisualModelMesh::Update builds from a field model.
//!
//! The class writes into a ChTriangleMeshConnected; [DrawMesh] holds the
//! same four buffers (vertices, vertex index triples, normals, normal index
//! triples) and [MeshData] adds the colors and the properties per vertex.
//! Positions in m. The glyphs of the same header are in
//! [super::glyph_model].
//!
//! The class iterates the elements of the model in the order of an
//! unordered map; [MeshModel::update] takes them in the id order of
//! [FieldModel::elements].
use super::deformation::FieldElement;
use super::fe_model::FieldModel;
use super::visual::{AuxiliaryData, VisualExtractor, VisualSource, VisualValue};
use crate::color::{Color, Colormap};
use crate::math::Vec3;

/// Most properties of one mesh or glyph model.
pub const MAX_PROPERTIES: usize = 8;

/// The four buffers of ChTriangleMeshConnected that the drawers write:
/// GetCoordsVertices, GetIndicesVertices, GetCoordsNormals and
/// GetIndicesNormals.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DrawMesh {
    pub vertices: Vec<Vec3>,
    pub vertex_indices: Vec<[usize; 3]>,
    pub normals: Vec<Vec3>,
    pub normal_indices: Vec<[usize; 3]>,
}

impl DrawMesh {
    /// A mesh of the given buffer sizes, all zero, as the resize of
    /// ChVisualModelMesh::Update.
    pub fn with_sizes(vertices: usize, triangles: usize, normals: usize) -> Self {
        Self {
            vertices: vec![Vec3::ZERO; vertices],
            vertex_indices: vec![[0; 3]; triangles],
            normals: vec![Vec3::ZERO; normals],
            normal_indices: vec![[0; 3]; triangles],
        }
    }
}

/// ChDrawer::AutoComputeNormals: each normal from `norm_offset` on is the
/// normalized sum of the unit normals of the triangles from `tri_offset` on
/// that use it. A triangle without area adds the x axis, as
/// ChVector3::GetNormalized of a zero vector. None, with the mesh
/// unchanged, when an index falls outside the buffers.
pub fn auto_compute_normals(
    mesh: &mut DrawMesh,
    tri_offset: usize,
    norm_offset: usize,
    num_triangles: usize,
    num_normals: usize,
) -> Option<()> {
    let tris = tri_offset..tri_offset.checked_add(num_triangles)?;
    let norms = norm_offset..norm_offset.checked_add(num_normals)?;
    let (v, n) = (
        mesh.vertex_indices.get(tris.clone())?,
        mesh.normal_indices.get(tris)?,
    );
    let in_range = |t: &[usize; 3], len: usize| t.iter().all(|&i| i < len);
    if mesh.normals.get(norms.clone()).is_none()
        || !v.iter().all(|t| in_range(t, mesh.vertices.len()))
        || !n.iter().all(|t| in_range(t, mesh.normals.len()))
    {
        return None;
    }
    for k in norms.clone() {
        mesh.normals[k] = Vec3::ZERO;
    }
    for t in tri_offset..tri_offset + num_triangles {
        let ([a, b, c], ni) = (mesh.vertex_indices[t], mesh.normal_indices[t]);
        let p = &mesh.vertices;
        let normal = (p[b] - p[a]).cross(p[c] - p[a]).normalized();
        for i in ni {
            mesh.normals[i] += normal;
        }
    }
    for k in norms {
        mesh.normals[k] = mesh.normals[k].normalized();
    }
    Some(())
}

/// The drawers of the class: ChDrawerTetrahedron_4 and
/// ChDrawerHexahedron_8.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ElementDrawer {
    /// ChDrawerTetrahedron_4: 4 vertices, 4 triangles, 4 normals (one per
    /// face).
    Tetrahedron4,
    /// ChDrawerHexahedron_8: 8 vertices, 12 triangles (2 per face), 24
    /// normals (4 per face, so the edges stay sharp).
    Hexahedron8,
}

const TETRAHEDRON_TRIANGLES: [[usize; 3]; 4] = [[0, 1, 2], [1, 3, 2], [2, 3, 0], [3, 1, 0]];
const TETRAHEDRON_NORMALS: [[usize; 3]; 4] = [[0, 0, 0], [1, 1, 1], [2, 2, 2], [3, 3, 3]];
const HEXAHEDRON_TRIANGLES: [[usize; 3]; 12] = [
    [0, 2, 1],
    [0, 3, 2],
    [4, 5, 6],
    [4, 6, 7],
    [0, 7, 3],
    [0, 4, 7],
    [0, 5, 4],
    [0, 1, 5],
    [3, 7, 6],
    [3, 6, 2],
    [2, 5, 1],
    [2, 6, 5],
];
const HEXAHEDRON_NORMALS: [[usize; 3]; 12] = [
    [0, 2, 1],
    [0, 3, 2],
    [4, 5, 6],
    [4, 6, 7],
    [8, 9, 10],
    [8, 11, 9],
    [12, 13, 14],
    [12, 15, 13],
    [16, 18, 17],
    [16, 17, 19],
    [20, 21, 23],
    [20, 22, 21],
];

impl ElementDrawer {
    /// The drawer of the type of an element, as the type lookup of
    /// ChElementDrawerDispatcher.
    pub fn of(element: &FieldElement) -> Self {
        match element {
            FieldElement::Tetrahedron4(_) => Self::Tetrahedron4,
            FieldElement::Hexahedron8(_) => Self::Hexahedron8,
        }
    }

    /// IncrementBufferSizes: the vertices, triangles and normals that the
    /// drawer adds.
    pub fn buffer_sizes(self) -> (usize, usize, usize) {
        match self {
            Self::Tetrahedron4 => (4, 4, 4),
            Self::Hexahedron8 => (8, 12, 24),
        }
    }

    fn tables(self) -> (&'static [[usize; 3]], &'static [[usize; 3]]) {
        match self {
            Self::Tetrahedron4 => (&TETRAHEDRON_TRIANGLES, &TETRAHEDRON_NORMALS),
            Self::Hexahedron8 => (&HEXAHEDRON_TRIANGLES, &HEXAHEDRON_NORMALS),
        }
    }

    /// UpdateBuffers: the vertex and normal index triples of the element's
    /// triangles from the offsets on, the normals by
    /// [auto_compute_normals], then the offsets moved past the element.
    /// The vertices of the element are those the caller set from
    /// `vert_offset` on. None, with the mesh and offsets unchanged, when the
    /// buffers are too small.
    pub fn update_buffers(
        self,
        mesh: &mut DrawMesh,
        vert_offset: &mut usize,
        tri_offset: &mut usize,
        norm_offset: &mut usize,
    ) -> Option<()> {
        let (nv, nt, nn) = self.buffer_sizes();
        let (tv, tn) = self.tables();
        if vert_offset.checked_add(nv)? > mesh.vertices.len()
            || tri_offset.checked_add(nt)?
                > mesh.vertex_indices.len().min(mesh.normal_indices.len())
            || norm_offset.checked_add(nn)? > mesh.normals.len()
        {
            return None;
        }
        for (k, (v, n)) in tv.iter().zip(tn).enumerate() {
            mesh.vertex_indices[*tri_offset + k] = v.map(|i| i + *vert_offset);
            mesh.normal_indices[*tri_offset + k] = n.map(|i| i + *norm_offset);
        }
        auto_compute_normals(mesh, *tri_offset, *norm_offset, nt, nn)?;
        *vert_offset += nv;
        *tri_offset += nt;
        *norm_offset += nn;
        Some(())
    }
}

/// ChElementDrawerDispatcher: the drawer registered for each element type.
/// An element without a registered drawer adds nothing to the mesh.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DrawerDispatcher {
    registered: Vec<ElementDrawer>,
}

impl DrawerDispatcher {
    /// RegisterDrawer: the drawer for its element type (a second register
    /// of a type replaces the first, as the map of the class).
    pub fn register(&mut self, drawer: ElementDrawer) {
        if !self.registered.contains(&drawer) {
            self.registered.push(drawer);
        }
    }

    /// The registered drawer of an element, or None.
    pub fn drawer(&self, element: &FieldElement) -> Option<ElementDrawer> {
        let d = ElementDrawer::of(element);
        self.registered.contains(&d).then_some(d)
    }

    /// IncrementBufferSizes of the drawer of `element`, when registered.
    pub fn increment_buffer_sizes(
        &self,
        element: &FieldElement,
        sizes: &mut (usize, usize, usize),
    ) {
        if let Some((v, t, n)) = self.drawer(element).map(ElementDrawer::buffer_sizes) {
            *sizes = (sizes.0 + v, sizes.1 + t, sizes.2 + n);
        }
    }

    /// UpdateBuffers of the drawer of `element`; Some(()) without a change
    /// when no drawer is registered.
    pub fn update_buffers(
        &self,
        element: &FieldElement,
        mesh: &mut DrawMesh,
        vert_offset: &mut usize,
        tri_offset: &mut usize,
        norm_offset: &mut usize,
    ) -> Option<()> {
        match self.drawer(element) {
            Some(d) => d.update_buffers(mesh, vert_offset, tri_offset, norm_offset),
            None => Some(()),
        }
    }
}

/// A property of ChVisualModelMesh or ChVisualModelGlyphs: its extractor
/// with the min, max and name of its ChProperty.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshProperty {
    pub extractor: VisualExtractor,
    pub min: f64,
    pub max: f64,
    pub name: String,
}

impl MeshProperty {
    pub(super) fn new(extractor: VisualExtractor, min: f64, max: f64, name: &str) -> Option<Self> {
        (min.is_finite() && max.is_finite()).then(|| Self {
            extractor,
            min,
            max,
            name: name.to_owned(),
        })
    }
}

/// The color of a ChVisualModelMesh or ChVisualModelGlyphs: SetColormap of
/// a color, which is the color of the shape (white by default), or of a
/// colormap for the property that was added last.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Falsecolor {
    /// The uniform color, also under a colormap without a property.
    pub color: Color,
    /// The colormap; None for the uniform color.
    pub colormap: Option<Colormap>,
}

impl Falsecolor {
    /// The color of the value of a property: ChColormap::Get over its min
    /// and max. `compiled_quirks` gives the colormaps as compiled
    /// ([Colormap::sample_compiled]).
    pub fn color(&self, property: &MeshProperty, value: f64, compiled_quirks: bool) -> Color {
        let (min, max) = (property.min, property.max);
        match self.colormap {
            None => self.color,
            Some(m) if compiled_quirks => m.sample_range_compiled(value, min, max),
            Some(m) => m.sample_range(value, min, max),
        }
    }
}

/// The value that an extractor finds in the states of point `point` of an
/// element, and the one in its auxiliary data.
pub(super) fn point_values(
    extractor: &VisualExtractor,
    model: &impl FieldModel,
    id: usize,
    point: usize,
    auxiliary: &[AuxiliaryData],
    compiled_quirks: bool,
) -> [Option<VisualValue>; 2] {
    let states = VisualSource::States(model.point_states_at(id, point));
    let auxiliary = auxiliary.get(point).map(VisualSource::Auxiliary);
    [Some(states), auxiliary].map(|source| extractor.extract(source?, compiled_quirks))
}

// The extrapolation of ChVisualModelMesh::Update from the material points
// to the nodes: Σ w N v / Σ w N over the points; None unless every point
// has a value. A scalar takes the first component.
fn extrapolate(
    points: &[(f64, Vec<f64>)],
    values: impl Iterator<Item = Option<[f64; 3]>>,
) -> Option<Vec<[f64; 3]>> {
    let nodes = points.first()?.1.len();
    let (mut num, mut den) = (vec![[0.; 3]; nodes], vec![0.; nodes]);
    for ((w, shape), value) in points.iter().zip(values) {
        let value = value?;
        for ((num, den), n) in num.iter_mut().zip(&mut den).zip(shape) {
            for (sum, v) in num.iter_mut().zip(value) {
                *sum += w * n * v;
            }
            *den += w * n;
        }
    }
    let one = |(num, den): ([f64; 3], f64)| num.map(|v| v / den);
    Some(num.into_iter().zip(den).map(one).collect())
}

/// The output of ChVisualModelMesh::Update: the mesh, the colors per vertex
/// and the properties per vertex, in the order they were added.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshData {
    pub mesh: DrawMesh,
    pub colors: Vec<Color>,
    pub scalars: Vec<Vec<f64>>,
    pub vectors: Vec<Vec<Vec3>>,
}

/// ChVisualModelMesh: the triangle mesh of the elements of a field model.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshModel {
    dispatcher: DrawerDispatcher,
    position: Option<VisualExtractor>,
    scalars: Vec<MeshProperty>,
    vectors: Vec<MeshProperty>,
    // i_scalar_prop_colorized, or else i_vector_prop_colorized: the
    // property that was added last.
    colorize_vector: bool,
    falsecolor: Falsecolor,
    shrink: Option<f64>,
    shrink_factor: f64,
}

impl Default for MeshModel {
    fn default() -> Self {
        Self::new()
    }
}

impl MeshModel {
    /// The constructor: both drawers registered, no extractor, no
    /// shrinking (factor 0.8).
    pub fn new() -> Self {
        let mut dispatcher = DrawerDispatcher::default();
        dispatcher.register(ElementDrawer::Tetrahedron4);
        dispatcher.register(ElementDrawer::Hexahedron8);
        Self {
            dispatcher,
            position: None,
            scalars: Vec::new(),
            vectors: Vec::new(),
            colorize_vector: false,
            falsecolor: Falsecolor::default(),
            shrink: None,
            shrink_factor: 0.8,
        }
    }

    /// GetElementDispatcher.
    pub fn element_dispatcher(&mut self) -> &mut DrawerDispatcher {
        &mut self.dispatcher
    }

    /// AddPositionExtractor: a vector extractor of node data (ExtractPos)
    /// that gives the vertex positions. None, unchanged, for another kind
    /// of extractor.
    pub fn add_position_extractor(&mut self, extractor: VisualExtractor) -> Option<()> {
        (extractor.is_vector() && !extractor.is_data_at_materialpoint())
            .then(|| self.position = Some(extractor))
    }

    /// SetColormap: a uniform color, or a colormap over the min and max of
    /// the property that was added last.
    pub fn set_colormap(&mut self, falsecolor: Falsecolor) {
        self.falsecolor = falsecolor;
    }

    fn is_full(&self) -> bool {
        self.scalars.len() + self.vectors.len() >= MAX_PROPERTIES
    }

    /// AddPropertyExtractor of a scalar extractor of node or material-point
    /// data. None, unchanged, for a vector, a tensor, a quaternion, a
    /// nonfinite bound or above [MAX_PROPERTIES].
    pub fn add_scalar_property(
        &mut self,
        extractor: VisualExtractor,
        min: f64,
        max: f64,
        name: &str,
    ) -> Option<()> {
        if !extractor.is_scalar() || self.is_full() {
            return None;
        }
        self.scalars
            .push(MeshProperty::new(extractor, min, max, name)?);
        self.colorize_vector = false;
        Some(())
    }

    /// AddPropertyExtractor of a vector extractor of node or material-point
    /// data.
    pub fn add_vector_property(
        &mut self,
        extractor: VisualExtractor,
        min: f64,
        max: f64,
        name: &str,
    ) -> Option<()> {
        if !extractor.is_vector() || self.is_full() {
            return None;
        }
        self.vectors
            .push(MeshProperty::new(extractor, min, max, name)?);
        self.colorize_vector = true;
        Some(())
    }

    /// SetShrinkElements: with `shrink` each element is scaled by `factor`
    /// about the mean of its vertices. None, unchanged, for a nonfinite
    /// factor.
    pub fn set_shrink_elements(&mut self, shrink: bool, factor: f64) -> Option<()> {
        factor.is_finite().then(|| {
            self.shrink = shrink.then_some(factor);
            self.shrink_factor = factor;
        })
    }

    /// The shrink flag and factor.
    pub fn shrink_elements(&self) -> (bool, f64) {
        (self.shrink.is_some(), self.shrink_factor)
    }

    /// Update: the buffer sizes of the registered drawers; per element the
    /// positions of its nodes from the position extractor (first field
    /// where it finds data), or the reference positions; the shrinking;
    /// the properties of its nodes, a later field overwriting an earlier
    /// one, and over them the values of the material points extrapolated to
    /// the nodes, the states of the material before the auxiliary data; then
    /// the drawer buffers, and at last the colors. Vertices beyond the nodes
    /// of an element and the properties that no data give stay zero. None
    /// when the point data of an element cannot be computed.
    ///
    /// The class extrapolates scalars only: a vector property of material
    /// points, as ExtractHeatFlux, stays zero (ChDrawer.h:859). With
    /// `compiled_quirks` it does so here; the quirks also reach the
    /// extractors and the colormap.
    pub fn update(&self, model: &impl FieldModel, compiled_quirks: bool) -> Option<MeshData> {
        let mut sizes = (0, 0, 0);
        for (_, e, _) in model.elements() {
            self.dispatcher.increment_buffer_sizes(e, &mut sizes);
        }
        let mut mesh = DrawMesh::with_sizes(sizes.0, sizes.1, sizes.2);
        let mut scalars = vec![vec![0.; sizes.0]; self.scalars.len()];
        let mut vectors = vec![vec![Vec3::ZERO; sizes.0]; self.vectors.len()];
        let (mut vo, mut to, mut no) = (0, 0, 0);
        let all = || self.scalars.iter().chain(&self.vectors);
        let reads_points = all().any(|p| p.extractor.is_data_at_materialpoint());
        for (id, e, nodes) in model.elements() {
            if self.dispatcher.drawer(e).is_none() {
                continue;
            }
            let n = nodes.len();
            let data = |i: usize, f: usize| model.element_node_data(id, i, f);
            let mut fetched = false;
            if let Some(x) = &self.position {
                for f in 0..model.num_fields() {
                    for i in 0..n {
                        if let Some(VisualValue::Vector(p)) =
                            x.extract(VisualSource::Node(&data(i, f)?), false)
                        {
                            *mesh.vertices.get_mut(vo + i)? = p;
                            fetched = true;
                        }
                    }
                    if fetched {
                        break;
                    }
                }
            }
            if !fetched {
                for (i, p) in e.nodes().iter().enumerate() {
                    *mesh.vertices.get_mut(vo + i)? = *p;
                }
            }
            if let Some(factor) = self.shrink {
                let block = mesh.vertices.get_mut(vo..vo + n)?;
                let center = block.iter().fold(Vec3::ZERO, |a, &p| a + p) * (1.0 / n as f64);
                for p in block {
                    *p = center + (*p - center) * factor;
                }
            }
            let rule = e.quadrature(model.quadrature_order(id)?)?;
            let points: Vec<_> = rule.iter().map(|&(w, eta)| (w, e.shape(eta))).collect();
            let auxiliary = if reads_points {
                model.auxiliary_data(id).ok()?
            } else {
                Vec::new()
            };
            // The value of a property at every node, or None.
            let at_nodes = |x: &VisualExtractor| {
                let from = |k: usize| {
                    let one =
                        |p| match point_values(x, model, id, p, &auxiliary, compiled_quirks)[k] {
                            Some(VisualValue::Scalar(s)) => Some([s, 0., 0.]),
                            Some(VisualValue::Vector(v)) => Some([v.x, v.y, v.z]),
                            _ => None,
                        };
                    extrapolate(&points, (0..points.len()).map(one))
                };
                from(0).or_else(|| from(1))
            };
            for (prop, out) in self.scalars.iter().zip(&mut scalars) {
                for f in 0..model.num_fields() {
                    for i in 0..n {
                        if let Some(VisualValue::Scalar(s)) = prop
                            .extractor
                            .extract(VisualSource::Node(&data(i, f)?), false)
                        {
                            out[vo + i] = s;
                        }
                    }
                }
                for (i, v) in at_nodes(&prop.extractor).iter().flatten().enumerate() {
                    out[vo + i] = v[0];
                }
            }
            for (prop, out) in self.vectors.iter().zip(&mut vectors) {
                for f in 0..model.num_fields() {
                    for i in 0..n {
                        if let Some(VisualValue::Vector(v)) = prop
                            .extractor
                            .extract(VisualSource::Node(&data(i, f)?), false)
                        {
                            out[vo + i] = v;
                        }
                    }
                }
                if !compiled_quirks {
                    for (i, &[x, y, z]) in at_nodes(&prop.extractor).iter().flatten().enumerate() {
                        out[vo + i] = Vec3::new(x, y, z);
                    }
                }
            }
            self.dispatcher
                .update_buffers(e, &mut mesh, &mut vo, &mut to, &mut no)?;
        }
        let mut colors = vec![self.falsecolor.color; sizes.0];
        for (k, c) in colors.iter_mut().enumerate() {
            let last = if self.colorize_vector {
                self.vectors.last().zip(vectors.last().map(|v| v[k].norm()))
            } else {
                self.scalars.last().zip(scalars.last().map(|s| s[k]))
            };
            if let Some((property, value)) = last {
                *c = self.falsecolor.color(property, value, compiled_quirks);
            }
        }
        Some(MeshData {
            mesh,
            colors,
            scalars,
            vectors,
        })
    }
}
