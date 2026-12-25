//! ChVisualModelGlyphs of src/chrono/fea/multiphysics/ChDrawer.h: glyphs
//! (dots, arrows, principal axes) at the nodes and material points of a
//! field model, for the values of visual data extractors.
//!
//! [GlyphModel::update] answers the points and properties that Update
//! writes into its ChGlyphs, and [GlyphData::glyphs] the batch that
//! [crate::glyphs::Glyphs] turns into render buffers. The nodes come first,
//! in node order, then the material points of the elements in id order (the
//! class iterates two unordered maps).
use super::drawer::{point_values, Falsecolor, MeshProperty, MAX_PROPERTIES};
use super::fe_model::FieldModel;
use super::node_field::FieldData;
use super::visual::{VisualExtractor, VisualSource, VisualValue};
use crate::color::Color;
use crate::glyphs::Glyphs;
use crate::hexa::Matrix3;
use crate::math::{Frame, Quat, Vec3};
use crate::mbd_matrix::Matrix;

/// Most glyphs of one update.
pub const MAX_GLYPHS: usize = 1 << 15;

/// The kind of a property, which is also the draw mode that adding it
/// selects.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum GlyphMode {
    /// GLYPH_POINT, for scalars.
    #[default]
    Point,
    /// GLYPH_VECTOR.
    Vector,
    /// GLYPH_TENSOR.
    Tensor,
}

/// The values of one property at every glyph; zero where its extractor
/// found no data.
#[derive(Clone, Debug, PartialEq)]
pub enum GlyphValues {
    /// ChPropertyScalar.
    Scalars(Vec<f64>),
    /// ChPropertyVector.
    Vectors(Vec<Vec3>),
    /// The ChPropertyVector of the ascending eigenvalues and the
    /// ChPropertyQuaternion of the eigenvectors of a tensor, the columns of
    /// its rotation matrix. The signs of the axes are arbitrary.
    Tensors(Vec<(Vec3, Quat)>),
}

impl GlyphValues {
    fn empty(extractor: &VisualExtractor) -> Self {
        match mode(extractor) {
            GlyphMode::Point => Self::Scalars(Vec::new()),
            GlyphMode::Vector => Self::Vectors(Vec::new()),
            GlyphMode::Tensor => Self::Tensors(Vec::new()),
        }
    }

    // The value of the next glyph, zero without data. None for a tensor
    // without eigenvalues.
    fn push(&mut self, value: Option<VisualValue>) -> Option<()> {
        match (self, value) {
            (Self::Scalars(s), Some(VisualValue::Scalar(v))) => s.push(v),
            (Self::Scalars(s), _) => s.push(0.),
            (Self::Vectors(s), Some(VisualValue::Vector(v))) => s.push(v),
            (Self::Vectors(s), _) => s.push(Vec3::ZERO),
            (Self::Tensors(s), Some(VisualValue::Tensor(a))) => s.push(principal(&a)?),
            (Self::Tensors(s), _) => s.push((Vec3::ZERO, Quat::new(0., 0., 0., 0.))),
        }
        Some(())
    }
}

/// The output of ChVisualModelGlyphs::Update.
#[derive(Clone, Debug, PartialEq)]
pub struct GlyphData {
    /// GetDrawMode.
    pub mode: GlyphMode,
    /// Positions in m.
    pub points: Vec<Vec3>,
    /// The "color" property.
    pub colors: Vec<Color>,
    /// The properties in the order they were added.
    pub properties: Vec<GlyphValues>,
}

impl GlyphData {
    /// The batch that ChGlyphs draws: the points, or the last vector or
    /// tensor property at them. A glyph without a tensor has no axes and is
    /// left out of a tensor batch.
    pub fn glyphs(&self) -> Glyphs {
        let at = self.points.iter().copied().zip(self.colors.iter().copied());
        match (self.mode, self.properties.last()) {
            (GlyphMode::Vector, Some(GlyphValues::Vectors(v))) => {
                Glyphs::Vectors(at.zip(v).map(|((p, c), &v)| (p, v, c)).collect())
            }
            (GlyphMode::Tensor, Some(GlyphValues::Tensors(t))) => {
                let found = at.zip(t).filter(|(_, (_, q))| q.norm() > 0.5);
                let one = |((position, _), &(values, rotation))| {
                    let frame = Frame { position, rotation };
                    (frame, values)
                };
                Glyphs::Tensors(found.map(one).collect())
            }
            _ => Glyphs::Points(at.collect()),
        }
    }
}

/// ChVisualModelGlyphs.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GlyphModel {
    position: Option<VisualExtractor>,
    properties: Vec<MeshProperty>,
    falsecolor: Falsecolor,
}

fn mode(extractor: &VisualExtractor) -> GlyphMode {
    if extractor.is_vector() {
        GlyphMode::Vector
    } else if extractor.is_tensor() {
        GlyphMode::Tensor
    } else {
        GlyphMode::Point
    }
}

// Eigenvalues and rotation of the lower triangle of a tensor, as the
// SelfAdjointEigenSolver of the class.
fn principal(a: &Matrix3) -> Option<(Vec3, Quat)> {
    let ([x, y, z], axes) = Matrix(*a).self_adjoint_eigen()?;
    Some((Vec3::new(x, y, z), axes.raw_quaternion()?))
}

impl GlyphModel {
    /// The constructor: no extractor, white glyphs, no colormap.
    pub fn new() -> Self {
        Self::default()
    }

    /// AddPropertyExtractor of a scalar, vector or tensor extractor with
    /// the min, max and name of its property. The last property selects the
    /// draw mode and the color of a colormap. None, unchanged, for a
    /// quaternion extractor, a nonfinite bound or above [MAX_PROPERTIES].
    pub fn add_property(
        &mut self,
        extractor: VisualExtractor,
        min: f64,
        max: f64,
        name: &str,
    ) -> Option<()> {
        if extractor.is_quaternion() || self.properties.len() >= MAX_PROPERTIES {
            return None;
        }
        self.properties
            .push(MeshProperty::new(extractor, min, max, name)?);
        Some(())
    }

    /// AddPositionExtractor: a vector extractor of node data (ExtractPos)
    /// for the positions of the nodes, and of the material points through
    /// the shape functions. None, unchanged, for another extractor.
    pub fn add_position_extractor(&mut self, extractor: VisualExtractor) -> Option<()> {
        (extractor.is_vector() && !extractor.is_data_at_materialpoint())
            .then(|| self.position = Some(extractor))
    }

    /// SetColormap: a uniform color, or a colormap over the min and max of
    /// the property that was added last.
    pub fn set_colormap(&mut self, falsecolor: Falsecolor) {
        self.falsecolor = falsecolor;
    }

    /// The names of the properties of the ChGlyphs: "color", then those
    /// that were added, a tensor twice (eigenvalues and rotation). With
    /// `compiled_quirks` also the property "V" that SetDrawMode adds before
    /// the first vector property is in place; it stays zero and unused.
    pub fn property_names(&self, compiled_quirks: bool) -> Vec<&str> {
        let mut names = vec!["color"];
        let mut spare = compiled_quirks;
        for p in &self.properties {
            names.push(&p.name);
            match mode(&p.extractor) {
                GlyphMode::Point => {}
                GlyphMode::Tensor => names.push(&p.name),
                GlyphMode::Vector => {
                    if std::mem::take(&mut spare) {
                        names.push("V");
                    }
                }
            }
        }
        names
    }

    /// Update: a glyph at every node when an extractor reads node data and
    /// at every material point when one reads material-point data, with the
    /// values of all properties there. A node takes its position from the
    /// first field where the position extractor finds data, or its reference
    /// position. At a point, a scalar or vector of the auxiliary data goes
    /// over one of the material states, and a tensor of the states over one
    /// of the auxiliary data. None when the point data of an element cannot
    /// be computed, or above [MAX_GLYPHS].
    ///
    /// `compiled_quirks` repeats three defects of the class.
    /// - A scalar wrapper (X(), Length(), VonMises(), …) answers
    ///   IsDataAtNode with IsDataAtMaterialpoint (ChVisualDataExtractor.h:149
    ///   and :269), so that a wrapper of node data alone draws no glyph and
    ///   one of material-point data draws the nodes too.
    /// - At a material point only the scalars at DataAtNode are read
    ///   (ChDrawer.h:543), so that a scalar at DataAtMaterialpoint stays
    ///   zero; a wrapper passes through the first defect.
    /// - A tensor property colors the glyphs by the last vector property, or
    ///   not at all (ChDrawer.h:378), instead of the length of its
    ///   eigenvalues.
    pub fn update(&self, model: &impl FieldModel, compiled_quirks: bool) -> Option<GlyphData> {
        let quirks = compiled_quirks;
        let extractors = || self.properties.iter().map(|p| &p.extractor);
        let draw_nodes = extractors().any(|x| x.is_data_at_node(quirks));
        let draw_points = extractors().any(|x| x.is_data_at_materialpoint());
        let mut total = if draw_nodes { model.model_nodes() } else { 0 };
        for (id, e, _) in model
            .elements()
            .take(if draw_points { usize::MAX } else { 0 })
        {
            total += e.point_count(model.quadrature_order(id)?).ok()?;
        }
        if total > MAX_GLYPHS {
            return None;
        }
        let mut points = Vec::new();
        let mut properties: Vec<_> = extractors().map(GlyphValues::empty).collect();
        let position = |data: &FieldData| {
            let source = VisualSource::Node(data);
            match self.position.as_ref()?.extract(source, quirks) {
                Some(VisualValue::Vector(p)) => Some(p),
                _ => None,
            }
        };
        let fields = 0..model.num_fields();
        for node in 0..if draw_nodes { model.model_nodes() } else { 0 } {
            let data: Option<Vec<_>> = fields.clone().map(|f| model.node_data(node, f)).collect();
            let data = data?;
            let at = data.iter().find_map(position);
            points.push(at.or_else(|| model.node_reference(node))?);
            for (x, out) in extractors().zip(&mut properties) {
                // A later field overwrites an earlier one.
                let value = |d| x.extract(VisualSource::Node(d), quirks);
                out.push(data.iter().rev().find_map(value))?;
            }
        }
        for (id, e, nodes) in model
            .elements()
            .take(if draw_points { usize::MAX } else { 0 })
        {
            let current = fields.clone().find_map(|f| {
                let one = |i| position(&model.element_node_data(id, i, f)?);
                (0..nodes.len()).map(one).collect::<Option<Vec<_>>>()
            });
            let corners = current.as_deref().unwrap_or(e.nodes());
            let auxiliary = model.auxiliary_data(id).ok()?;
            let rule = e.quadrature(model.quadrature_order(id)?)?;
            for (k, (_, eta)) in rule.into_iter().enumerate() {
                let sum = |a, (&p, n): (&Vec3, f64)| a + p * n;
                points.push(corners.iter().zip(e.shape(eta)).fold(Vec3::ZERO, sum));
                for (x, out) in extractors().zip(&mut properties) {
                    let [state, own] = point_values(x, model, id, k, &auxiliary, quirks);
                    let read = if quirks {
                        x.is_data_at_node(true)
                    } else {
                        x.is_data_at_materialpoint()
                    };
                    out.push(match mode(x) {
                        GlyphMode::Point if !read => None,
                        GlyphMode::Tensor => state.or(own),
                        _ => own.or(state),
                    })?;
                }
            }
        }
        let mode = extractors().next_back().map(mode).unwrap_or_default();
        let last = if quirks && mode == GlyphMode::Tensor {
            extractors().rposition(VisualExtractor::is_vector)
        } else {
            self.properties.len().checked_sub(1)
        };
        let color = |k: usize| {
            let Some(i) = last else {
                return self.falsecolor.color;
            };
            let value = match &properties[i] {
                GlyphValues::Scalars(s) => s[k],
                GlyphValues::Vectors(v) => v[k].norm(),
                GlyphValues::Tensors(t) => t[k].0.norm(),
            };
            self.falsecolor.color(&self.properties[i], value, quirks)
        };
        Some(GlyphData {
            mode,
            colors: (0..points.len()).map(color).collect(),
            points,
            properties,
        })
    }
}
