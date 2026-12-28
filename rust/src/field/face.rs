//! The surface elements of the multiphysics FEA framework:
//! ChFieldTetrahedron4Face and ChFieldHexahedron8Face (ChFieldElementSurface
//! on a face of a volume element), the fallback Jacobians of
//! ChFieldElementLine and ChFieldElementSurface, and the loadable wrappers
//! ChFieldElementLoadableVolume and ChFieldElementLoadableSurface that give
//! a load the field states of an element.
//!
//! Face coordinates are (u, v): on [0, 1] with u + v ≤ 1 for a triangle,
//! on [−1, 1]² for a quadrilateral. Positions in m.

use super::deformation::{FieldElement, MAX_HEXAHEDRON_ORDER};
use super::heat::{
    hexa_face_axes, hexa_face_nodes, hexa_face_normal, hexa_face_shape, tetra_face_axes,
    tetra_face_nodes, tetra_face_normal, tetra_face_shape,
};
use super::node_field::{self, NodeField};
use super::stress::Error;
use crate::hexa::Matrix3;
use crate::math::Vec3;
use crate::quadrature::{triangle_rule, GaussLegendre};

/// The state and force vectors of the ChVariables of one node.
pub type VariablesView<'a> = (&'a [f64], &'a [f64]);

/// A face of a volume element.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldFace {
    element: FieldElement,
    face: usize,
}

fn columns(a: Vec3, b: Vec3, c: Vec3) -> Matrix3 {
    [[a.x, b.x, c.x], [a.y, b.y, c.y], [a.z, b.z, c.z]]
}

impl FieldFace {
    /// ChFieldTetrahedron4Face (faces 0–3) or ChFieldHexahedron8Face (faces
    /// 0–5) of an element; None for another face index.
    pub fn new(element: FieldElement, face: usize) -> Option<Self> {
        (face < element.num_faces()).then_some(Self { element, face })
    }

    /// The element of the face.
    pub fn element(&self) -> &FieldElement {
        &self.element
    }

    /// The face index on its element.
    pub fn face_id(&self) -> usize {
        self.face
    }

    /// The element nodes of the face, in the order of its shape functions
    /// (GetFaceNodeMapping).
    pub fn node_indices(&self) -> Vec<usize> {
        match self.element {
            FieldElement::Tetrahedron4(_) => tetra_face_nodes(self.face).map(|n| n.to_vec()),
            FieldElement::Hexahedron8(_) => hexa_face_nodes(self.face).map(|n| n.to_vec()),
        }
        .unwrap_or_default()
    }

    /// GetNumNodes: 3 or 4.
    pub fn num_nodes(&self) -> usize {
        self.node_indices().len()
    }

    /// GetNode: the reference position of face node `n`.
    pub fn node(&self, n: usize) -> Option<Vec3> {
        self.node_indices()
            .get(n)
            .and_then(|&i| self.element.node(i))
    }

    /// GetSpatialDimensions: 3.
    pub fn spatial_dimensions(&self) -> usize {
        3
    }

    /// GetManifoldDimensions of ChFieldElementSurface: 2.
    pub fn manifold_dimensions(&self) -> usize {
        SURFACE_MANIFOLD_DIMENSIONS
    }

    /// ComputeN at (u, v): the weights of the face nodes.
    pub fn shape(&self, u: f64, v: f64) -> Vec<f64> {
        match self.element {
            FieldElement::Tetrahedron4(_) => tetra_face_shape(self.face, u, v).map(|n| n.to_vec()),
            FieldElement::Hexahedron8(_) => hexa_face_shape(self.face, u, v).map(|n| n.to_vec()),
        }
        .unwrap_or_default()
    }

    /// ComputedNde: None, as both classes throw "Not implemented".
    pub fn shape_derivatives(&self, _u: f64, _v: f64) -> Option<Vec<[f64; 2]>> {
        None
    }

    /// ComputeJ at (u, v): the two tangents of the face as columns, a zero
    /// third column, and the area scale |J₀ × J₁|. For tetrahedron face 3,
    /// `compiled_quirks` takes the tangents of face 2 as in Chrono before #557.
    pub fn jacobian(&self, u: f64, v: f64, compiled_quirks: bool) -> Option<(Matrix3, f64)> {
        let (a, b) = match &self.element {
            FieldElement::Tetrahedron4(x) => tetra_face_axes(x, self.face, compiled_quirks)?,
            FieldElement::Hexahedron8(x) => hexa_face_axes(x, self.face, u, v)?,
        };
        Some((columns(a, b, Vec3::ZERO), a.cross(b).norm()))
    }

    /// ComputeJinv: None, as both classes throw "Not implemented".
    pub fn jacobian_inverse(&self, _u: f64, _v: f64) -> Option<(Matrix3, f64)> {
        None
    }

    /// GetNumQuadraturePointsForOrder: None, as both classes throw.
    pub fn quadrature_point_count(&self, _order: usize) -> Option<usize> {
        None
    }

    /// GetMaterialPointWeight: None, as both classes throw; the face loads
    /// integrate with the triangle or Gauss–Legendre rules of the loader.
    pub fn material_point_weight(&self, _order: usize, _i: usize) -> Option<(f64, [f64; 3])> {
        None
    }

    /// IsTriangleIntegrationCompatible: true for the tetrahedron face.
    pub fn is_triangle_integration_compatible(&self) -> bool {
        matches!(self.element, FieldElement::Tetrahedron4(_))
    }

    /// ComputeNormal at (u, v): the unit normal, outward for a positively
    /// oriented element.
    pub fn normal(&self, u: f64, v: f64) -> Result<Vec3, Error> {
        match &self.element {
            FieldElement::Tetrahedron4(x) => tetra_face_normal(x, self.face),
            FieldElement::Hexahedron8(x) => hexa_face_normal(x, self.face, u, v),
        }
    }

    /// ChLoaderPressure on a ChFieldElementLoadableSurface of the displacement
    /// field. Returns forces in N in [Self::node_indices] order, positive
    /// pressure (Pa) acting into the solid. Geometry is the reference face,
    /// so even a stiff load has zero derivative with respect to field state.
    /// `compiled_quirks` reproduces the tetrahedron face 3 area in [Self::jacobian].
    pub fn pressure_load(
        &self,
        pressure: f64,
        order: usize,
        compiled_quirks: bool,
    ) -> Result<Vec<Vec3>, Error> {
        if !pressure.is_finite() || order == 0 || order > MAX_HEXAHEDRON_ORDER {
            return Err(Error::InvalidParameter);
        }
        let mut q = vec![Vec3::ZERO; self.num_nodes()];
        let mut accumulate = |u, v, weight: f64| -> Result<(), Error> {
            let (_, det) = self
                .jacobian(u, v, compiled_quirks)
                .ok_or(Error::InvalidParameter)?;
            if !det.is_finite() || det <= 0. {
                return Err(Error::InvalidDeformation);
            }
            let force = -pressure * self.normal(u, v)?;
            for (qi, n) in q.iter_mut().zip(self.shape(u, v)) {
                *qi += n * force * (det * weight);
                if !qi.is_finite() {
                    return Err(Error::InvalidDeformation);
                }
            }
            Ok(())
        };
        if self.is_triangle_integration_compatible() {
            for &[u, v, w] in triangle_rule(order).ok_or(Error::InvalidParameter)? {
                accumulate(u, v, w / 2.)?;
            }
        } else {
            let rule = GaussLegendre::new(order).ok_or(Error::InvalidParameter)?;
            for &[u, wu] in rule.points() {
                for &[v, wv] in rule.points() {
                    accumulate(u, v, wu * wv)?;
                }
            }
        }
        Ok(q)
    }
}

/// The fallback ComputeJ of ChFieldElementLine from the node positions and
/// dN/dη of each node: J₀ = Σ Xᵢ dNᵢ/dη, J₁ = J₀ × x̂, J₂ = J₀ × J₁, and the
/// length scale |J₀|. A line along x̂ gives zero second and third columns,
/// as in the class. None for unequal or empty lists or nonfinite values.
pub fn line_jacobian(nodes: &[Vec3], dnde: &[f64]) -> Option<(Matrix3, f64)> {
    if nodes.is_empty() || nodes.len() != dnde.len() || !nodes.iter().all(|p| p.is_finite()) {
        return None;
    }
    let j0 = nodes
        .iter()
        .zip(dnde)
        .fold(Vec3::ZERO, |s, (p, d)| s + *p * *d);
    let j1 = j0.cross(Vec3::new(1., 0., 0.));
    let j2 = j0.cross(j1);
    j0.is_finite().then(|| (columns(j0, j1, j2), j0.norm()))
}

/// The fallback ComputeJ of ChFieldElementSurface from the node positions
/// and (dN/dη₀, dN/dη₁) of each node: J₀ and J₁ the tangents, J₂ = J₀ × J₁.
/// It returns the area scale |J₀ × J₁|, the scale that both face classes
/// return and that ChFieldElement documents as the determinant; with
/// `compiled_quirks` it returns |J₀|, as the compiled fallback
/// (ChFieldElement.cpp:39). The compiled fallback also sizes dN/dη with
/// one row and reads two.
pub fn surface_jacobian(
    nodes: &[Vec3],
    dnde: &[[f64; 2]],
    compiled_quirks: bool,
) -> Option<(Matrix3, f64)> {
    if nodes.is_empty() || nodes.len() != dnde.len() || !nodes.iter().all(|p| p.is_finite()) {
        return None;
    }
    let sum = |k: usize| {
        nodes
            .iter()
            .zip(dnde)
            .fold(Vec3::ZERO, |s, (p, d)| s + *p * d[k])
    };
    let (j0, j1) = (sum(0), sum(1));
    let j2 = j0.cross(j1);
    let scale = if compiled_quirks {
        j0.norm()
    } else {
        j2.norm()
    };
    (j0.is_finite() && j1.is_finite()).then(|| (columns(j0, j1, j2), scale))
}

/// The element of a loadable wrapper.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LoadableElement {
    /// ChFieldElementLoadableVolume of a volume element.
    Volume(FieldElement),
    /// ChFieldElementLoadableSurface of a face.
    Surface(FieldFace),
}

impl LoadableElement {
    fn num_nodes(&self) -> usize {
        match self {
            Self::Volume(e) => e.nodes().len(),
            Self::Surface(f) => f.num_nodes(),
        }
    }
}

/// ChFieldElementLoadableVolume and ChFieldElementLoadableSurface: an
/// element with the field nodes of its nodes, in element order, that gives
/// a loader the states of those nodes in one field.
#[derive(Clone, Debug, PartialEq)]
pub struct FieldLoadable {
    element: LoadableElement,
    nodes: Vec<usize>,
}

impl FieldLoadable {
    /// The wrapper of an element whose nodes are the field nodes `nodes`;
    /// None when the counts differ.
    pub fn new(element: LoadableElement, nodes: Vec<usize>) -> Option<Self> {
        (nodes.len() == element.num_nodes()).then_some(Self { element, nodes })
    }

    /// SetElement: another element with its field nodes; refused with the
    /// wrapper unchanged when the counts differ.
    pub fn set_element(
        &mut self,
        element: LoadableElement,
        nodes: Vec<usize>,
    ) -> Result<(), node_field::Error> {
        *self = Self::new(element, nodes).ok_or(node_field::Error::WrongKind)?;
        Ok(())
    }

    /// GetElement.
    pub fn element(&self) -> &LoadableElement {
        &self.element
    }

    /// The field nodes of the element.
    pub fn nodes(&self) -> &[usize] {
        &self.nodes
    }

    /// GetLoadableNumCoordsPosLevel: nodes times the coordinates of one.
    pub fn num_coords_pos_level(&self, field: &NodeField) -> usize {
        self.nodes.len() * field.num_field_coords_pos_level()
    }

    /// GetLoadableNumCoordsVelLevel.
    pub fn num_coords_vel_level(&self, field: &NodeField) -> usize {
        self.nodes.len() * field.num_field_coords_vel_level()
    }

    /// GetNumFieldCoords: the velocity-level coordinates of one node.
    pub fn num_field_coords(&self, field: &NodeField) -> usize {
        field.num_field_coords_vel_level()
    }

    fn data<'a>(
        &self,
        field: &'a NodeField,
    ) -> Result<Vec<&'a node_field::FieldData>, node_field::Error> {
        self.nodes
            .iter()
            .map(|&n| field.node_data(n).ok_or(node_field::Error::UnknownNode))
            .collect()
    }

    fn block(
        &self,
        field: &NodeField,
        offset: usize,
        out: &mut [f64],
        vel: bool,
    ) -> Result<(), node_field::Error> {
        let data = self.data(field)?;
        let n = self.num_coords_pos_level(field);
        let end = offset
            .checked_add(n)
            .filter(|&e| e <= out.len())
            .ok_or(node_field::Error::OutOfRange)?;
        let values: Vec<f64> = data
            .iter()
            .flat_map(|d| if vel { d.state_dt() } else { d.state() }.iter().copied())
            .collect();
        out[offset..end].copy_from_slice(&values);
        Ok(())
    }

    /// LoadableGetStateBlockPosLevel: the State of each node in turn from
    /// `offset`.
    pub fn state_block_pos_level(
        &self,
        field: &NodeField,
        offset: usize,
        out: &mut [f64],
    ) -> Result<(), node_field::Error> {
        self.block(field, offset, out, false)
    }

    /// LoadableGetStateBlockVelLevel: the StateDt of each node in turn.
    pub fn state_block_vel_level(
        &self,
        field: &NodeField,
        offset: usize,
        out: &mut [f64],
    ) -> Result<(), node_field::Error> {
        self.block(field, offset, out, true)
    }

    /// LoadableStateIncrement: x_new = x + Dv for each node, node i at
    /// off_x + i n and off_v + i n.
    pub fn state_increment(
        &self,
        field: &NodeField,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Result<(), node_field::Error> {
        let data = self.data(field)?;
        let n = field.num_field_coords_pos_level();
        let size = self.num_coords_pos_level(field);
        let fits = |off: usize, len: usize| off.checked_add(size).is_some_and(|e| e <= len);
        if !fits(off_x, x.len().min(x_new.len())) || !fits(off_v, dv.len()) {
            return Err(node_field::Error::OutOfRange);
        }
        for (i, d) in data.iter().enumerate() {
            d.int_state_increment(off_x + i * n, x_new, x, off_v + i * n, dv)?;
        }
        Ok(())
    }

    /// LoadableGetVariables: the ChVariables state and force of each node.
    pub fn variables<'a>(
        &self,
        field: &'a NodeField,
    ) -> Result<Vec<VariablesView<'a>>, node_field::Error> {
        Ok(self
            .data(field)?
            .into_iter()
            .map(|d| d.variables())
            .collect())
    }

    /// GetDensity of ChFieldElementLoadableVolume: 0, so a gravity loader on
    /// the wrapper adds nothing; the models take the density of their
    /// material.
    pub fn density(&self) -> f64 {
        0.
    }

    /// IsTetrahedronIntegrationNeeded of the volume wrapper.
    pub fn is_tetrahedron_integration_needed(&self) -> bool {
        match &self.element {
            LoadableElement::Volume(e) => e.is_tetrahedron_integration_compatible(),
            LoadableElement::Surface(_) => false,
        }
    }

    /// IsTrianglePrismIntegrationNeeded of the volume wrapper.
    pub fn is_triangle_prism_integration_needed(&self) -> bool {
        match &self.element {
            LoadableElement::Volume(e) => e.is_triangle_prism_integration_compatible(),
            LoadableElement::Surface(_) => false,
        }
    }

    /// IsTriangleIntegrationNeeded of the surface wrapper.
    pub fn is_triangle_integration_needed(&self) -> bool {
        match &self.element {
            LoadableElement::Surface(f) => f.is_triangle_integration_compatible(),
            LoadableElement::Volume(_) => false,
        }
    }
}

/// GetManifoldDimensions of ChFieldElementLine: 1, the one tangent of
/// [`line_jacobian`].
pub const LINE_MANIFOLD_DIMENSIONS: usize = 1;

/// GetManifoldDimensions of ChFieldElementSurface: 2, the two tangents of
/// [`surface_jacobian`] and of every [`FieldFace`].
pub const SURFACE_MANIFOLD_DIMENSIONS: usize = 2;
