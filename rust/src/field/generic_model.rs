//! ChFEModelImpl, ChFEModelGeneric and ChFEModelIntegrating of
//! src/chrono/fea/multiphysics/ChFEModel.h: a model on any set of fields
//! whose element law is given by the caller.
//!
//! [GenericModel] holds the fields, the elements with their
//! [DataPerElement], and a law. An [ElementLaw] gives the internal loads and
//! the tangent matrices of one element (ChFEModelGeneric); [Integrating]
//! makes one from a [PointLaw] with the quadrature loop of
//! ChFEModelIntegrating. The states that the material keeps at its points
//! (the ChFieldDataState parts of CreateMaterialPointData, in the order of
//! ForEach) are degrees of freedom of the model: they pass between the
//! model and the system vectors through the IntState, IntLoad and
//! descriptor calls. The element loads go to the offsets of the field nodes.
//!
//! Local coordinates of an element run over the fields, then its nodes,
//! then the components of the field. Elements act in id order; the class
//! walks an unordered map. Every call checks its input first and leaves the
//! model and the vectors unchanged when it returns an error.
use super::deformation::FieldElement;
use super::fe_model::FieldModel;
use super::model::{MAX_ELEMENTS, MAX_NODES};
use super::node_field::{Error, FieldData, FieldKind, NodeField};
use crate::descriptor::KrmBlock;
use crate::math::Vec3;

/// Most fields of one model.
pub const MAX_MODEL_FIELDS: usize = 8;
/// Most coordinates of one node over all fields.
pub const MAX_NODE_COORDS: usize = 32;
/// Most states at one material point.
pub const MAX_POINT_STATES: usize = 8;
/// Most states at the points of all elements together.
pub const MAX_STATES: usize = 1 << 15;
/// Most quadrature points of all elements together.
pub const MAX_POINTS: usize = 1 << 15;
/// Most matrix coefficients of all [ElementData::Krm] together, 8 MiB.
pub const MAX_KRM_VALUES: usize = 1 << 20;

/// ChElementData: the element property that a model attaches to each
/// element, here with or without a block of tangent matrices.
#[derive(Clone, Debug, Default)]
pub enum ElementData {
    /// ChElementDataNONE: no block, so the model gives no tangent matrix.
    #[default]
    None,
    /// ChElementDataKRM.
    Krm(KrmBlock),
}

impl ElementData {
    /// GetKRM. The method of the class is not virtual, so a call through
    /// the ChElementData reference of the element iterator returns null for
    /// ChElementDataKRM too; here the block is found from the data itself.
    pub fn krm(&self) -> Option<&KrmBlock> {
        match self {
            Self::None => None,
            Self::Krm(block) => Some(block),
        }
    }
}

/// DataPerElement: the data that the model keeps for one element.
#[derive(Clone, Debug, Default)]
pub struct DataPerElement {
    pub element_data: ElementData,
    /// The states of the material at each point; empty when the material
    /// keeps none.
    pub matpoints_data: Vec<Vec<FieldData>>,
    /// The nodes of the element, whose data nodes_data of the class points
    /// to.
    pub nodes: Vec<usize>,
}

impl DataPerElement {
    /// DataPerElement(n_matpoints, n_nodes): that many points without a
    /// state and that many nodes, all node 0 until the model sets them. The
    /// auxiliary point data of the class belong to a law here.
    pub fn new(n_matpoints: usize, n_nodes: usize) -> Self {
        Self {
            element_data: ElementData::None,
            matpoints_data: vec![Vec::new(); n_matpoints],
            nodes: vec![0; n_nodes],
        }
    }
}

/// What a law sees of one element.
#[derive(Clone, Copy, Debug)]
pub struct ElementView<'a> {
    pub id: usize,
    pub shape: &'a FieldElement,
    pub data: &'a DataPerElement,
    /// GetQuadratureOrder of the element.
    pub order: usize,
    fields: &'a [NodeField],
}

impl<'a> ElementView<'a> {
    /// get_data_per_node: the data of node `i_node` in field `i_field`.
    pub fn node_data(&self, i_node: usize, i_field: usize) -> Option<&'a FieldData> {
        self.fields
            .get(i_field)?
            .node_data(*self.data.nodes.get(i_node)?)
    }

    /// The number of fields of the model.
    pub fn num_fields(&self) -> usize {
        self.fields.len()
    }

    // The data of the nodes in the order of the local coordinates.
    fn walk(&self) -> impl Iterator<Item = Option<&'a FieldData>> + use<'a> {
        let (fields, nodes) = (self.fields, &self.data.nodes);
        fields
            .iter()
            .flat_map(move |f| nodes.iter().map(move |&n| f.node_data(n)))
    }

    /// GetFieldStateBlock of every field, one after the other.
    pub fn states(&self) -> Vec<f64> {
        let all = self.walk().flatten();
        all.flat_map(FieldData::state).copied().collect()
    }

    /// GetFieldStateBlockDt of every field, one after the other.
    pub fn states_dt(&self) -> Vec<f64> {
        let all = self.walk().flatten();
        all.flat_map(FieldData::state_dt).copied().collect()
    }
}

/// The element functions of a model: ElementComputeInternalLoads and
/// ElementComputeKRMmatrices.
pub trait ElementLaw {
    /// Adds the internal loads of the element to `fi`, which starts at
    /// zero; false when the element cannot be evaluated.
    fn internal_loads(&self, e: &ElementView, fi: &mut [f64]) -> bool;

    /// Adds `kf` K + `rf` R + `mf` M to the row-major `h`, which starts at
    /// zero.
    fn krm_matrices(&self, e: &ElementView, h: &mut [f64], kf: f64, rf: f64, mf: f64) -> bool;
}

/// One quadrature point of an element.
#[derive(Clone, Debug)]
pub struct QuadraturePoint {
    pub index: usize,
    /// Natural coordinates.
    pub eta: [f64; 3],
    /// Shape functions of the nodes.
    pub n: Vec<f64>,
    /// Their gradients in space, in 1/m.
    pub dndx: Vec<[f64; 3]>,
    /// Quadrature weight times det J.
    pub s: f64,
}

/// The point functions of a model: PointComputeInternalLoads and
/// PointComputeKRMmatrices. The factor `s` of the point is not yet in the
/// result of the loads, and it is in the three factors of the matrices.
pub trait PointLaw {
    /// Adds s times the loads at the point to `fi`.
    fn internal_loads(&self, e: &ElementView, p: &QuadraturePoint, fi: &mut [f64]) -> bool;

    /// Adds `kf` K + `rf` R + `mf` M at the point to the row-major `h`.
    fn krm_matrices(
        &self,
        e: &ElementView,
        p: &QuadraturePoint,
        h: &mut [f64],
        factors: [f64; 3],
    ) -> bool;
}

/// ChFEModelIntegrating: the element law that sums a point law over the
/// quadrature points of the order of the element.
#[derive(Clone, Debug)]
pub struct Integrating<P>(pub P);

fn quadrature(e: &ElementView) -> Option<Vec<QuadraturePoint>> {
    let points = e.shape.points(e.order).ok()?;
    let rule = e.shape.quadrature(e.order)?;
    let all = points.into_iter().zip(rule).enumerate();
    Some(
        all.map(|(index, (p, (_, eta)))| QuadraturePoint {
            index,
            eta,
            n: p.n,
            dndx: p.dndx,
            s: p.s,
        })
        .collect(),
    )
}

impl<P: PointLaw> ElementLaw for Integrating<P> {
    fn internal_loads(&self, e: &ElementView, fi: &mut [f64]) -> bool {
        quadrature(e).is_some_and(|points| points.iter().all(|p| self.0.internal_loads(e, p, fi)))
    }

    fn krm_matrices(&self, e: &ElementView, h: &mut [f64], kf: f64, rf: f64, mf: f64) -> bool {
        quadrature(e).is_some_and(|points| {
            points.iter().all(|p| {
                let factors = [kf * p.s, rf * p.s, mf * p.s];
                self.0.krm_matrices(e, p, h, factors)
            })
        })
    }
}

/// The linear element law Fi = −(K S + R dS/dt) with a mass matrix M, all
/// three given per element id in row-major order.
#[derive(Clone, Debug, Default)]
pub struct ElementMatrices(pub Vec<[Vec<f64>; 3]>);

impl ElementLaw for ElementMatrices {
    fn internal_loads(&self, e: &ElementView, fi: &mut [f64]) -> bool {
        let Some([k, r, _]) = self.0.get(e.id) else {
            return false;
        };
        let (n, s, v) = (fi.len(), e.states(), e.states_dt());
        if [k, r].iter().any(|m| m.len() != n * n) || s.len() != n {
            return false;
        }
        for (i, f) in fi.iter_mut().enumerate() {
            for j in 0..n {
                *f -= k[i * n + j] * s[j] + r[i * n + j] * v[j];
            }
        }
        true
    }

    fn krm_matrices(&self, e: &ElementView, h: &mut [f64], kf: f64, rf: f64, mf: f64) -> bool {
        let Some([k, r, m]) = self.0.get(e.id) else {
            return false;
        };
        if [k, r, m].iter().any(|x| x.len() != h.len()) {
            return false;
        }
        for (i, h) in h.iter_mut().enumerate() {
            *h += kf * k[i] + rf * r[i] + mf * m[i];
        }
        true
    }
}

/// The linear point law with one set of coefficients per field, for every
/// component of the field alone: stiffness k for its gradient, damping r
/// and density m for its value, all per volume.
#[derive(Clone, Debug, Default)]
pub struct PointCoefficients(pub Vec<[f64; 3]>);

impl PointCoefficients {
    // Calls f with the row, the column, ∇Na·∇Nb, Na Nb and the coefficients
    // of every entry of the element matrices that is not zero by form.
    fn visit(
        &self,
        e: &ElementView,
        p: &QuadraturePoint,
        mut f: impl FnMut(usize, usize, f64, f64, &[f64; 3]),
    ) -> bool {
        if self.0.len() != e.num_fields() {
            return false;
        }
        let mut at = 0;
        for (field, coefficients) in e.fields.iter().zip(&self.0) {
            let c = field.num_field_coords_vel_level();
            for (a, da) in p.dndx.iter().enumerate() {
                for (b, db) in p.dndx.iter().enumerate() {
                    let g = da[0] * db[0] + da[1] * db[1] + da[2] * db[2];
                    let nn = p.n[a] * p.n[b];
                    for i in 0..c {
                        f(at + a * c + i, at + b * c + i, g, nn, coefficients);
                    }
                }
            }
            at += c * p.n.len();
        }
        true
    }
}

impl PointLaw for PointCoefficients {
    fn internal_loads(&self, e: &ElementView, p: &QuadraturePoint, fi: &mut [f64]) -> bool {
        let (s, v) = (e.states(), e.states_dt());
        self.visit(e, p, |i, j, g, nn, c| {
            fi[i] -= p.s * (c[0] * g * s[j] + c[1] * nn * v[j]);
        })
    }

    fn krm_matrices(
        &self,
        e: &ElementView,
        p: &QuadraturePoint,
        h: &mut [f64],
        [kf, rf, mf]: [f64; 3],
    ) -> bool {
        let n = h.len().isqrt();
        self.visit(e, p, |i, j, g, nn, c| {
            h[i * n + j] += kf * c[0] * g + (rf * c[1] + mf * c[2]) * nn;
        })
    }
}

/// ChFEModelImpl with the law of a ChFEModelGeneric.
#[derive(Clone, Debug)]
pub struct GenericModel<L> {
    law: L,
    kinds: Vec<FieldKind>,
    fields: Vec<NodeField>,
    positions: Vec<Vec3>,
    point_kinds: Vec<FieldKind>,
    with_krm: bool,
    elements: Vec<Option<(FieldElement, DataPerElement)>>,
    // The quadrature order and the number of points of every element id.
    orders: Vec<(usize, usize)>,
    points: usize,
    krm_values: usize,
    states: usize,
    offset_x: usize,
    offset_w: usize,
    n_dofs: usize,
    n_dofs_w: usize,
    time: f64,
}

// The end of `count` values from `off` fits in `len`.
fn fits(off: usize, count: usize, len: usize) -> Result<(), Error> {
    match off.checked_add(count) {
        Some(end) if end <= len => Ok(()),
        _ => Err(Error::OutOfRange),
    }
}

impl<L: ElementLaw> GenericModel<L> {
    /// ChFEModelGeneric(fields): a model on new fields of the given kinds.
    /// `point_kinds` are the states of the material at each point (empty
    /// for a material without point data), `with_krm` selects
    /// ChElementDataKRM instead of ChElementDataNONE.
    pub fn new(
        kinds: &[FieldKind],
        point_kinds: &[FieldKind],
        with_krm: bool,
        law: L,
    ) -> Result<Self, Error> {
        if kinds.is_empty()
            || kinds.len() > MAX_MODEL_FIELDS
            || point_kinds.len() > MAX_POINT_STATES
        {
            return Err(Error::InvalidInput);
        }
        let fields = kinds.iter().map(|&k| NodeField::new(k));
        let fields = fields.collect::<Option<Vec<_>>>();
        let fields = fields.ok_or(Error::InvalidInput)?;
        let coords: usize = kinds.iter().map(|k| k.num_coords_vel_level()).sum();
        if coords > MAX_NODE_COORDS || point_kinds.iter().any(|&k| FieldData::new(k).is_none()) {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            law,
            kinds: kinds.to_vec(),
            fields,
            positions: Vec::new(),
            point_kinds: point_kinds.to_vec(),
            with_krm,
            elements: Vec::new(),
            orders: Vec::new(),
            points: 0,
            krm_values: 0,
            states: 0,
            offset_x: 0,
            offset_w: 0,
            n_dofs: 0,
            n_dofs_w: 0,
            time: 0.,
        })
    }

    /// Adds a node at a reference position in m to every field.
    pub fn add_node(&mut self, position: Vec3) -> Result<usize, Error> {
        if !position.is_finite() || self.positions.len() >= MAX_NODES {
            return Err(Error::InvalidInput);
        }
        let id = self.positions.len();
        for f in &mut self.fields {
            f.add_node(id)?;
        }
        self.positions.push(position);
        Ok(id)
    }

    /// AddElement with 4 nodes (tetrahedron) or 8 (hexahedron). The shape is
    /// not checked here: [Integrating] refuses an element whose Jacobian is
    /// not positive at a quadrature point. Its point states start at [GenericModel::setup_initial].
    pub fn add_element(&mut self, nodes: &[usize]) -> Result<usize, Error> {
        let positions = nodes.iter().map(|&n| self.positions.get(n).copied());
        let x = positions.collect::<Option<Vec<_>>>();
        let x = x.ok_or(Error::UnknownNode)?;
        let shape = match nodes.len() {
            4 => FieldElement::Tetrahedron4(std::array::from_fn(|i| x[i])),
            8 => FieldElement::Hexahedron8(std::array::from_fn(|i| x[i])),
            _ => return Err(Error::InvalidInput),
        };
        let points = shape.point_count(shape.default_order());
        let points = points.map_err(|_| Error::InvalidInput)?;
        let size = nodes.len() * self.num_per_node_coords_vel_level();
        let krm = if self.with_krm { size * size } else { 0 };
        let states = points * self.point_kinds.len();
        if self.elements.len() >= MAX_ELEMENTS
            || self.points + points > MAX_POINTS
            || self.krm_values + krm > MAX_KRM_VALUES
            || self.states + states > MAX_STATES
        {
            return Err(Error::InvalidInput);
        }
        let mut data = DataPerElement::new(points, nodes.len());
        data.nodes.copy_from_slice(nodes);
        self.elements.push(Some((shape, data)));
        self.orders.push((shape.default_order(), points));
        self.points += points;
        self.krm_values += krm;
        self.states += states;
        Ok(self.elements.len() - 1)
    }

    /// SetQuadratureOrder of one element; `None` restores the default. When
    /// the order changes, the points of the element start with new states,
    /// which take their offsets at the next [GenericModel::setup]. The class
    /// sizes the point data once (ChFEModel.h:262 and 292), so a higher
    /// order set after SetupInitial reads past their end; here they follow
    /// the order.
    pub fn set_quadrature_order(&mut self, id: usize, order: Option<usize>) -> Result<(), Error> {
        let element = self.elements.get_mut(id).and_then(Option::as_mut);
        let (shape, data) = element.ok_or(Error::InvalidInput)?;
        let order = order.unwrap_or(shape.default_order());
        let points = shape.point_count(order).map_err(|_| Error::InvalidInput)?;
        let (old, before) = self.orders[id];
        let total = self.points - before + points;
        let states =
            self.states - before * self.point_kinds.len() + points * self.point_kinds.len();
        if total > MAX_POINTS || states > MAX_STATES {
            return Err(Error::InvalidInput);
        }
        if order != old {
            // Empty before SetupInitial, and no point data at all after it
            // for a material without states.
            if let Some(first) = data.matpoints_data.first() {
                let new = first.iter().filter_map(|d| FieldData::new(d.kind()));
                data.matpoints_data = vec![new.collect(); points];
            }
        }
        self.orders[id] = (order, points);
        (self.points, self.states) = (total, states);
        Ok(())
    }

    /// GetField, to read or set the node data and the field offsets.
    pub fn node_field(&self, field: usize) -> Option<&NodeField> {
        self.fields.get(field)
    }

    pub fn node_data_mut(&mut self, field: usize, node: usize) -> Option<&mut FieldData> {
        self.fields.get_mut(field)?.node_data_mut(node)
    }

    /// ElementData and get_data_per_element.
    pub fn data_per_element(&self, id: usize) -> Option<&DataPerElement> {
        self.elements.get(id)?.as_ref().map(|(_, d)| d)
    }

    /// The states of the points of one element, to set them.
    pub fn point_states_mut(&mut self, id: usize, point: usize) -> Option<&mut [FieldData]> {
        let (_, data) = self.elements.get_mut(id)?.as_mut()?;
        data.matpoints_data.get_mut(point).map(Vec::as_mut_slice)
    }

    /// The point states in the order of the system vectors.
    pub fn point_states(&self) -> impl Iterator<Item = &FieldData> {
        let all = self.elements.iter().flatten();
        all.flat_map(|(_, d)| d.matpoints_data.iter().flatten())
    }

    fn free_mut(&mut self) -> impl Iterator<Item = &mut FieldData> {
        let all = self.elements.iter_mut().flatten();
        all.flat_map(|(_, d)| d.matpoints_data.iter_mut().flatten())
            .filter(|d| !d.is_fixed())
    }

    // The free point states with their local position and velocity offsets.
    fn free(&self) -> impl Iterator<Item = (usize, usize, &FieldData)> {
        self.point_states()
            .filter(|d| !d.is_fixed())
            .scan((0, 0), |(x, w), d| {
                let at = (*x, *w, d);
                *x += d.num_coords_pos_level();
                *w += d.num_coords_vel_level();
                Some(at)
            })
    }

    // The sizes of the free point states now, which the walks use; the
    // counts of the class are those of the last Setup.
    fn free_sizes(&self) -> (usize, usize) {
        self.free().last().map_or((0, 0), |(x, w, d)| {
            (x + d.num_coords_pos_level(), w + d.num_coords_vel_level())
        })
    }

    /// SetOffset_x and SetOffset_w of the model and of its fields.
    pub fn set_offsets(
        &mut self,
        x: usize,
        w: usize,
        fields: &[(usize, usize)],
    ) -> Result<(), Error> {
        if fields.len() != self.fields.len() {
            return Err(Error::WrongKind);
        }
        (self.offset_x, self.offset_w) = (x, w);
        for (f, &(x, w)) in self.fields.iter_mut().zip(fields) {
            f.set_offsets(x, w);
        }
        Ok(())
    }

    /// SetupInitial: InitialDataSetup, which sets the fields up and makes
    /// new states at the points of every element and new element data, then
    /// SetupInitial of the elements.
    pub fn setup_initial(&mut self) {
        for f in &mut self.fields {
            f.setup();
        }
        let states: Vec<FieldData> = {
            let kinds = self.point_kinds.iter();
            kinds.filter_map(|&k| FieldData::new(k)).collect()
        };
        let coords = self.num_per_node_coords_vel_level();
        let nodes = self.positions.len();
        for (element, &(_, points)) in self.elements.iter_mut().zip(&self.orders) {
            let Some((shape, data)) = element else {
                continue;
            };
            let points = if states.is_empty() { 0 } else { points };
            data.matpoints_data = vec![states.clone(); points];
            if self.with_krm {
                let size = data.nodes.len() * coords;
                let fields = 0..self.kinds.len();
                data.element_data = ElementData::Krm(KrmBlock {
                    variables: fields
                        .flat_map(|f| data.nodes.iter().map(move |n| f * nodes + n))
                        .collect(),
                    matrix: vec![0.; size * size],
                    has_kr: true,
                });
            }
            shape.setup_initial();
        }
    }

    /// Setup: the fields and the point states take their offsets in the
    /// system vectors, and the free point states are counted. A fixed state
    /// takes the offset of the next free one. Offsets stop at usize::MAX,
    /// which no vector holds.
    pub fn setup(&mut self) {
        for f in &mut self.fields {
            f.setup();
        }
        let (mut x, mut w) = (0, 0);
        for (_, data) in self.elements.iter_mut().flatten() {
            for d in data.matpoints_data.iter_mut().flatten() {
                d.set_offset_pos_level(self.offset_x.saturating_add(x));
                d.set_offset_vel_level(self.offset_w.saturating_add(w));
                if !d.is_fixed() {
                    x += d.num_coords_pos_level();
                    w += d.num_coords_vel_level();
                }
            }
        }
        (self.n_dofs, self.n_dofs_w) = (x, w);
    }

    /// GetNumCoordsPosLevel: the free coordinates at the points after the
    /// last [GenericModel::setup].
    pub fn num_coords_pos_level(&self) -> usize {
        self.n_dofs
    }

    /// GetNumCoordsVelLevel.
    pub fn num_coords_vel_level(&self) -> usize {
        self.n_dofs_w
    }

    /// Update: the time of the model, then Update of the elements.
    pub fn update(&mut self, time: f64) -> Result<(), Error> {
        if !time.is_finite() {
            return Err(Error::InvalidInput);
        }
        self.time = time;
        for (shape, _) in self.elements.iter_mut().flatten() {
            shape.update();
        }
        Ok(())
    }

    /// GetChTime.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// ForceToRest: nothing to do, as in the class; the states keep their
    /// speed.
    pub fn force_to_rest(&mut self) {}

    /// IntStateGather: the free point states; returns the time.
    pub fn int_state_gather(
        &self,
        off_x: usize,
        x: &mut [f64],
        off_v: usize,
        v: &mut [f64],
    ) -> Result<f64, Error> {
        let (nx, nw) = self.free_sizes();
        fits(off_x, nx, x.len())?;
        fits(off_v, nw, v.len())?;
        for (lx, lw, d) in self.free() {
            d.int_state_gather(off_x + lx, x, off_v + lw, v)?;
        }
        Ok(self.time)
    }

    /// IntStateScatter, then Update(time).
    pub fn int_state_scatter(
        &mut self,
        off_x: usize,
        x: &[f64],
        off_v: usize,
        v: &[f64],
        time: f64,
    ) -> Result<(), Error> {
        let (nx, nw) = self.free_sizes();
        fits(off_x, nx, x.len())?;
        fits(off_v, nw, v.len())?;
        self.update(time)?;
        let (mut lx, mut lw) = (off_x, off_v);
        for d in self.free_mut() {
            d.int_state_scatter(lx, x, lw, v)?;
            lx += d.num_coords_pos_level();
            lw += d.num_coords_vel_level();
        }
        Ok(())
    }

    /// IntStateGatherAcceleration.
    pub fn int_state_gather_acceleration(&self, off_a: usize, a: &mut [f64]) -> Result<(), Error> {
        fits(off_a, self.free_sizes().1, a.len())?;
        for (_, lw, d) in self.free() {
            d.int_state_gather_acceleration(off_a + lw, a)?;
        }
        Ok(())
    }

    /// IntStateScatterAcceleration.
    pub fn int_state_scatter_acceleration(&mut self, off_a: usize, a: &[f64]) -> Result<(), Error> {
        fits(off_a, self.free_sizes().1, a.len())?;
        let mut at = off_a;
        for d in self.free_mut() {
            d.int_state_scatter_acceleration(at, a)?;
            at += d.num_coords_vel_level();
        }
        Ok(())
    }

    /// IntStateIncrement: x_new = x + Dv.
    pub fn int_state_increment(
        &self,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Result<(), Error> {
        let (nx, nw) = self.free_sizes();
        fits(off_x, nx, x.len().min(x_new.len()))?;
        fits(off_v, nw, dv.len())?;
        for (lx, lw, d) in self.free() {
            d.int_state_increment(off_x + lx, x_new, x, off_v + lw, dv)?;
        }
        Ok(())
    }

    /// IntStateGetIncrement: Dv = x_new − x.
    pub fn int_state_get_increment(
        &self,
        off_x: usize,
        x_new: &[f64],
        x: &[f64],
        off_v: usize,
        dv: &mut [f64],
    ) -> Result<(), Error> {
        let (nx, nw) = self.free_sizes();
        fits(off_x, nx, x.len().min(x_new.len()))?;
        fits(off_v, nw, dv.len())?;
        for (lx, lw, d) in self.free() {
            d.int_state_get_increment(off_x + lx, x_new, x, off_v + lw, dv)?;
        }
        Ok(())
    }

    fn view(&self, id: usize) -> Option<ElementView<'_>> {
        let (shape, data) = self.elements.get(id)?.as_ref()?;
        Some(ElementView {
            id,
            shape,
            data,
            order: self.orders.get(id)?.0,
            fields: &self.fields,
        })
    }

    fn views(&self) -> impl Iterator<Item = ElementView<'_>> {
        (0..self.elements.len()).filter_map(|id| self.view(id))
    }

    fn element_size(&self, e: &ElementView) -> usize {
        e.data.nodes.len() * self.num_per_node_coords_vel_level()
    }

    fn matrix(&self, e: &ElementView, kf: f64, rf: f64, mf: f64) -> Result<Vec<f64>, Error> {
        let n = self.element_size(e);
        let mut h = vec![0.; n * n];
        let done = self.law.krm_matrices(e, &mut h, kf, rf, mf);
        if done && h.iter().all(|v| v.is_finite()) {
            Ok(h)
        } else {
            Err(Error::InvalidInput)
        }
    }

    // The local range and the offset of the free nodes of an element.
    fn free_nodes(
        &self,
        e: &ElementView,
        len: usize,
    ) -> Result<Vec<(std::ops::Range<usize>, usize)>, Error> {
        let (mut at, mut out) = (0, Vec::new());
        for d in e.walk() {
            let d = d.ok_or(Error::UnknownNode)?;
            let n = d.num_coords_vel_level();
            if !d.is_fixed() {
                let off = d.offset_vel_level().ok_or(Error::OutOfRange)?;
                fits(off, n, len)?;
                out.push((at..at + n, off));
            }
            at += n;
        }
        Ok(out)
    }

    // target += c local over the free nodes of every element, after all
    // elements have been evaluated.
    fn scatter_elements(
        &self,
        target: &mut [f64],
        c: f64,
        mut local: impl FnMut(
            &ElementView,
            &[(std::ops::Range<usize>, usize)],
        ) -> Result<Vec<f64>, Error>,
    ) -> Result<(), Error> {
        let mut sum = target.to_vec();
        for e in self.views() {
            let nodes = self.free_nodes(&e, target.len())?;
            let values = local(&e, &nodes)?;
            for (range, off) in nodes {
                for (t, v) in sum[off..].iter_mut().zip(&values[range]) {
                    *t += c * v;
                }
            }
        }
        target.copy_from_slice(&sum);
        Ok(())
    }

    /// IntLoadResidual_F: R += c F with the loads of the point states from
    /// `off` and the internal loads of the elements at their nodes.
    pub fn int_load_residual_f(&self, off: usize, r: &mut [f64], c: f64) -> Result<(), Error> {
        fits(off, self.free_sizes().1, r.len())?;
        self.scatter_elements(r, c, |e, _| {
            let mut fi = vec![0.; self.element_size(e)];
            if self.law.internal_loads(e, &mut fi) && fi.iter().all(|v| v.is_finite()) {
                Ok(fi)
            } else {
                Err(Error::InvalidInput)
            }
        })?;
        for (_, lw, d) in self.free() {
            d.int_load_residual_f(off + lw, r, c)?;
        }
        Ok(())
    }

    /// IntLoadResidual_Mv: R += c M w with the masses of the point states
    /// and the consistent mass matrices of the elements; fixed nodes count
    /// with w = 0.
    pub fn int_load_residual_mv(
        &self,
        off: usize,
        r: &mut [f64],
        w: &[f64],
        c: f64,
    ) -> Result<(), Error> {
        fits(off, self.free_sizes().1, r.len())?;
        if w.len() != r.len() {
            return Err(Error::WrongKind);
        }
        self.scatter_elements(r, c, |e, nodes| {
            let (n, m) = (self.element_size(e), self.matrix(e, 0., 0., 1.)?);
            let mut local = vec![0.; n];
            for (range, off) in nodes {
                local[range.clone()].copy_from_slice(&w[*off..off + range.len()]);
            }
            let rows = m.chunks(n);
            Ok(rows
                .map(|row| row.iter().zip(&local).map(|(m, w)| m * w).sum())
                .collect())
        })?;
        for (_, lw, d) in self.free() {
            d.int_load_residual_mv(off + lw, r, w, c)?;
        }
        Ok(())
    }

    /// ElementIntLoadLumpedMass_Md: the diagonal of the consistent mass
    /// matrix scaled to the sum of the whole matrix, and the error
    /// |sum of the matrix − sum of the diagonal|. An element whose diagonal
    /// sum is not positive is refused (the class asserts it, and divides by
    /// zero in a release build).
    pub fn element_lumped_mass(&self, id: usize) -> Result<(Vec<f64>, f64), Error> {
        let e = self.view(id).ok_or(Error::InvalidInput)?;
        let (n, m) = (self.element_size(&e), self.matrix(&e, 0., 0., 1.)?);
        let mut diagonal: Vec<f64> = m.iter().step_by(n + 1).copied().collect();
        let (total, sum): (f64, f64) = (m.iter().sum(), diagonal.iter().sum());
        if sum <= 0. {
            return Err(Error::InvalidInput);
        }
        let scale = total / sum;
        diagonal.iter_mut().for_each(|d| *d *= scale);
        Ok((diagonal, (total - sum).abs()))
    }

    /// IntLoadLumpedMass_Md: Md += c diag with the masses of the point
    /// states and the lumped masses of the elements; returns the summed
    /// lumping error.
    pub fn int_load_lumped_mass_md(
        &self,
        off: usize,
        md: &mut [f64],
        c: f64,
    ) -> Result<f64, Error> {
        fits(off, self.free_sizes().1, md.len())?;
        let mut error = 0.;
        self.scatter_elements(md, c, |e, _| {
            let (values, part) = self.element_lumped_mass(e.id)?;
            error += part;
            Ok(values)
        })?;
        for (_, lw, d) in self.free() {
            d.int_load_lumped_mass_md(off + lw, md, c)?;
        }
        Ok(error)
    }

    /// IntToDescriptor: v and R into the ChVariables of the free point
    /// states.
    pub fn int_to_descriptor(&mut self, off_v: usize, v: &[f64], r: &[f64]) -> Result<(), Error> {
        fits(off_v, self.free_sizes().1, v.len().min(r.len()))?;
        let mut at = off_v;
        for d in self.free_mut() {
            d.int_to_descriptor(at, v, r)?;
            at += d.num_coords_vel_level();
        }
        Ok(())
    }

    /// IntFromDescriptor: v from the ChVariables of the free point states.
    pub fn int_from_descriptor(&self, off_v: usize, v: &mut [f64]) -> Result<(), Error> {
        fits(off_v, self.free_sizes().1, v.len())?;
        for (_, lw, d) in self.free() {
            d.int_from_descriptor(off_v + lw, v)?;
        }
        Ok(())
    }

    /// LoadKRMMatrices: `kf` K + `rf` R + `mf` M into the block of every
    /// element that has one.
    pub fn load_krm_matrices(&mut self, kf: f64, rf: f64, mf: f64) -> Result<(), Error> {
        let with_block = |e: &ElementView| e.data.element_data.krm().is_some();
        let loaded = self
            .views()
            .filter(with_block)
            .map(|e| Ok((e.id, self.matrix(&e, kf, rf, mf)?)))
            .collect::<Result<Vec<_>, Error>>()?;
        for (id, matrix) in loaded {
            if let Some((_, data)) = &mut self.elements[id] {
                if let ElementData::Krm(block) = &mut data.element_data {
                    block.matrix = matrix;
                }
            }
        }
        Ok(())
    }
}

impl<L: ElementLaw> FieldModel for GenericModel<L> {
    fn field_kinds(&self) -> &[FieldKind] {
        &self.kinds
    }

    fn element_slots(&self) -> usize {
        self.elements.len()
    }

    fn element_at(&self, id: usize) -> Option<(&FieldElement, &[usize])> {
        let (shape, data) = self.elements.get(id)?.as_ref()?;
        Some((shape, &data.nodes))
    }

    fn quadrature_order(&self, id: usize) -> Option<usize> {
        self.elements.get(id)?.as_ref()?;
        self.orders.get(id).map(|o| o.0)
    }

    fn remove_element(&mut self, id: usize) -> bool {
        let coords = self.num_per_node_coords_vel_level();
        let Some((_, data)) = self.elements.get_mut(id).and_then(Option::take) else {
            return false;
        };
        let size = data.nodes.len() * coords;
        self.krm_values -= if self.with_krm { size * size } else { 0 };
        let points = self.orders[id].1;
        self.points -= points;
        self.states -= points * self.point_kinds.len();
        true
    }

    fn node_reference(&self, node: usize) -> Option<Vec3> {
        self.positions.get(node).copied()
    }

    fn point_states_at(&self, id: usize, point: usize) -> &[FieldData] {
        self.data_per_element(id)
            .and_then(|d| d.matpoints_data.get(point))
            .map_or(&[], Vec::as_slice)
    }

    fn model_nodes(&self) -> usize {
        self.positions.len()
    }

    fn node_data(&self, node: usize, field: usize) -> Option<FieldData> {
        self.fields.get(field)?.node_data(node).cloned()
    }
}
