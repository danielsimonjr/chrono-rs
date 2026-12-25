//! The per-node state of the multiphysics FEA framework: ChFieldData and
//! its subclasses (the state of one node in one field) and ChField (the
//! map from nodes to that state, with its gather and scatter into the
//! system vectors), and the ChNodeFEAfieldXYZ node.
//!
//! [FieldData] holds one `ChFieldDataGeneric<N>` (ChFieldDataScalar,
//! ChFieldDataVector, ChFieldDataTemperature, ChFieldDataElectricPotential)
//! or one ChFieldDataPos3D. [NodeField] holds the data of the nodes of one
//! field: ChFieldScalar, ChFieldVector, ChFieldTemperature,
//! ChFieldElectricPotential or ChFieldDisplacement3D. Nodes are named by
//! the index that the owner of the nodes gives them; the field keeps them
//! in the order of insertion, where the class keeps an unordered map keyed
//! by node pointer whose order changes from run to run. The system offsets
//! of each node follow that order, so a node gets the same state in both,
//! at other offsets.
//!
//! Each system vector operation checks every range before it writes, and
//! leaves the vectors and the field unchanged when one falls outside.
//!
//! Units are those of the field: m and m/s for a displacement field, K
//! and K/s for a temperature field (whose temperature is the velocity-level
//! state, as in ChFieldDataTemperature::T), V for an electric potential.

use crate::math::Vec3;

/// Most nodes of one field.
pub const MAX_FIELD_NODES: usize = 20_000;
/// Most states of the data of `ChFieldDataGeneric<N>`.
pub const MAX_GENERIC_STATES: usize = 16;

/// A rejected call; the field is unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// An offset or a vector length outside the system vectors.
    OutOfRange,
    /// A node that the field does not hold, or one that it holds already.
    UnknownNode,
    /// A call that the data type does not have, such as SetPos on a
    /// temperature, or a state vector of the wrong length.
    WrongKind,
    /// A nonfinite value, a generic size of 0 or above
    /// [MAX_GENERIC_STATES], or more than [MAX_FIELD_NODES] nodes.
    InvalidInput,
}

/// The data type of a field: the template argument of ChField.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldKind {
    /// ChFieldDataScalar: one state.
    Scalar,
    /// ChFieldDataVector: three states.
    Vector,
    /// ChFieldDataTemperature: one state, first order; the temperature is
    /// the velocity-level state T().
    Temperature,
    /// ChFieldDataElectricPotential: one state, first order; the potential
    /// is the velocity-level state V().
    ElectricPotential,
    /// ChFieldDataPos3D: position, velocity and acceleration of a node,
    /// with the mass of its ChVariablesNode.
    Displacement3D,
    /// `ChFieldDataGeneric<N>` with N states (1 to [MAX_GENERIC_STATES]).
    Generic(usize),
}

impl FieldKind {
    /// StaticGetNumCoordsPosLevel of the data type.
    pub fn num_coords_pos_level(self) -> usize {
        match self {
            Self::Scalar | Self::Temperature | Self::ElectricPotential => 1,
            Self::Vector | Self::Displacement3D => 3,
            Self::Generic(n) => n,
        }
    }

    /// StaticGetNumCoordsVelLevel of the data type: equal to the position
    /// level for every data type of the framework.
    pub fn num_coords_vel_level(self) -> usize {
        self.num_coords_pos_level()
    }

    /// IsFirstOrder of the data type: true for temperature and potential.
    pub fn is_first_order(self) -> bool {
        matches!(self, Self::Temperature | Self::ElectricPotential)
    }

    fn validate(self) -> Result<(), Error> {
        match self {
            Self::Generic(n) if n == 0 || n > MAX_GENERIC_STATES => Err(Error::InvalidInput),
            _ => Ok(()),
        }
    }
}

/// The state of one node in one field (ChFieldDataState and the classes
/// derived from it). All states start at zero and the node is free.
#[derive(Clone, Debug, PartialEq)]
pub struct FieldData {
    kind: FieldKind,
    state: Vec<f64>,
    state_dt: Vec<f64>,
    // The acceleration of ChFieldDataPos3D; empty for generic data.
    state_dtdt: Vec<f64>,
    load: Vec<f64>,
    fixed: bool,
    // The mass of the ChVariablesNode of ChFieldDataPos3D (zero at start);
    // the ChVariablesGeneric of the generic data has a zero mass matrix
    // that no call of the data reads.
    node_mass: f64,
    vpos: Vec3,
    offset_x: Option<usize>,
    offset_w: Option<usize>,
    // The state and force of the ChVariables of the node.
    variables_state: Vec<f64>,
    variables_force: Vec<f64>,
}

impl FieldData {
    /// The data of a node as constructed: ChFieldDataGeneric() or
    /// ChFieldDataPos3D(). None for a generic size of 0 or above
    /// [MAX_GENERIC_STATES].
    pub fn new(kind: FieldKind) -> Option<Self> {
        kind.validate().ok()?;
        let n = kind.num_coords_pos_level();
        let dtdt = if kind == FieldKind::Displacement3D {
            n
        } else {
            0
        };
        Some(Self {
            kind,
            state: vec![0.; n],
            state_dt: vec![0.; n],
            state_dtdt: vec![0.; dtdt],
            load: vec![0.; n],
            fixed: false,
            node_mass: 0.,
            vpos: Vec3::ZERO,
            offset_x: None,
            offset_w: None,
            variables_state: vec![0.; n],
            variables_force: vec![0.; n],
        })
    }

    pub fn kind(&self) -> FieldKind {
        self.kind
    }

    /// IsFirstOrder.
    pub fn is_first_order(&self) -> bool {
        self.kind.is_first_order()
    }

    /// State(): the position-level state (a dummy integral for the first
    /// order data).
    pub fn state(&self) -> &[f64] {
        &self.state
    }

    /// StateDt(): the velocity-level state.
    pub fn state_dt(&self) -> &[f64] {
        &self.state_dt
    }

    /// Load(): the load applied to the node.
    pub fn load(&self) -> &[f64] {
        &self.load
    }

    fn set(target: &mut [f64], values: &[f64]) -> Result<(), Error> {
        if values.len() != target.len() {
            return Err(Error::WrongKind);
        }
        if !values.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidInput);
        }
        target.copy_from_slice(values);
        Ok(())
    }

    /// Writes State(), as a write through its reference: unlike SetPos it
    /// leaves the collision position Vpos of ChFieldDataPos3D as it was.
    pub fn set_state(&mut self, values: &[f64]) -> Result<(), Error> {
        Self::set(&mut self.state, values)
    }

    /// Writes StateDt().
    pub fn set_state_dt(&mut self, values: &[f64]) -> Result<(), Error> {
        Self::set(&mut self.state_dt, values)
    }

    /// Writes Load().
    pub fn set_load(&mut self, values: &[f64]) -> Result<(), Error> {
        Self::set(&mut self.load, values)
    }

    /// SetFixed: a fixed node keeps its state out of the system vectors.
    pub fn set_fixed(&mut self, fixed: bool) {
        self.fixed = fixed;
    }

    /// IsFixed.
    pub fn is_fixed(&self) -> bool {
        self.fixed
    }

    /// GetNumCoordsPosLevel.
    pub fn num_coords_pos_level(&self) -> usize {
        self.kind.num_coords_pos_level()
    }

    /// GetNumCoordsVelLevel.
    pub fn num_coords_vel_level(&self) -> usize {
        self.kind.num_coords_vel_level()
    }

    /// DataGetOffsetPosLevel: None until a [NodeField::setup] (the class
    /// leaves the offset uninitialized until then).
    pub fn offset_pos_level(&self) -> Option<usize> {
        self.offset_x
    }

    /// DataGetOffsetVelLevel, as [FieldData::offset_pos_level].
    pub fn offset_vel_level(&self) -> Option<usize> {
        self.offset_w
    }

    /// DataSetOffsetPosLevel.
    pub fn set_offset_pos_level(&mut self, offset: usize) {
        self.offset_x = Some(offset);
    }

    /// DataSetOffsetVelLevel.
    pub fn set_offset_vel_level(&mut self, offset: usize) {
        self.offset_w = Some(offset);
    }

    fn vector(v: &[f64]) -> Option<Vec3> {
        (v.len() == 3).then(|| Vec3::new(v[0], v[1], v[2]))
    }

    fn pos3d(&self) -> Result<(), Error> {
        if self.kind == FieldKind::Displacement3D {
            Ok(())
        } else {
            Err(Error::WrongKind)
        }
    }

    fn set3(&mut self, which: usize, v: Vec3) -> Result<(), Error> {
        self.pos3d()?;
        let target = match which {
            0 => &mut self.state,
            1 => &mut self.state_dt,
            2 => &mut self.state_dtdt,
            _ => &mut self.load,
        };
        Self::set(target, &[v.x, v.y, v.z])
    }

    /// GetPos of ChFieldDataPos3D, in m; None for other data.
    pub fn pos(&self) -> Option<Vec3> {
        self.pos3d().ok().and(Self::vector(&self.state))
    }

    /// SetPos of ChFieldDataPos3D: the position and the collision
    /// position Vpos.
    pub fn set_pos(&mut self, pos: Vec3) -> Result<(), Error> {
        self.set3(0, pos)?;
        self.vpos = pos;
        Ok(())
    }

    /// GetPosDt of ChFieldDataPos3D, in m/s.
    pub fn pos_dt(&self) -> Option<Vec3> {
        self.pos3d().ok().and(Self::vector(&self.state_dt))
    }

    /// SetPosDt of ChFieldDataPos3D.
    pub fn set_pos_dt(&mut self, v: Vec3) -> Result<(), Error> {
        self.set3(1, v)
    }

    /// GetPosDt2 of ChFieldDataPos3D, in m/s².
    pub fn pos_dt2(&self) -> Option<Vec3> {
        self.pos3d().ok().and(Self::vector(&self.state_dtdt))
    }

    /// SetPosDt2 of ChFieldDataPos3D.
    pub fn set_pos_dt2(&mut self, a: Vec3) -> Result<(), Error> {
        self.set3(2, a)
    }

    /// GetLoad of ChFieldDataPos3D, in N.
    pub fn load3(&self) -> Option<Vec3> {
        self.pos3d().ok().and(Self::vector(&self.load))
    }

    /// SetLoad of ChFieldDataPos3D.
    pub fn set_load3(&mut self, f: Vec3) -> Result<(), Error> {
        self.set3(3, f)
    }

    /// Vpos of ChFieldDataPos3D: the position for triangle collisions, set
    /// by SetPos and by the scatter.
    pub fn vpos(&self) -> Option<Vec3> {
        self.pos3d().ok().map(|_| self.vpos)
    }

    /// The mass of the ChVariablesNode of ChFieldDataPos3D, in kg.
    pub fn node_mass(&self) -> Option<f64> {
        self.pos3d().ok().map(|_| self.node_mass)
    }

    /// SetNodeMass of the ChVariablesNode of ChFieldDataPos3D (finite).
    pub fn set_node_mass(&mut self, mass: f64) -> Result<(), Error> {
        self.pos3d()?;
        if !mass.is_finite() {
            return Err(Error::InvalidInput);
        }
        self.node_mass = mass;
        Ok(())
    }

    /// T() of ChFieldDataTemperature, in K: the velocity-level state.
    pub fn temperature(&self) -> Option<f64> {
        (self.kind == FieldKind::Temperature).then(|| self.state_dt[0])
    }

    /// V() of ChFieldDataElectricPotential, in V: the velocity-level state.
    pub fn potential(&self) -> Option<f64> {
        (self.kind == FieldKind::ElectricPotential).then(|| self.state_dt[0])
    }

    /// _dummy_() of the first order data: the position-level state, the
    /// time integral of T() or V().
    pub fn dummy(&self) -> Option<f64> {
        self.is_first_order().then(|| self.state[0])
    }

    /// GetVariable: the state (q) and the force (F) of the ChVariables of
    /// the node, as written by [FieldData::int_to_descriptor].
    pub fn variables(&self) -> (&[f64], &[f64]) {
        (&self.variables_state, &self.variables_force)
    }

    /// Writes the state q of the ChVariables, as a solver does.
    pub fn set_variables_state(&mut self, q: &[f64]) -> Result<(), Error> {
        Self::set(&mut self.variables_state, q)
    }

    fn range(offset: usize, n: usize, len: usize) -> Result<std::ops::Range<usize>, Error> {
        match offset.checked_add(n) {
            Some(end) if end <= len => Ok(offset..end),
            _ => Err(Error::OutOfRange),
        }
    }

    /// DataIntStateGather: x[off_x..] = State(), v[off_v..] = StateDt().
    pub fn int_state_gather(
        &self,
        off_x: usize,
        x: &mut [f64],
        off_v: usize,
        v: &mut [f64],
    ) -> Result<(), Error> {
        let (rx, rv) = (
            Self::range(off_x, self.state.len(), x.len())?,
            Self::range(off_v, self.state_dt.len(), v.len())?,
        );
        x[rx].copy_from_slice(&self.state);
        v[rv].copy_from_slice(&self.state_dt);
        Ok(())
    }

    /// DataIntStateScatter: the reverse of the gather; ChFieldDataPos3D
    /// also sets Vpos.
    pub fn int_state_scatter(
        &mut self,
        off_x: usize,
        x: &[f64],
        off_v: usize,
        v: &[f64],
    ) -> Result<(), Error> {
        let (rx, rv) = (
            Self::range(off_x, self.state.len(), x.len())?,
            Self::range(off_v, self.state_dt.len(), v.len())?,
        );
        self.state.copy_from_slice(&x[rx]);
        self.state_dt.copy_from_slice(&v[rv]);
        if self.kind == FieldKind::Displacement3D {
            self.vpos = Vec3::new(self.state[0], self.state[1], self.state[2]);
        }
        Ok(())
    }

    /// DataIntStateGatherAcceleration: the acceleration of
    /// ChFieldDataPos3D; generic data write nothing.
    pub fn int_state_gather_acceleration(&self, off_a: usize, a: &mut [f64]) -> Result<(), Error> {
        let r = Self::range(off_a, self.state_dtdt.len(), a.len())?;
        a[r].copy_from_slice(&self.state_dtdt);
        Ok(())
    }

    /// DataIntStateScatterAcceleration: the reverse; generic data read
    /// nothing.
    pub fn int_state_scatter_acceleration(&mut self, off_a: usize, a: &[f64]) -> Result<(), Error> {
        let r = Self::range(off_a, self.state_dtdt.len(), a.len())?;
        self.state_dtdt.copy_from_slice(&a[r]);
        Ok(())
    }

    /// DataIntStateIncrement: x_new = x + Dv over the coordinates of the
    /// node.
    pub fn int_state_increment(
        &self,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Result<(), Error> {
        let n = self.num_coords_pos_level();
        let rx = Self::range(off_x, n, x.len().min(x_new.len()))?;
        let rv = Self::range(off_v, n, dv.len())?;
        for (i, j) in rx.zip(rv) {
            x_new[i] = x[i] + dv[j];
        }
        Ok(())
    }

    /// DataIntStateGetIncrement: Dv = x_new − x over the coordinates of the
    /// node.
    pub fn int_state_get_increment(
        &self,
        off_x: usize,
        x_new: &[f64],
        x: &[f64],
        off_v: usize,
        dv: &mut [f64],
    ) -> Result<(), Error> {
        let n = self.num_coords_pos_level();
        let rx = Self::range(off_x, n, x.len().min(x_new.len()))?;
        let rv = Self::range(off_v, n, dv.len())?;
        for (i, j) in rx.zip(rv) {
            dv[j] = x_new[i] - x[i];
        }
        Ok(())
    }

    /// DataIntLoadResidual_F: R += c Load().
    pub fn int_load_residual_f(&self, off: usize, r: &mut [f64], c: f64) -> Result<(), Error> {
        let range = Self::range(off, self.load.len(), r.len())?;
        for (ri, f) in r[range].iter_mut().zip(&self.load) {
            *ri += c * f;
        }
        Ok(())
    }

    /// DataIntLoadResidual_Mv: R += c m w for ChFieldDataPos3D; generic
    /// data add nothing.
    pub fn int_load_residual_mv(
        &self,
        off: usize,
        r: &mut [f64],
        w: &[f64],
        c: f64,
    ) -> Result<(), Error> {
        if self.kind != FieldKind::Displacement3D {
            return Ok(());
        }
        let range = Self::range(off, 3, r.len().min(w.len()))?;
        for i in range {
            r[i] += c * self.node_mass * w[i];
        }
        Ok(())
    }

    /// DataIntLoadLumpedMass_Md: Md += c m for ChFieldDataPos3D; generic
    /// data add nothing. Lumping adds no error.
    pub fn int_load_lumped_mass_md(&self, off: usize, md: &mut [f64], c: f64) -> Result<(), Error> {
        if self.kind != FieldKind::Displacement3D {
            return Ok(());
        }
        let range = Self::range(off, 3, md.len())?;
        for m in &mut md[range] {
            *m += c * self.node_mass;
        }
        Ok(())
    }

    /// DataIntToDescriptor: the ChVariables take v as state and R as force.
    pub fn int_to_descriptor(&mut self, off_v: usize, v: &[f64], r: &[f64]) -> Result<(), Error> {
        let n = self.num_coords_vel_level();
        let range = Self::range(off_v, n, v.len().min(r.len()))?;
        self.variables_state.copy_from_slice(&v[range.clone()]);
        self.variables_force.copy_from_slice(&r[range]);
        Ok(())
    }

    /// DataIntFromDescriptor: v takes the state of the ChVariables.
    pub fn int_from_descriptor(&self, off_v: usize, v: &mut [f64]) -> Result<(), Error> {
        let range = Self::range(off_v, self.variables_state.len(), v.len())?;
        v[range].copy_from_slice(&self.variables_state);
        Ok(())
    }
}

/// The offsets of the free entries among nodes with `coords` coordinates
/// each, in order, and the free coordinate count: the layout of the system
/// vectors that [NodeField::setup] gives and that the field models use.
pub fn free_offsets(
    fixed: impl IntoIterator<Item = bool>,
    coords: usize,
) -> (Vec<Option<usize>>, usize) {
    let mut size = 0;
    let offsets = fixed
        .into_iter()
        .map(|fixed| {
            (!fixed).then(|| {
                size += coords;
                size - coords
            })
        })
        .collect();
    (offsets, size)
}

/// ChNodeFEAfieldXYZ: a node that holds only its reference position, in m.
/// Its state lives in the [FieldData] of each field that holds it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FieldNode {
    reference: Vec3,
}

impl FieldNode {
    /// A node at its reference position (VNULL by default).
    pub fn new(reference: Vec3) -> Self {
        Self { reference }
    }

    /// The copy of the compiled copy constructor, whose empty body leaves
    /// the reference position at zero (ChNodeFEAfieldXYZ.h:38). Clone
    /// copies the position.
    pub fn compiled_copy(&self) -> Self {
        Self::default()
    }

    /// GetReferencePos.
    pub fn reference_pos(&self) -> Vec3 {
        self.reference
    }

    /// SetReferencePos.
    pub fn set_reference_pos(&mut self, reference: Vec3) {
        self.reference = reference;
    }

    /// Relax: does nothing, the node has no state of its own.
    pub fn relax(&mut self) {}

    /// ForceToRest: does nothing, the node has no state of its own.
    pub fn force_to_rest(&mut self) {}

    /// SetFixed: does nothing; a node is fixed through the data of each
    /// field ([FieldData::set_fixed]).
    pub fn set_fixed(&mut self, _fixed: bool) {}

    /// IsFixed: always false.
    pub fn is_fixed(&self) -> bool {
        false
    }

    /// GetNumCoordsPosLevel: always zero.
    pub fn num_coords_pos_level(&self) -> usize {
        0
    }

    /// SupportsCheckpoint: true.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }
}

/// ChField: the data of the nodes of one field, with their system offsets.
#[derive(Clone, Debug, PartialEq)]
pub struct NodeField {
    kind: FieldKind,
    nodes: Vec<(usize, FieldData)>,
    n_dofs: usize,
    n_dofs_w: usize,
    offset_x: usize,
    offset_w: usize,
    time: f64,
}

impl NodeField {
    /// An empty field of one data type (ChFieldScalar, ChFieldVector,
    /// ChFieldTemperature, ChFieldElectricPotential, ChFieldDisplacement3D
    /// or `ChField<ChFieldDataGeneric<N>>`); None for a bad generic size.
    pub fn new(kind: FieldKind) -> Option<Self> {
        kind.validate().ok()?;
        Some(Self {
            kind,
            nodes: Vec::new(),
            n_dofs: 0,
            n_dofs_w: 0,
            offset_x: 0,
            offset_w: 0,
            time: 0.,
        })
    }

    pub fn kind(&self) -> FieldKind {
        self.kind
    }

    fn index(&self, node: usize) -> Option<usize> {
        self.nodes.iter().position(|(n, _)| *n == node)
    }

    /// AddNode: the node with fresh data. A node already held keeps its
    /// data, as the class.
    pub fn add_node(&mut self, node: usize) -> Result<(), Error> {
        if self.index(node).is_some() {
            return Ok(());
        }
        if self.nodes.len() >= MAX_FIELD_NODES {
            return Err(Error::InvalidInput);
        }
        let data = FieldData::new(self.kind).ok_or(Error::InvalidInput)?;
        self.nodes.push((node, data));
        Ok(())
    }

    /// AddNode of ChFieldDisplacement3D with a ChNodeFEAfieldXYZ: a new
    /// node starts at its reference position. Other fields add the node as
    /// [NodeField::add_node] does.
    pub fn add_field_node(&mut self, node: usize, xyz: &FieldNode) -> Result<(), Error> {
        let reference = xyz.reference_pos();
        if !reference.is_finite() {
            return Err(Error::InvalidInput);
        }
        let exists = self.index(node).is_some();
        self.add_node(node)?;
        if self.kind == FieldKind::Displacement3D && !exists {
            if let Some(data) = self.node_data_mut(node) {
                data.set_pos(reference)?;
            }
        }
        Ok(())
    }

    /// RemoveNode; false when the field did not hold the node.
    pub fn remove_node(&mut self, node: usize) -> bool {
        match self.index(node) {
            Some(i) => {
                self.nodes.remove(i);
                true
            }
            None => false,
        }
    }

    /// IsNodeAdded.
    pub fn is_node_added(&self, node: usize) -> bool {
        self.index(node).is_some()
    }

    /// GetNodeDataPointer and NodeData; None for a node that the field
    /// does not hold, where the class inserts it.
    pub fn node_data(&self, node: usize) -> Option<&FieldData> {
        self.index(node).map(|i| &self.nodes[i].1)
    }

    /// The data of a node to change, as [NodeField::node_data].
    pub fn node_data_mut(&mut self, node: usize) -> Option<&mut FieldData> {
        let i = self.index(node)?;
        Some(&mut self.nodes[i].1)
    }

    /// GetNumNodes.
    pub fn num_nodes(&self) -> usize {
        self.nodes.len()
    }

    /// GetNumFieldCoordsPosLevel: the coordinates of one node.
    pub fn num_field_coords_pos_level(&self) -> usize {
        self.kind.num_coords_pos_level()
    }

    /// GetNumFieldCoordsVelLevel: the coordinates of one node.
    pub fn num_field_coords_vel_level(&self) -> usize {
        self.kind.num_coords_vel_level()
    }

    /// CreateIteratorOnNodes and its IteratorOnNodes (get, next, is_end):
    /// the nodes with their data, in insertion order. GetNodeDataMap is
    /// the same sequence.
    pub fn iter(&self) -> impl Iterator<Item = (usize, &FieldData)> {
        self.nodes.iter().map(|(n, d)| (*n, d))
    }

    /// The nodes with their data to change, in insertion order.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (usize, &mut FieldData)> {
        self.nodes.iter_mut().map(|(n, d)| (*n, d))
    }

    /// IsFirstOrderField.
    pub fn is_first_order_field(&self) -> bool {
        self.kind.is_first_order()
    }

    /// GetOffset_x and GetOffset_w of the ChPhysicsItem.
    pub fn offsets(&self) -> (usize, usize) {
        (self.offset_x, self.offset_w)
    }

    /// SetOffset_x and SetOffset_w of the ChPhysicsItem, which the system
    /// sets before [NodeField::setup].
    pub fn set_offsets(&mut self, offset_x: usize, offset_w: usize) {
        self.offset_x = offset_x;
        self.offset_w = offset_w;
    }

    /// Setup: the offset of each node and the coordinate counts. A fixed
    /// node gets the offset of the next free node and adds no coordinates.
    /// Offsets stop at usize::MAX, which no vector holds.
    pub fn setup(&mut self) {
        let (mut n, mut w) = (0, 0);
        let (ox, ow) = (self.offset_x, self.offset_w);
        for (_, data) in &mut self.nodes {
            data.set_offset_pos_level(ox.saturating_add(n));
            data.set_offset_vel_level(ow.saturating_add(w));
            if !data.is_fixed() {
                n += data.num_coords_pos_level();
                w += data.num_coords_vel_level();
            }
        }
        self.n_dofs = n;
        self.n_dofs_w = w;
    }

    /// Update: stores the time, as ChPhysicsItem::Update.
    pub fn update(&mut self, time: f64) {
        self.time = time;
    }

    /// GetChTime: the time of the last update or scatter, in s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// ForceToRest: does nothing, as the class.
    pub fn force_to_rest(&mut self) {}

    /// GetNumCoordsPosLevel: the free coordinates after the last setup.
    pub fn num_coords_pos_level(&self) -> usize {
        self.n_dofs
    }

    /// GetNumCoordsVelLevel: the free coordinates after the last setup.
    pub fn num_coords_vel_level(&self) -> usize {
        self.n_dofs_w
    }

    // Each free node with its local offsets, position and velocity level.
    fn free(&self) -> impl Iterator<Item = (usize, usize, &FieldData)> {
        let (px, pw) = (
            self.num_field_coords_pos_level(),
            self.num_field_coords_vel_level(),
        );
        self.nodes
            .iter()
            .filter(|(_, d)| !d.is_fixed())
            .enumerate()
            .map(move |(i, (_, d))| (i * px, i * pw, d))
    }

    // The coordinates of all free nodes fit from `off` in a vector of
    // `len` values.
    fn fits(&self, off: usize, coords: usize, len: usize) -> Result<(), Error> {
        let (_, size) = free_offsets(self.nodes.iter().map(|(_, d)| d.is_fixed()), coords);
        FieldData::range(off, size, len).map(|_| ())
    }

    /// IntStateGather: the states of the free nodes from off_x and off_v;
    /// returns the time of the field.
    pub fn int_state_gather(
        &self,
        off_x: usize,
        x: &mut [f64],
        off_v: usize,
        v: &mut [f64],
    ) -> Result<f64, Error> {
        self.fits(off_x, self.num_field_coords_pos_level(), x.len())?;
        self.fits(off_v, self.num_field_coords_vel_level(), v.len())?;
        for (lx, lv, d) in self.free() {
            d.int_state_gather(off_x + lx, x, off_v + lv, v)?;
        }
        Ok(self.time)
    }

    /// IntStateScatter: the states of the free nodes, then Update(time).
    pub fn int_state_scatter(
        &mut self,
        off_x: usize,
        x: &[f64],
        off_v: usize,
        v: &[f64],
        time: f64,
    ) -> Result<(), Error> {
        self.fits(off_x, self.num_field_coords_pos_level(), x.len())?;
        self.fits(off_v, self.num_field_coords_vel_level(), v.len())?;
        let (px, pw) = (
            self.num_field_coords_pos_level(),
            self.num_field_coords_vel_level(),
        );
        for (i, (_, d)) in self
            .nodes
            .iter_mut()
            .filter(|(_, d)| !d.is_fixed())
            .enumerate()
        {
            d.int_state_scatter(off_x + i * px, x, off_v + i * pw, v)?;
        }
        self.update(time);
        Ok(())
    }

    /// IntStateGatherAcceleration.
    pub fn int_state_gather_acceleration(&self, off_a: usize, a: &mut [f64]) -> Result<(), Error> {
        self.fits(off_a, self.num_field_coords_vel_level(), a.len())?;
        for (_, lv, d) in self.free() {
            d.int_state_gather_acceleration(off_a + lv, a)?;
        }
        Ok(())
    }

    /// IntStateScatterAcceleration.
    pub fn int_state_scatter_acceleration(&mut self, off_a: usize, a: &[f64]) -> Result<(), Error> {
        self.fits(off_a, self.num_field_coords_vel_level(), a.len())?;
        let pw = self.num_field_coords_vel_level();
        for (i, (_, d)) in self
            .nodes
            .iter_mut()
            .filter(|(_, d)| !d.is_fixed())
            .enumerate()
        {
            d.int_state_scatter_acceleration(off_a + i * pw, a)?;
        }
        Ok(())
    }

    /// IntStateIncrement: x_new = x + Dv over the free nodes.
    pub fn int_state_increment(
        &self,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Result<(), Error> {
        self.fits(
            off_x,
            self.num_field_coords_pos_level(),
            x.len().min(x_new.len()),
        )?;
        self.fits(off_v, self.num_field_coords_vel_level(), dv.len())?;
        for (lx, lv, d) in self.free() {
            d.int_state_increment(off_x + lx, x_new, x, off_v + lv, dv)?;
        }
        Ok(())
    }

    /// IntStateGetIncrement: Dv = x_new − x over the free nodes.
    pub fn int_state_get_increment(
        &self,
        off_x: usize,
        x_new: &[f64],
        x: &[f64],
        off_v: usize,
        dv: &mut [f64],
    ) -> Result<(), Error> {
        self.fits(
            off_x,
            self.num_field_coords_pos_level(),
            x.len().min(x_new.len()),
        )?;
        self.fits(off_v, self.num_field_coords_vel_level(), dv.len())?;
        for (lx, lv, d) in self.free() {
            d.int_state_get_increment(off_x + lx, x_new, x, off_v + lv, dv)?;
        }
        Ok(())
    }

    /// IntLoadResidual_F: R += c F over the free nodes.
    pub fn int_load_residual_f(&self, off: usize, r: &mut [f64], c: f64) -> Result<(), Error> {
        self.fits(off, self.num_field_coords_vel_level(), r.len())?;
        for (_, lv, d) in self.free() {
            d.int_load_residual_f(off + lv, r, c)?;
        }
        Ok(())
    }

    /// IntLoadResidual_Mv: R += c M w over the free nodes.
    pub fn int_load_residual_mv(
        &self,
        off: usize,
        r: &mut [f64],
        w: &[f64],
        c: f64,
    ) -> Result<(), Error> {
        self.fits(off, self.num_field_coords_vel_level(), r.len().min(w.len()))?;
        for (_, lv, d) in self.free() {
            d.int_load_residual_mv(off + lv, r, w, c)?;
        }
        Ok(())
    }

    /// IntLoadLumpedMass_Md: Md += c diag(M) over the free nodes; returns
    /// the lumping error, zero for these diagonal masses.
    pub fn int_load_lumped_mass_md(
        &self,
        off: usize,
        md: &mut [f64],
        c: f64,
    ) -> Result<f64, Error> {
        self.fits(off, self.num_field_coords_vel_level(), md.len())?;
        for (_, lv, d) in self.free() {
            d.int_load_lumped_mass_md(off + lv, md, c)?;
        }
        Ok(0.)
    }

    /// IntToDescriptor: v and R into the ChVariables of the free nodes.
    pub fn int_to_descriptor(&mut self, off_v: usize, v: &[f64], r: &[f64]) -> Result<(), Error> {
        self.fits(
            off_v,
            self.num_field_coords_vel_level(),
            v.len().min(r.len()),
        )?;
        let pw = self.num_field_coords_vel_level();
        for (i, (_, d)) in self
            .nodes
            .iter_mut()
            .filter(|(_, d)| !d.is_fixed())
            .enumerate()
        {
            d.int_to_descriptor(off_v + i * pw, v, r)?;
        }
        Ok(())
    }

    /// IntFromDescriptor: v from the ChVariables of the free nodes.
    pub fn int_from_descriptor(&self, off_v: usize, v: &mut [f64]) -> Result<(), Error> {
        self.fits(off_v, self.num_field_coords_vel_level(), v.len())?;
        for (_, lv, d) in self.free() {
            d.int_from_descriptor(off_v + lv, v)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
