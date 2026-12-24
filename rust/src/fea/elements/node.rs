// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChNodeFEAxyz`, `ChNodeFEAxyzD`, `ChNodeFEAxyzDD`, `ChNodeFEAxyzDDD`,
//! `ChNodeFEAxyzP` and `ChNodeFEAcurv`: one node type with the queries and
//! the state and solver hooks of the six C++ classes.
//!
//! A node holds blocks of coordinates. The position node has one block of
//! three (m), each slope adds a block of three (a dimensionless gradient),
//! the curvature node has three blocks (1/m) and the scalar field node one
//! coordinate (the field, for example a temperature in K). Each block keeps
//! its value, first and second time derivatives. The solver proxies are
//! [`Variables`]: a `ChVariablesNode` for the position block, a
//! `ChVariablesGenericDiagonalMass` of three for each slope, one of nine for
//! the curvature node and a `ChVariablesGeneric` of one for the field node.
//!
//! As in C++, the hooks of a slope block act only while that slope is free
//! (`IsSlopeNFixed` false), always at the offset of the block (3 per block),
//! and the position block always acts. The field node refuses the speed and
//! force updates of its proxy while it is fixed and has no acceleration.
//! Each hook checks that the vectors hold every entry it reads or writes
//! and returns `None` with the vectors and the node unchanged otherwise.

use crate::math::Vec3;
use crate::variables::{archive_number, Variables};
use crate::vehicle_json::Object;

const VECTOR: &str = "_version_N6chrono9ChVector3IdEE";
const NODE_BASE: &str = "_version_N6chrono10ChNodeBaseE";
const NODE_XYZ: &str = "_version_N6chrono9ChNodeXYZE";
// The longest archive text that a node reads.
const MAX_ARCHIVE: usize = 1 << 16;

/// The C++ class of a [`FeaNode`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeKind {
    /// `ChNodeFEAxyz`: a point.
    Xyz,
    /// `ChNodeFEAxyzD`: a point and one gradient.
    XyzD,
    /// `ChNodeFEAxyzDD`: a point and two gradients.
    XyzDD,
    /// `ChNodeFEAxyzDDD`: a point and three gradients.
    XyzDDD,
    /// `ChNodeFEAxyzP`: a point with one scalar field coordinate.
    XyzP,
    /// `ChNodeFEAcurv`: three second derivatives of the position vector.
    Curv,
}

/// The largest number of force accumulators of one node
/// (`ChNodeFEAxyz::AddAccumulator` refuses more).
pub const MAX_ACCUMULATORS: usize = 64;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Block {
    value: Vec3,
    dt: Vec3,
    dtdt: Vec3,
}

/// One FEA node. See the module documentation.
#[derive(Clone, Debug, PartialEq)]
pub struct FeaNode {
    kind: NodeKind,
    blocks: Vec<Block>,
    variables: Vec<Variables>,
    // ChNodeFEAxyz::X0 (m), or the position of a field node.
    x0: Vec3,
    // ChNodeFEAxyz::Force (N); the field node keeps its load F in x.
    force: Vec3,
    accumulators: Vec<Vec3>,
    dof_actual: usize,
    index: u32,
    offset_x: u32,
    offset_w: u32,
    total_mass: f64,
    compiled_quirks: bool,
}

fn finite(v: Vec3) -> Option<Vec3> {
    v.is_finite().then_some(v)
}

fn get3(s: &[f64], i: usize) -> Vec3 {
    Vec3::new(s[i], s[i + 1], s[i + 2])
}

fn put3(s: &mut [f64], i: usize, v: Vec3) {
    s[i] = v.x;
    s[i + 1] = v.y;
    s[i + 2] = v.z;
}

// Check that a vector holds entries `off..off + n`.
fn fits(s: &[f64], off: usize, n: usize) -> Option<()> {
    (off.checked_add(n)? <= s.len()).then_some(())
}

impl FeaNode {
    fn with_blocks(kind: NodeKind, values: &[Vec3]) -> Option<Self> {
        if !values.iter().all(|v| v.is_finite()) {
            return None;
        }
        let zero = |n: usize| {
            let mut v = Variables::diagonal(n).ok()?;
            v.set_mass(&vec![0.; n]).ok()?;
            Some(v)
        };
        let variables = match kind {
            NodeKind::XyzP => {
                let mut v = Variables::dense(1).ok()?;
                v.set_mass(&[0.]).ok()?;
                vec![v]
            }
            NodeKind::Curv => vec![zero(9)?],
            _ => {
                let mut node = Variables::node();
                node.set_node_mass(0.).ok()?;
                let mut list = vec![node];
                for _ in 1..values.len() {
                    list.push(zero(3)?);
                }
                list
            }
        };
        let blocks = values
            .iter()
            .map(|&value| Block {
                value,
                ..Block::default()
            })
            .collect();
        let mut node = Self {
            kind,
            blocks,
            variables,
            x0: values[0],
            force: Vec3::ZERO,
            accumulators: Vec::new(),
            dof_actual: 0,
            index: 0,
            offset_x: 0,
            offset_w: 0,
            total_mass: 0.,
            compiled_quirks: false,
        };
        if kind == NodeKind::Curv {
            node.x0 = Vec3::ZERO;
        }
        node.update_active_coords();
        Some(node)
    }

    /// `ChNodeFEAxyz(initial_pos)`: position in m, zero speed, mass and force.
    pub fn xyz(pos: Vec3) -> Option<Self> {
        Self::with_blocks(NodeKind::Xyz, &[pos])
    }
    /// `ChNodeFEAxyzD(initial_pos, initial_dir)`; C++ defaults to the X axis for the slope.
    pub fn xyz_d(pos: Vec3, dir: Vec3) -> Option<Self> {
        Self::with_blocks(NodeKind::XyzD, &[pos, dir])
    }
    /// `ChNodeFEAxyzDD(initial_pos, initial_dir, initial_curv)`; C++ defaults to X and zero.
    pub fn xyz_dd(pos: Vec3, dir: Vec3, curv: Vec3) -> Option<Self> {
        Self::with_blocks(NodeKind::XyzDD, &[pos, dir, curv])
    }
    /// `ChNodeFEAxyzDDD(initial_pos, initial_dir_u, initial_dir_v, initial_dir_w)`; C++ defaults to X, Y and Z.
    pub fn xyz_ddd(pos: Vec3, dir_u: Vec3, dir_v: Vec3, dir_w: Vec3) -> Option<Self> {
        Self::with_blocks(NodeKind::XyzDDD, &[pos, dir_u, dir_v, dir_w])
    }
    /// `ChNodeFEAxyzP(initial_pos)`: zero field, rate, load and mass.
    pub fn xyz_p(pos: Vec3) -> Option<Self> {
        let mut node = Self::with_blocks(NodeKind::XyzP, &[Vec3::ZERO])?;
        node.x0 = finite(pos)?;
        Some(node)
    }
    /// `ChNodeFEAcurv(rxx, ryy, rzz)`: the second derivatives of the position vector (1/m); C++ defaults to zero.
    pub fn curv(rxx: Vec3, ryy: Vec3, rzz: Vec3) -> Option<Self> {
        Self::with_blocks(NodeKind::Curv, &[rxx, ryy, rzz])
    }
    /// The node with the default constructor arguments of its C++ class.
    pub fn new(kind: NodeKind) -> Self {
        let z = Vec3::ZERO;
        match kind {
            NodeKind::Xyz => Self::xyz(z),
            NodeKind::XyzD => Self::xyz_d(z, Vec3::X),
            NodeKind::XyzDD => Self::xyz_dd(z, Vec3::X, z),
            NodeKind::XyzDDD => Self::xyz_ddd(z, Vec3::X, Vec3::Y, Vec3::Z),
            NodeKind::XyzP => Self::xyz_p(z),
            NodeKind::Curv => Self::curv(z, z, z),
        }
        .expect("finite defaults")
    }

    /// Whether the hooks reproduce the compiled C++ where it contradicts the other hooks (see
    /// [`Self::node_int_state_scatter_acceleration`]). Off by default.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }
    /// Choose the compiled C++ behaviour (true) or the consistent one (false, the default).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    pub fn kind(&self) -> NodeKind {
        self.kind
    }
    /// The number of coordinate blocks: 1 to 4 for the position nodes, 1 for the field node and 3 for the curvature node.
    pub fn num_blocks(&self) -> usize {
        self.blocks.len()
    }
    fn slopes(&self) -> bool {
        !matches!(self.kind, NodeKind::XyzP | NodeKind::Curv)
    }
    // Coordinates of one block.
    fn width(&self) -> usize {
        if self.kind == NodeKind::XyzP {
            1
        } else {
            3
        }
    }
    // The proxy of a block and the first coordinate of the block in it.
    fn proxy(&self, k: usize) -> (usize, usize) {
        match self.kind {
            NodeKind::Curv => (0, 3 * k),
            NodeKind::XyzP => (0, 0),
            _ => (k, 0),
        }
    }
    // The hooks of a block act: always for the position block and the
    // curvature node, while the slope is free for a slope block.
    fn active(&self, k: usize) -> bool {
        k == 0 || !self.slopes() || !self.variables[k].is_disabled()
    }
    // The blocks whose hooks act, in order.
    fn active_blocks(&self) -> Vec<usize> {
        (0..self.blocks.len()).filter(|&k| self.active(k)).collect()
    }
    // The number of entries that the hooks reach from the offset.
    fn reach(&self) -> usize {
        (0..self.blocks.len())
            .filter(|&k| self.active(k))
            .map(|k| (k + 1) * self.width())
            .max()
            .unwrap_or(0)
    }
    // The field node with its proxy disabled skips the proxy updates.
    fn proxy_locked(&self) -> bool {
        self.kind == NodeKind::XyzP && self.variables[0].is_disabled()
    }

    /// The value of block `k`: `GetPos` (k = 0), `GetSlope1` to `GetSlope3`, `GetCurvatureXX` to `GetCurvatureZZ`, or
    /// `GetFieldVal` in x for the field node.
    pub fn value(&self, k: usize) -> Option<Vec3> {
        self.blocks.get(k).map(|b| b.value)
    }
    /// `SetPos`, `SetSlope1` to `SetSlope3`, `SetCurvatureXX` to `SetCurvatureZZ`; the field node takes x as
    /// `SetFieldVal`. Refused for an absent block or a value that is not finite.
    pub fn set_value(&mut self, k: usize, v: Vec3) -> Option<()> {
        let v = finite(v)?;
        self.blocks.get_mut(k)?.value = v;
        Some(())
    }
    /// The first time derivative of block `k`: `GetPosDt`, `GetSlope1Dt`..., `GetCurvatureXX_dt`..., `GetFieldValDt`.
    pub fn rate(&self, k: usize) -> Option<Vec3> {
        self.blocks.get(k).map(|b| b.dt)
    }
    /// `SetPosDt`, `SetSlope1Dt`..., `SetCurvatureXX_dt`..., `SetFieldValDt` (x).
    pub fn set_rate(&mut self, k: usize, v: Vec3) -> Option<()> {
        let v = finite(v)?;
        self.blocks.get_mut(k)?.dt = v;
        Some(())
    }
    /// The second time derivative of block `k`: `GetPosDt2`, `GetSlope1Dt2`...; the field node has none.
    pub fn acceleration(&self, k: usize) -> Option<Vec3> {
        (self.kind != NodeKind::XyzP).then_some(())?;
        self.blocks.get(k).map(|b| b.dtdt)
    }
    /// `SetPosDt2`, `SetSlope1Dt2`...; refused for the field node.
    pub fn set_acceleration(&mut self, k: usize, v: Vec3) -> Option<()> {
        (self.kind != NodeKind::XyzP).then_some(())?;
        let v = finite(v)?;
        self.blocks.get_mut(k)?.dtdt = v;
        Some(())
    }
    /// `ChNodeFEAxyzP::GetFieldVal`.
    pub fn field_value(&self) -> f64 {
        self.blocks[0].value.x
    }
    /// `ChNodeFEAxyzP::SetFieldVal`; refused for the other kinds.
    pub fn set_field_value(&mut self, p: f64) -> Option<()> {
        (self.kind == NodeKind::XyzP && p.is_finite()).then(|| self.blocks[0].value.x = p)
    }
    /// `ChNodeFEAxyzP::GetFieldValDt`.
    pub fn field_rate(&self) -> f64 {
        self.blocks[0].dt.x
    }
    /// `ChNodeFEAxyzP::SetFieldValDt`; refused for the other kinds.
    pub fn set_field_rate(&mut self, p: f64) -> Option<()> {
        (self.kind == NodeKind::XyzP && p.is_finite()).then(|| self.blocks[0].dt.x = p)
    }
    /// `ChNodeFEAxyzP::GetLoad`: the applied term of the field equation.
    pub fn load(&self) -> f64 {
        self.force.x
    }
    /// `ChNodeFEAxyzP::SetLoad`; refused for the other kinds.
    pub fn set_load(&mut self, f: f64) -> Option<()> {
        (self.kind == NodeKind::XyzP && f.is_finite()).then(|| self.force.x = f)
    }

    /// `ChNodeFEAxyz::GetX0`, the reference position (m); `ChNodeFEAxyzP::GetPos` for the field node.
    pub fn x0(&self) -> Vec3 {
        self.x0
    }
    /// `ChNodeFEAxyz::SetX0`; `ChNodeFEAxyzP::SetPos`. Refused for the curvature node.
    pub fn set_x0(&mut self, v: Vec3) -> Option<()> {
        (self.kind != NodeKind::Curv).then_some(())?;
        self.x0 = finite(v)?;
        Some(())
    }
    /// `ChNodeFEAxyz::GetForce` (N, world axes).
    pub fn force(&self) -> Vec3 {
        if self.slopes() {
            self.force
        } else {
            Vec3::ZERO
        }
    }
    /// `ChNodeFEAxyz::SetForce`; refused for the field and curvature nodes.
    pub fn set_force(&mut self, f: Vec3) -> Option<()> {
        self.slopes().then_some(())?;
        self.force = finite(f)?;
        Some(())
    }

    /// `GetMass`: the point mass of a position node (kg) or the mass of the field node; `None` for the curvature node,
    /// whose masses are [`Self::block_mass`].
    pub fn mass(&self) -> Option<f64> {
        match self.kind {
            NodeKind::Curv => None,
            NodeKind::XyzP => Some(self.variables[0].mass()[0]),
            _ => self.variables[0].node_mass(),
        }
    }
    /// `SetMass`; the curvature node sets all nine diagonal masses. Refused for a mass that is not finite.
    pub fn set_mass(&mut self, m: f64) -> Option<()> {
        m.is_finite().then_some(())?;
        match self.kind {
            NodeKind::Curv => self.variables[0].set_mass(&[m; 9]).ok(),
            NodeKind::XyzP => self.variables[0].set_mass(&[m]).ok(),
            _ => self.variables[0].set_node_mass(m).ok(),
        }
    }
    /// The diagonal mass of block `k`: `GetMassDiagonalSlope1` to `GetMassDiagonalSlope3`, three entries of
    /// `ChNodeFEAcurv::GetMassDiagonal`, or the point mass three times for the position block.
    pub fn block_mass(&self, k: usize) -> Option<[f64; 3]> {
        (k < self.blocks.len() && self.kind != NodeKind::XyzP).then_some(())?;
        if k == 0 && self.slopes() {
            let m = self.mass()?;
            return Some([m; 3]);
        }
        let (p, i) = self.proxy(k);
        let m = self.variables[p].mass();
        Some([m[i], m[i + 1], m[i + 2]])
    }
    /// Write the diagonal mass of a slope block or of a curvature block. Refused for the position and field blocks.
    pub fn set_block_mass(&mut self, k: usize, m: [f64; 3]) -> Option<()> {
        let ok = k < self.blocks.len() && (self.kind == NodeKind::Curv || (self.slopes() && k > 0));
        (ok && m.iter().all(|x| x.is_finite())).then_some(())?;
        let (p, i) = self.proxy(k);
        let mut mass = self.variables[p].mass().to_vec();
        mass[i..i + 3].copy_from_slice(&m);
        self.variables[p].set_mass(&mass).ok()
    }
    /// The proxy of block `k`: `Variables` (k = 0), `VariablesSlope1` to `VariablesSlope3`. The curvature and field
    /// nodes have one proxy for all blocks.
    pub fn variables(&self, k: usize) -> Option<&Variables> {
        self.variables.get(k)
    }
    /// `ChNodeFEAbase::m_TotalMass`: the mass that the elements lump on the node (kg).
    pub fn total_mass(&self) -> f64 {
        self.total_mass
    }
    /// Write `m_TotalMass`. Refused when not finite.
    pub fn set_total_mass(&mut self, m: f64) -> Option<()> {
        m.is_finite().then(|| self.total_mass = m)
    }
    /// `ChNodeFEAbase::GetIndex`.
    pub fn index(&self) -> u32 {
        self.index
    }
    /// `ChNodeFEAbase::SetIndex`.
    pub fn set_index(&mut self, index: u32) {
        self.index = index;
    }
    /// `ChNodeBase::NodeGetOffsetPosLevel` and `NodeGetOffsetVelLevel`.
    pub fn offsets(&self) -> (u32, u32) {
        (self.offset_x, self.offset_w)
    }
    /// `ChNodeBase::NodeSetOffsetPosLevel` and `NodeSetOffsetVelLevel`.
    pub fn set_offsets(&mut self, offset_x: u32, offset_w: u32) {
        self.offset_x = offset_x;
        self.offset_w = offset_w;
    }

    /// `SupportsCheckpoint`: true for the position and curvature nodes, false for the field node (ChNodeFEAbase).
    pub fn supports_checkpoint(&self) -> bool {
        self.kind != NodeKind::XyzP
    }
    /// `SaveInternalState`: the values that a checkpoint stores beyond the state vectors. These classes store none
    /// (the ChNodeFEAbase hook writes nothing).
    pub fn save_internal_state(&self) -> Vec<f64> {
        Vec::new()
    }
    /// `LoadInternalState`: read what [`Self::save_internal_state`] wrote. Refused for any other length.
    pub fn load_internal_state(&mut self, values: &[f64]) -> Option<()> {
        values.is_empty().then_some(())
    }

    /// `SetFixed`: lock or free every proxy of the node, then count the active coordinates again.
    pub fn set_fixed(&mut self, fixed: bool) {
        for v in &mut self.variables {
            v.set_disabled(fixed);
        }
        self.update_active_coords();
    }
    /// `IsFixed`: every proxy is locked.
    pub fn is_fixed(&self) -> bool {
        self.variables.iter().all(Variables::is_disabled)
    }
    /// `SetSlope1Fixed` to `SetSlope3Fixed` (k = 1 to 3). Refused for the other blocks and kinds.
    pub fn set_block_fixed(&mut self, k: usize, fixed: bool) -> Option<()> {
        (self.slopes() && (1..self.blocks.len()).contains(&k)).then_some(())?;
        self.variables[k].set_disabled(fixed);
        self.update_active_coords();
        Some(())
    }
    /// `IsSlope1Fixed` to `IsSlope3Fixed`.
    pub fn is_block_fixed(&self, k: usize) -> Option<bool> {
        (self.slopes() && (1..self.blocks.len()).contains(&k))
            .then(|| self.variables[k].is_disabled())
    }
    /// `UpdateActiveCoords`: 0 for a fixed node, else 3 for each block up to the first fixed slope.
    pub fn update_active_coords(&mut self) {
        self.dof_actual = match self.kind {
            NodeKind::XyzP => 1,
            NodeKind::Curv => 9,
            NodeKind::Xyz => 3,
            _ if self.is_fixed() => 0,
            _ => {
                3 * (1
                    + (1..self.blocks.len())
                        .take_while(|&k| !self.variables[k].is_disabled())
                        .count())
            }
        };
    }
    /// `SetupInitial`: a free gradient frees the gradients before it (`ChNodeFEAxyzDD` and `ChNodeFEAxyzDDD`), then the
    /// active coordinates are counted again.
    pub fn setup_initial(&mut self) {
        if self.slopes() {
            for k in (2..self.blocks.len()).rev() {
                if !self.variables[k].is_disabled() {
                    self.variables[k - 1].set_disabled(false);
                }
            }
        }
        self.update_active_coords();
    }
    /// `Relax`: a position node takes its position as the reference and comes to rest; the field node and the
    /// curvature node reset their coordinates and rates to zero.
    pub fn relax(&mut self) {
        match self.kind {
            NodeKind::XyzP | NodeKind::Curv => {
                for b in &mut self.blocks {
                    *b = Block::default();
                }
            }
            _ => {
                self.x0 = self.blocks[0].value;
                self.force_to_rest();
            }
        }
    }
    /// `ForceToRest`: zero rates and accelerations of every block.
    pub fn force_to_rest(&mut self) {
        for b in &mut self.blocks {
            b.dt = Vec3::ZERO;
            b.dtdt = Vec3::ZERO;
        }
    }

    /// `GetNumCoordsPosLevel`: 3 per block, 1 for the field node.
    pub fn num_coords_pos_level(&self) -> usize {
        self.blocks.len() * self.width()
    }
    /// `GetNumCoordsVelLevel`: as the position level.
    pub fn num_coords_vel_level(&self) -> usize {
        self.num_coords_pos_level()
    }
    /// `GetNumCoordsPosLevelActive`: the coordinates up to the first fixed slope (`m_dof_actual`).
    pub fn num_coords_pos_level_active(&self) -> usize {
        self.dof_actual
    }
    /// `GetNumCoordsVelLevelActive`.
    pub fn num_coords_vel_level_active(&self) -> usize {
        self.dof_actual
    }
    /// `ChNodeBase::IsAllCoordsActive`: true for every FEA node class.
    pub fn is_all_coords_active(&self) -> bool {
        true
    }
    /// `GetLoadableNumCoordsPosLevel` of the loadable position nodes.
    pub fn loadable_num_coords_pos_level(&self) -> usize {
        self.dof_actual
    }
    /// `GetLoadableNumCoordsVelLevel`.
    pub fn loadable_num_coords_vel_level(&self) -> usize {
        self.dof_actual
    }
    /// `GetNumFieldCoords`.
    pub fn num_field_coords(&self) -> usize {
        self.dof_actual
    }
    /// `GetNumSubBlocks`: one.
    pub fn num_sub_blocks(&self) -> usize {
        1
    }
    /// `GetSubBlockOffset`: the offset of the node in the speed vector.
    pub fn sub_block_offset(&self, _block: usize) -> u32 {
        self.offset_w
    }
    /// `GetSubBlockSize`.
    pub fn sub_block_size(&self, _block: usize) -> usize {
        self.dof_actual
    }
    /// `IsSubBlockActive`: true.
    pub fn is_sub_block_active(&self, _block: usize) -> bool {
        true
    }
    /// `GetDensity` of a loadable node: one, so that a load integrates to the applied value.
    pub fn density(&self) -> f64 {
        1.
    }

    /// `NodeIntStateGather`: values into `x` and rates into `v` at the offsets.
    pub fn node_int_state_gather(
        &self,
        off_x: usize,
        x: &mut [f64],
        off_v: usize,
        v: &mut [f64],
    ) -> Option<()> {
        let n = self.reach();
        fits(x, off_x, n)?;
        fits(v, off_v, n)?;
        if self.kind == NodeKind::XyzP {
            x[off_x] = self.blocks[0].value.x;
            v[off_v] = self.blocks[0].dt.x;
            return Some(());
        }
        for (k, b) in self
            .blocks
            .iter()
            .enumerate()
            .filter(|&(k, _)| self.active(k))
        {
            put3(x, off_x + 3 * k, b.value);
            put3(v, off_v + 3 * k, b.dt);
        }
        Some(())
    }
    /// `NodeIntStateScatter`: values from `x` and rates from `v`. Refused for entries that are not finite.
    pub fn node_int_state_scatter(
        &mut self,
        off_x: usize,
        x: &[f64],
        off_v: usize,
        v: &[f64],
    ) -> Option<()> {
        let n = self.reach();
        fits(x, off_x, n)?;
        fits(v, off_v, n)?;
        let all = x[off_x..off_x + n].iter().chain(&v[off_v..off_v + n]);
        all.copied().all(f64::is_finite).then_some(())?;
        if self.kind == NodeKind::XyzP {
            self.blocks[0].value.x = x[off_x];
            self.blocks[0].dt.x = v[off_v];
            return Some(());
        }
        for k in self.active_blocks() {
            self.blocks[k].value = get3(x, off_x + 3 * k);
            self.blocks[k].dt = get3(v, off_v + 3 * k);
        }
        Some(())
    }
    /// `NodeIntStateGatherAcceleration`; nothing for the field node.
    pub fn node_int_state_gather_acceleration(&self, off_a: usize, a: &mut [f64]) -> Option<()> {
        if self.kind == NodeKind::XyzP {
            return Some(());
        }
        fits(a, off_a, self.reach())?;
        for (k, b) in self
            .blocks
            .iter()
            .enumerate()
            .filter(|&(k, _)| self.active(k))
        {
            put3(a, off_a + 3 * k, b.dtdt);
        }
        Some(())
    }
    /// `NodeIntStateScatterAcceleration`; nothing for the field node. With [`Self::set_compiled_quirks`] the third
    /// gradient of `ChNodeFEAxyzDDD` takes its acceleration also while it is fixed, as the compiled class does
    /// (ChNodeFEAxyzDDD.cpp:145 lacks the `IsSlope3Fixed` test of every other hook).
    pub fn node_int_state_scatter_acceleration(&mut self, off_a: usize, a: &[f64]) -> Option<()> {
        if self.kind == NodeKind::XyzP {
            return Some(());
        }
        let mut blocks = self.active_blocks();
        if self.compiled_quirks && self.kind == NodeKind::XyzDDD && !blocks.contains(&3) {
            blocks.push(3);
        }
        let n = blocks.iter().map(|k| 3 * (k + 1)).max().unwrap_or(0);
        fits(a, off_a, n)?;
        a[off_a..off_a + n]
            .iter()
            .all(|x| x.is_finite())
            .then_some(())?;
        for k in blocks {
            self.blocks[k].dtdt = get3(a, off_a + 3 * k);
        }
        Some(())
    }
    // The coordinate indices that the hooks of the active blocks reach.
    fn coords(&self) -> Vec<usize> {
        let w = self.width();
        (0..self.blocks.len())
            .filter(|&k| self.active(k))
            .flat_map(|k| k * w..(k + 1) * w)
            .collect()
    }
    /// `NodeIntStateIncrement`: `x_new = x + Dv` on the coordinates of the active blocks.
    pub fn node_int_state_increment(
        &self,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Option<()> {
        let n = self.reach();
        fits(x_new, off_x, n)?;
        fits(x, off_x, n)?;
        fits(dv, off_v, n)?;
        for i in self.coords() {
            x_new[off_x + i] = x[off_x + i] + dv[off_v + i];
        }
        Some(())
    }
    /// `NodeIntStateGetIncrement`: `Dv = x_new - x` on the coordinates of the active blocks.
    pub fn node_int_state_get_increment(
        &self,
        off_x: usize,
        x_new: &[f64],
        x: &[f64],
        off_v: usize,
        dv: &mut [f64],
    ) -> Option<()> {
        let n = self.reach();
        fits(x_new, off_x, n)?;
        fits(x, off_x, n)?;
        fits(dv, off_v, n)?;
        for i in self.coords() {
            dv[off_v + i] = x_new[off_x + i] - x[off_x + i];
        }
        Some(())
    }
    // The applied force of the position block: the force and the accumulators.
    fn applied(&self) -> Vec3 {
        self.accumulators.iter().fold(self.force, |f, &a| f + a)
    }
    /// `NodeIntLoadResidual_F`: `R += c F` with the force and each accumulator in turn on the position block, the
    /// load of the field node, nothing for the curvature node.
    pub fn node_int_load_residual_f(&self, off: usize, r: &mut [f64], c: f64) -> Option<()> {
        c.is_finite().then_some(())?;
        match self.kind {
            NodeKind::Curv => Some(()),
            NodeKind::XyzP => {
                fits(r, off, 1)?;
                r[off] += self.force.x * c;
                Some(())
            }
            _ => {
                fits(r, off, 3)?;
                // Eigen adds c F, then c times each accumulator.
                let mut add = |f: Vec3| put3(r, off, get3(r, off) + f * c);
                add(self.force);
                for &a in &self.accumulators {
                    add(a);
                }
                Some(())
            }
        }
    }
    /// `NodeIntLoadResidual_F_applied`: as [`Self::node_int_load_residual_f`] for these classes.
    pub fn node_int_load_residual_f_applied(
        &self,
        off: usize,
        r: &mut [f64],
        c: f64,
    ) -> Option<()> {
        self.node_int_load_residual_f(off, r, c)
    }
    // The diagonal mass of each coordinate that the mass hooks reach.
    fn masses(&self) -> Vec<(usize, f64)> {
        let w = self.width();
        let mut out = Vec::new();
        for k in self.active_blocks() {
            if self.kind == NodeKind::XyzP {
                out.push((0, self.variables[0].mass()[0]));
                continue;
            }
            let m = self.block_mass(k).unwrap_or([0.; 3]);
            out.extend((0..w).map(|i| (k * w + i, m[i])));
        }
        out
    }
    /// `NodeIntLoadResidual_Mv`: `R += c M w` with the diagonal mass of the active blocks.
    pub fn node_int_load_residual_mv(
        &self,
        off: usize,
        r: &mut [f64],
        w: &[f64],
        c: f64,
    ) -> Option<()> {
        let n = self.reach();
        fits(r, off, n)?;
        fits(w, off, n)?;
        for (i, m) in self.masses() {
            r[off + i] += c * m * w[off + i];
        }
        Some(())
    }
    /// `NodeIntLoadLumpedMass_Md`: `Md += c diag(M)`; the diagonal masses leave `error` unchanged.
    pub fn node_int_load_lumped_mass_md(
        &self,
        off: usize,
        md: &mut [f64],
        _error: &mut f64,
        c: f64,
    ) -> Option<()> {
        fits(md, off, self.reach())?;
        for (i, m) in self.masses() {
            md[off + i] += c * m;
        }
        Some(())
    }
    // The proxy entries of the coordinates of a block.
    fn proxy_read(&self, k: usize, force: bool) -> Vec3 {
        let (p, i) = self.proxy(k);
        let s = if force {
            self.variables[p].force()
        } else {
            self.variables[p].state()
        };
        if self.kind == NodeKind::XyzP {
            Vec3::new(s[0], 0., 0.)
        } else {
            get3(s, i)
        }
    }
    fn proxy_write(&mut self, k: usize, force: bool, value: Vec3) {
        let (p, i) = self.proxy(k);
        let var = &mut self.variables[p];
        let mut s = if force { var.force() } else { var.state() }.to_vec();
        if s.len() == 1 {
            s[0] = value.x;
        } else {
            put3(&mut s, i, value);
        }
        let done = if force {
            var.set_force(&s)
        } else {
            var.set_state(&s)
        };
        debug_assert!(done.is_ok());
    }
    /// `NodeIntToDescriptor`: the proxy state from `v` and the proxy force from `R` for the active blocks.
    pub fn node_int_to_descriptor(&mut self, off_v: usize, v: &[f64], r: &[f64]) -> Option<()> {
        let n = self.reach();
        fits(v, off_v, n)?;
        fits(r, off_v, n)?;
        let all = v[off_v..off_v + n].iter().chain(&r[off_v..off_v + n]);
        all.copied().all(f64::is_finite).then_some(())?;
        let w = self.width();
        for k in self.active_blocks() {
            let read = |s: &[f64]| {
                if w == 1 {
                    Vec3::new(s[off_v], 0., 0.)
                } else {
                    get3(s, off_v + 3 * k)
                }
            };
            let (sv, sr) = (read(v), read(r));
            self.proxy_write(k, false, sv);
            self.proxy_write(k, true, sr);
        }
        Some(())
    }
    /// `NodeIntFromDescriptor`: the proxy state into `v` for the active blocks.
    pub fn node_int_from_descriptor(&self, off_v: usize, v: &mut [f64]) -> Option<()> {
        fits(v, off_v, self.reach())?;
        for k in self.active_blocks() {
            let s = self.proxy_read(k, false);
            if self.width() == 1 {
                v[off_v] = s.x;
            } else {
                put3(v, off_v + 3 * k, s);
            }
        }
        Some(())
    }
    // The proxies of the active blocks in order, each once.
    fn active_proxies(&self) -> Vec<&Variables> {
        if !self.slopes() {
            return vec![&self.variables[0]];
        }
        (0..self.blocks.len())
            .filter(|&k| self.active(k))
            .map(|k| &self.variables[k])
            .collect()
    }
    /// `InjectVariables`: the proxies that the node inserts in a `ChSystemDescriptor`, in order.
    pub fn inject_variables(&self) -> Vec<&Variables> {
        self.active_proxies()
    }
    /// `LoadableGetVariables` of the loadable position nodes: the proxies of the active blocks.
    pub fn loadable_get_variables(&self) -> Vec<&Variables> {
        self.active_proxies()
    }
    /// `VariablesFbReset`: zero the proxy forces of the active blocks.
    pub fn variables_fb_reset(&mut self) {
        for k in self.active_blocks() {
            self.proxy_write(k, true, Vec3::ZERO);
        }
    }
    /// `VariablesFbLoadForces`: add `factor` times the applied force (position nodes) or the load (field node, while
    /// free) to the proxy force. The curvature node has none.
    pub fn variables_fb_load_forces(&mut self, factor: f64) -> Option<()> {
        factor.is_finite().then_some(())?;
        match self.kind {
            NodeKind::Curv => {}
            NodeKind::XyzP => {
                if !self.proxy_locked() {
                    let f = self.proxy_read(0, true).x + self.force.x * factor;
                    self.proxy_write(0, true, Vec3::new(f, 0., 0.));
                }
            }
            _ => {
                let mut f = self.proxy_read(0, true) + self.force * factor;
                for a in self.accumulators.clone() {
                    f += a * factor;
                }
                self.proxy_write(0, true, f);
            }
        }
        Some(())
    }
    /// `VariablesQbLoadSpeed`: the rates of the active blocks into the proxy state.
    pub fn variables_qb_load_speed(&mut self) {
        if self.proxy_locked() {
            return;
        }
        for k in self.active_blocks() {
            let dt = self.blocks[k].dt;
            self.proxy_write(k, false, dt);
        }
    }
    /// `VariablesQbSetSpeed`: the proxy state into the rates; a nonzero `step` (s) also sets the acceleration to the
    /// change of rate over the step (the field node keeps none).
    pub fn variables_qb_set_speed(&mut self, step: f64) -> Option<()> {
        step.is_finite().then_some(())?;
        if self.proxy_locked() {
            return Some(());
        }
        for k in self.active_blocks() {
            let old = self.blocks[k].dt;
            let new = self.proxy_read(k, false);
            if self.kind == NodeKind::XyzP {
                self.blocks[k].dt.x = new.x;
                continue;
            }
            self.blocks[k].dt = new;
            if step != 0. {
                // ChVector3::operator/ multiplies by the reciprocal.
                self.blocks[k].dtdt = (new - old) * (1. / step);
            }
        }
        Some(())
    }
    /// `VariablesFbIncrementMq`: add the proxy mass times the proxy state to the proxy force of the active blocks.
    pub fn variables_fb_increment_mq(&mut self) {
        if self.proxy_locked() {
            return;
        }
        let proxies: Vec<usize> = if self.slopes() {
            (0..self.blocks.len()).filter(|&k| self.active(k)).collect()
        } else {
            vec![0]
        };
        for p in proxies {
            let var = &mut self.variables[p];
            let mut force = var.force().to_vec();
            if var.add_mass_times(&mut force, var.state()).is_ok() {
                let done = var.set_force(&force);
                debug_assert!(done.is_ok());
            }
        }
    }
    /// `VariablesQbIncrementPosition`: advance the values of the active blocks by the proxy state times `step` (s).
    pub fn variables_qb_increment_position(&mut self, step: f64) -> Option<()> {
        step.is_finite().then_some(())?;
        if self.proxy_locked() {
            return Some(());
        }
        for k in self.active_blocks() {
            let speed = self.proxy_read(k, false);
            if self.kind == NodeKind::XyzP {
                self.blocks[k].value.x += speed.x * step;
            } else {
                self.blocks[k].value += speed * step;
            }
        }
        Some(())
    }

    /// `LoadableGetStateBlockPosLevel` of the loadable position nodes: the values of the active blocks.
    pub fn loadable_get_state_block_pos_level(&self, off: usize, s: &mut [f64]) -> Option<()> {
        self.slopes().then_some(())?;
        fits(s, off, self.reach())?;
        for (k, b) in self
            .blocks
            .iter()
            .enumerate()
            .filter(|&(k, _)| self.active(k))
        {
            put3(s, off + 3 * k, b.value);
        }
        Some(())
    }
    /// `LoadableGetStateBlockVelLevel`: the rates of the active blocks.
    pub fn loadable_get_state_block_vel_level(&self, off: usize, s: &mut [f64]) -> Option<()> {
        self.slopes().then_some(())?;
        fits(s, off, self.reach())?;
        for (k, b) in self
            .blocks
            .iter()
            .enumerate()
            .filter(|&(k, _)| self.active(k))
        {
            put3(s, off + 3 * k, b.dt);
        }
        Some(())
    }
    /// `LoadableStateIncrement`: [`Self::node_int_state_increment`].
    pub fn loadable_state_increment(
        &self,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Option<()> {
        self.slopes().then_some(())?;
        self.node_int_state_increment(off_x, x_new, x, off_v, dv)
    }
    /// `ComputeNF` of the loadable position nodes: `Qi` takes the first active coordinates of `F` (a force in N and
    /// the pseudo loads of the slopes); the application point does not matter. Returns `detJ`, which is one.
    pub fn compute_nf(&self, _point: Vec3, qi: &mut [f64], f: &[f64]) -> Option<f64> {
        self.slopes().then_some(())?;
        let n = self.dof_actual;
        (qi.len() >= n && f.len() >= n && f[..n].iter().all(|x| x.is_finite())).then_some(())?;
        qi[..n].copy_from_slice(&f[..n]);
        Some(1.)
    }

    /// `ChNodeFEAxyz::AddAccumulator`: a new zero accumulator; returns its index. Refused for the field and curvature
    /// nodes and above [`MAX_ACCUMULATORS`].
    pub fn add_accumulator(&mut self) -> Option<usize> {
        (self.slopes() && self.accumulators.len() < MAX_ACCUMULATORS).then_some(())?;
        self.accumulators.push(Vec3::ZERO);
        Some(self.accumulators.len() - 1)
    }
    /// `ChNodeFEAxyz::EmptyAccumulator`.
    pub fn empty_accumulator(&mut self, idx: usize) -> Option<()> {
        *self.accumulators.get_mut(idx)? = Vec3::ZERO;
        Some(())
    }
    /// `ChNodeFEAxyz::AccumulateForce` (N, world axes). Refused for an absent index or a force that is not finite.
    pub fn accumulate_force(&mut self, idx: usize, force: Vec3) -> Option<()> {
        let force = finite(force)?;
        *self.accumulators.get_mut(idx)? += force;
        Some(())
    }
    /// `ChNodeFEAxyz::GetAccumulatedForce`.
    pub fn accumulated_force(&self, idx: usize) -> Option<Vec3> {
        self.accumulators.get(idx).copied()
    }
    /// The number of accumulators.
    pub fn num_accumulators(&self) -> usize {
        self.accumulators.len()
    }
    /// The applied force of the position block: [`Self::force`] plus every accumulator (N).
    pub fn applied_force(&self) -> Vec3 {
        if self.slopes() {
            self.applied()
        } else {
            Vec3::ZERO
        }
    }

    // The class versions of ArchiveOut, outermost first, and the names of the archived vectors: the value, rate
    // and acceleration of each block, with the reference position and force after the position block.
    fn archive_layout(&self) -> (Vec<&'static str>, Vec<&'static str>) {
        let classes = [
            "_version_N6chrono3fea12ChNodeFEAxyzE",
            "_version_N6chrono3fea13ChNodeFEAxyzDE",
            "_version_N6chrono3fea14ChNodeFEAxyzDDE",
            "_version_N6chrono3fea15ChNodeFEAxyzDDDE",
        ];
        match self.kind {
            NodeKind::XyzP => (
                vec!["_version_N6chrono3fea13ChNodeFEAxyzPE", NODE_BASE],
                vec![],
            ),
            NodeKind::Curv => (
                vec!["_version_N6chrono3fea13ChNodeFEAcurvE", NODE_BASE],
                vec![
                    "m_rxx",
                    "m_ryy",
                    "m_rzz",
                    "m_rxx_dt",
                    "m_ryy_dt",
                    "m_rzz_dt",
                    "m_rxx_dtdt",
                    "m_ryy_dtdt",
                    "m_rzz_dtdt",
                ],
            ),
            _ => {
                let nb = self.blocks.len();
                let mut versions: Vec<&str> = classes[..nb].iter().rev().copied().collect();
                versions.extend([NODE_BASE, NODE_XYZ]);
                let names = [
                    ["pos", "pos_dt", "pos_dtdt"],
                    ["D", "D_dt", "D_dtdt"],
                    ["DD", "DD_dt", "DD_dtdt"],
                    ["DDD", "DDD_dt", "DDD_dtdt"],
                ];
                let mut fields = names[0].to_vec();
                fields.extend(["X0", "Force"]);
                for n in &names[1..nb] {
                    fields.extend(n);
                }
                (versions, fields)
            }
        }
    }

    // The archived vectors in the order of archive_layout.
    fn archive_vectors(&self) -> Vec<Vec3> {
        let b = &self.blocks;
        match self.kind {
            NodeKind::XyzP => vec![],
            NodeKind::Curv => {
                let mut v: Vec<Vec3> = b.iter().map(|x| x.value).collect();
                v.extend(b.iter().map(|x| x.dt));
                v.extend(b.iter().map(|x| x.dtdt));
                v
            }
            _ => {
                let mut v = vec![b[0].value, b[0].dt, b[0].dtdt, self.x0, self.force];
                for x in &b[1..] {
                    v.extend([x.value, x.dt, x.dtdt]);
                }
                v
            }
        }
    }

    /// `ArchiveOut` in a `ChArchiveOutJSON` under `name`, as compact text with sorted keys (compare with
    /// [`crate::variables::canonical_archive`] of the C++ text): the class versions, then for a position node the
    /// position, its rates, the reference position, the force and the slopes with their rates; for the field node the
    /// field, its rate and the load; for the curvature node the three curvatures with their rates. The proxies, the
    /// masses and the fixed flags are not archived, as in C++. `None` for an empty name or one above 64 bytes.
    pub fn archive_json(&self, name: &str) -> Option<String> {
        (!name.is_empty() && name.len() <= 64).then_some(())?;
        let (versions, fields) = self.archive_layout();
        let mut record = Object::archive_components([]);
        for v in versions {
            record.insert_integer(v, 0);
        }
        for (i, (key, v)) in fields.iter().zip(self.archive_vectors()).enumerate() {
            let mut o = Object::archive_components([]);
            archive_number(&mut o, "x", v.x);
            archive_number(&mut o, "y", v.y);
            archive_number(&mut o, "z", v.z);
            if i == 0 {
                o.insert_integer(VECTOR, 0);
            }
            record.insert_object(key, o);
        }
        if self.kind == NodeKind::XyzP {
            archive_number(&mut record, "P", self.blocks[0].value.x);
            archive_number(&mut record, "P_dt", self.blocks[0].dt.x);
            archive_number(&mut record, "F", self.force.x);
        }
        Object::archive_record([(name, record)]).to_archive()
    }

    /// `ArchiveIn` from the JSON text of `ChArchiveOutJSON` (or of [`Self::archive_json`]) under `name`: the fields of
    /// [`Self::archive_json`] for the kind of this node. Refused, with the node unchanged, for text above 64 KiB, other
    /// keys, other versions or numbers that are not finite.
    pub fn read_archive(&mut self, text: &str, name: &str) -> Option<()> {
        (text.len() <= MAX_ARCHIVE).then_some(())?;
        let root = Object::parse_archive(text)?;
        let record = root.object(name).filter(|_| root.only_keys(&[name]))?;
        let (versions, fields) = self.archive_layout();
        let scalars: &[&str] = if self.kind == NodeKind::XyzP {
            &["P", "P_dt", "F"]
        } else {
            &[]
        };
        let keys: Vec<&str> = versions
            .iter()
            .chain(&fields)
            .chain(scalars)
            .copied()
            .collect();
        (record.only_keys(&keys) && keys.iter().all(|k| record.contains(k))).then_some(())?;
        versions
            .iter()
            .all(|v| record.id(v) == Some(0))
            .then_some(())?;
        let mut vectors = Vec::new();
        for (i, key) in fields.iter().enumerate() {
            let o = record.object(key)?;
            let allowed: &[&str] = if i == 0 {
                &["x", "y", "z", VECTOR]
            } else {
                &["x", "y", "z"]
            };
            (o.only_keys(allowed) && (i != 0 || o.id(VECTOR) == Some(0))).then_some(())?;
            vectors.push(finite(Vec3::new(
                o.number("x")?,
                o.number("y")?,
                o.number("z")?,
            ))?);
        }
        let numbers: Vec<f64> = scalars
            .iter()
            .map(|k| record.number(k))
            .collect::<Option<_>>()?;
        numbers.iter().all(|x| x.is_finite()).then_some(())?;
        match self.kind {
            NodeKind::XyzP => {
                self.blocks[0].value.x = numbers[0];
                self.blocks[0].dt.x = numbers[1];
                self.force.x = numbers[2];
            }
            NodeKind::Curv => {
                for (k, b) in self.blocks.iter_mut().enumerate() {
                    (b.value, b.dt, b.dtdt) = (vectors[k], vectors[3 + k], vectors[6 + k]);
                }
            }
            _ => {
                let b = &mut self.blocks;
                (b[0].value, b[0].dt, b[0].dtdt) = (vectors[0], vectors[1], vectors[2]);
                (self.x0, self.force) = (vectors[3], vectors[4]);
                for (k, x) in b.iter_mut().enumerate().skip(1) {
                    let i = 5 + 3 * (k - 1);
                    (x.value, x.dt, x.dtdt) = (vectors[i], vectors[i + 1], vectors[i + 2]);
                }
            }
        }
        Some(())
    }
}
