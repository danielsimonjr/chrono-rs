//! Indexed solver blocks and the scalar-constraint part of ChSystemDescriptor.
//!
//! The descriptor owns a snapshot. Variables and blocks are in insertion
//! order. Use [SystemDescriptor::begin_insertion] to change the layout or a
//! Jacobian. Only active variables and constraints occupy global vector slots.
pub(crate) mod output;
mod projection;
pub use output::Diagnostic;
pub use projection::ProjectionRule;
mod schur;
pub use crate::physics::link_mask::{ConstraintFlags, ConstraintMode};
use crate::{linear::LinearError, sparsity::SparseMatrix, variables::Variables};
use LinearError::{InvalidInput, NumericalBreakdown};

type Result<T> = std::result::Result<T, LinearError>;

/// ChKRMBlock with row-major coefficients. Local rows and columns include
/// disabled variables, even though they are skipped in global operations.
#[derive(Clone, Debug)]
pub struct KrmBlock {
    pub variables: Vec<usize>,
    pub matrix: Vec<f64>,
    /// False indicates a pure additional mass block.
    pub has_kr: bool,
}

impl Default for KrmBlock {
    fn default() -> Self {
        Self {
            variables: vec![],
            matrix: vec![],
            has_kr: true,
        }
    }
}

/// A two-variable scalar constraint with the sign convention of
/// ChConstraintTwoGeneric. Each Jacobian side spans the full local block.
/// The compliance, the mode and the flags of its ChConstraint base are the
/// [ConstraintFlags] of a link mask row: the descriptor reads only the rows
/// that are active, and the bilateral selections only the LOCK rows.
#[derive(Clone, Debug)]
pub struct DescriptorRow {
    pub variables: [usize; 2],
    pub jacobian: [Vec<f64>; 2],
    /// `b_i`.
    pub bias: f64,
    /// `l_i`.
    pub lambda: f64,
    pub flags: ConstraintFlags,
}

impl Default for DescriptorRow {
    /// A LOCK row with zero compliance whose variables are set: valid and active, as
    /// `ChConstraintTwoGeneric::SetVariables` leaves it.
    fn default() -> Self {
        Self {
            variables: [0; 2],
            jacobian: Default::default(),
            bias: 0.,
            lambda: 0.,
            flags: ConstraintFlags::valid(),
        }
    }
}

/// A selected part of the assembled matrix. Bilateral-only selection
/// compacts the remaining constraint rows in insertion order.
#[derive(Debug, Clone, Copy)]
pub enum MatrixPart {
    MassKrm,
    Block {
        index: usize,
        overwrite: bool,
    },
    Jacobian {
        transpose: bool,
        bilateral_only: bool,
    },
    Compliance {
        bilateral_only: bool,
    },
}

#[derive(Clone, Debug)]
pub struct SystemDescriptor {
    variables: Vec<Variables>,
    blocks: Vec<KrmBlock>,
    rows: Vec<DescriptorRow>,
    n: usize,
    k: usize,
    mass_factor: f64,
    legacy_schur_mass: bool,
    inverse_mass: Option<Vec<f64>>,
    friction_starts: Vec<usize>,
}

fn finite(x: &[f64]) -> bool {
    x.iter().all(|a| a.is_finite())
}
fn checked(x: Vec<f64>) -> Result<Vec<f64>> {
    if finite(&x) {
        Ok(x)
    } else {
        Err(NumericalBreakdown)
    }
}
fn range(v: &Variables) -> std::ops::Range<usize> {
    let start = v.offset() as usize;
    start..start + v.dof()
}

/// Owned equivalent of the ChSystemDescriptor insertion phase. Indices are
/// local to this transaction. Dropping it leaves the previous system intact.
pub struct DescriptorInsertion<'a> {
    target: &'a mut SystemDescriptor,
    variables: Vec<Variables>,
    blocks: Vec<KrmBlock>,
    rows: Vec<DescriptorRow>,
}

impl Default for SystemDescriptor {
    fn default() -> Self {
        Self {
            variables: Vec::new(),
            rows: Vec::new(),
            blocks: Vec::new(),
            n: 0,
            k: 0,
            mass_factor: 1.,
            legacy_schur_mass: false,
            inverse_mass: None,
            friction_starts: Vec::new(),
        }
    }
}

impl DescriptorInsertion<'_> {
    /// Edit variables before validating and repacking active offsets.
    pub fn variables_mut(&mut self) -> &mut [Variables] {
        &mut self.variables
    }
    /// Edit stored constraint rows, including the currently disabled ones.
    pub fn constraints_mut(&mut self) -> &mut [DescriptorRow] {
        &mut self.rows
    }
    /// Edit the local matrix blocks before validating their dimensions.
    pub fn blocks_mut(&mut self) -> &mut [KrmBlock] {
        &mut self.blocks
    }

    pub fn insert_variables(&mut self, variables: Variables) -> usize {
        self.variables.push(variables);
        self.variables.len() - 1
    }

    pub fn insert_constraint(&mut self, row: DescriptorRow) -> usize {
        self.rows.push(row);
        self.rows.len() - 1
    }

    pub fn insert_krm_block(&mut self, block: KrmBlock) -> usize {
        self.blocks.push(block);
        self.blocks.len() - 1
    }

    /// Validate all references and repack active offsets before committing.
    /// Inverses and friction groups from the old layout become invalid.
    pub fn end_insertion(self) -> Result<()> {
        let mut next = SystemDescriptor::new(self.variables, self.blocks, self.rows)?;
        next.mass_factor = self.target.mass_factor;
        *self.target = next;
        Ok(())
    }
}

impl SystemDescriptor {
    /// Stage a replacement layout. Reads and writes on the descriptor resume
    /// once the insertion is finished or dropped. The mass factor is retained.
    pub fn begin_insertion(&mut self) -> DescriptorInsertion<'_> {
        DescriptorInsertion {
            target: self,
            variables: vec![],
            blocks: vec![],
            rows: vec![],
        }
    }

    /// Stage changes to a copy of the full descriptor, including disabled
    /// entries. Validation, offset assignment and cache invalidation occur
    /// together in [DescriptorInsertion::end_insertion]. A failed edit or
    /// abandoned transaction leaves the current system intact.
    pub fn begin_edit(&mut self) -> DescriptorInsertion<'_> {
        DescriptorInsertion {
            variables: self.variables.clone(),
            blocks: self.blocks.clone(),
            rows: self.rows.clone(),
            target: self,
        }
    }

    /// Validate all references and assign consecutive offsets to active blocks.
    /// At least one active variable is required. Repeated IDs within one
    /// block are rejected to keep assembled and matrix-free products equivalent.
    pub fn new(
        mut variables: Vec<Variables>,
        blocks: Vec<KrmBlock>,
        rows: Vec<DescriptorRow>,
    ) -> Result<Self> {
        let mut n = 0usize;
        for v in variables.iter_mut().filter(|v| v.is_active()) {
            v.set_offset(n as u32);
            n += v.dof();
            if n > 250_000 {
                return Err(InvalidInput);
            }
        }
        let k = rows.iter().filter(|r| r.flags.is_active()).count();
        if n == 0 || k > 250_000 - n {
            return Err(InvalidInput);
        }
        for block in &blocks {
            let mut ids = std::collections::BTreeSet::new();
            let mut size = 0usize;
            for &id in &block.variables {
                if !ids.insert(id) {
                    return Err(InvalidInput);
                }
                size = size
                    .checked_add(variables.get(id).ok_or(InvalidInput)?.dof())
                    .ok_or(InvalidInput)?;
            }
            if size.checked_mul(size) != Some(block.matrix.len()) || !finite(&block.matrix) {
                return Err(InvalidInput);
            }
        }
        for r in &rows {
            if r.variables[0] == r.variables[1] || !finite(&[r.bias, r.lambda]) {
                return Err(InvalidInput);
            }
            for (&id, j) in r.variables.iter().zip(&r.jacobian) {
                if j.len() != variables.get(id).ok_or(InvalidInput)?.dof() || !finite(j) {
                    return Err(InvalidInput);
                }
            }
        }
        Ok(Self {
            variables,
            blocks,
            rows,
            n,
            k,
            ..Self::default()
        })
    }
    pub fn variables(&self) -> &[Variables] {
        &self.variables
    }
    pub fn blocks(&self) -> &[KrmBlock] {
        &self.blocks
    }
    pub fn constraints(&self) -> &[DescriptorRow] {
        &self.rows
    }
    pub fn active_dofs(&self) -> usize {
        self.n
    }
    pub fn active_constraints(&self) -> usize {
        self.k
    }
    pub fn mass_factor(&self) -> f64 {
        self.mass_factor
    }
    pub fn set_mass_factor(&mut self, value: f64) -> Result<()> {
        if !value.is_finite() {
            return Err(InvalidInput);
        }
        self.mass_factor = value;
        Ok(())
    }
    /// Mass-only systems with extra blocks require an explicit active inverse.
    pub fn supports_schur(&self) -> bool {
        self.blocks.is_empty() || (self.has_mass_inverse() && self.blocks.iter().all(|b| !b.has_kr))
    }
    fn active(&self) -> impl Iterator<Item = &Variables> {
        self.variables.iter().filter(|v| v.is_active())
    }
    fn active_rows(&self) -> impl Iterator<Item = &DescriptorRow> {
        self.rows.iter().filter(|r| r.flags.is_active())
    }
    pub fn state(&self) -> Vec<f64> {
        self.active().flat_map(Variables::state).copied().collect()
    }
    pub fn forces(&self) -> Vec<f64> {
        self.active().flat_map(Variables::force).copied().collect()
    }
    pub fn biases(&self) -> Vec<f64> {
        self.active_rows().map(|r| r.bias).collect()
    }
    pub fn multipliers(&self) -> Vec<f64> {
        self.active_rows().map(|r| r.lambda).collect()
    }
    /// Unknowns are ordered (q, -lambda).
    pub fn unknowns(&self) -> Vec<f64> {
        let mut v = self.state();
        v.extend(self.active_rows().map(|r| -r.lambda));
        v
    }
    /// Right-hand side (scale * force, -bias).
    pub fn rhs(&self, scale: f64) -> Result<Vec<f64>> {
        if !scale.is_finite() {
            return Err(InvalidInput);
        }
        let mut v = self.forces();
        for f in &mut v {
            *f *= scale;
        }
        v.extend(self.active_rows().map(|r| -r.bias));
        checked(v)
    }
    pub fn set_state(&mut self, x: &[f64]) -> Result<()> {
        if x.len() != self.n || !finite(x) {
            return Err(InvalidInput);
        }
        for v in self.variables.iter_mut().filter(|v| v.is_active()) {
            v.set_state(&x[range(v)])?;
        }
        Ok(())
    }
    /// Replace active constraint right-hand sides without changing the
    /// current variable layout, mass inverse or multiplier estimates.
    pub fn set_biases(&mut self, x: &[f64]) -> Result<()> {
        if x.len() != self.k || !finite(x) {
            return Err(InvalidInput);
        }
        for (r, &b) in self.rows.iter_mut().filter(|r| r.flags.is_active()).zip(x) {
            r.bias = b;
        }
        Ok(())
    }
    pub fn set_multipliers(&mut self, x: &[f64]) -> Result<()> {
        if x.len() != self.k || !finite(x) {
            return Err(InvalidInput);
        }
        for (r, &l) in self.rows.iter_mut().filter(|r| r.flags.is_active()).zip(x) {
            r.lambda = l;
        }
        Ok(())
    }
    /// Scatter q and -lambda/scale. Validate the scaled multipliers first.
    pub fn set_unknowns(&mut self, x: &[f64], scale: f64) -> Result<()> {
        if x.len() != self.n + self.k || !scale.is_finite() || scale == 0. {
            return Err(InvalidInput);
        }
        let l = checked(x[self.n..].iter().map(|a| -scale.recip() * a).collect())?;
        self.set_state(&x[..self.n])?;
        self.set_multipliers(&l)
    }
    /// Store projected multipliers and return them with the selected sign.
    /// For packed unknowns the input state prefix is returned unmodified.
    pub fn project(&mut self, x: &[f64], packed: bool) -> Result<Vec<f64>> {
        self.project_mixed(x, packed, &[])
    }
    // Each active scalar in this block maps a local index to a global one.
    // A disabled variable still consumes all its local rows and columns.
    fn slots(&self, b: &KrmBlock) -> (usize, Vec<(usize, usize)>) {
        let mut slots = vec![];
        let mut size = 0;
        for &id in &b.variables {
            let v = &self.variables[id];
            if v.is_active() {
                slots.extend((size..).zip(range(v)));
            }
            size += v.dof();
        }
        (size, slots)
    }
    fn add_block(&self, b: &KrmBlock, y: &mut [f64], x: Option<&[f64]>) {
        let (width, slots) = self.slots(b);
        for &(local, global) in &slots {
            let row = &b.matrix[local * width..(local + 1) * width];
            if let Some(x) = x {
                // Chrono sums one column sub-block at a time.
                let mut col = 0;
                for &id in &b.variables {
                    let v = &self.variables[id];
                    if v.is_active() {
                        y[global] += row[col..col + v.dof()]
                            .iter()
                            .zip(&x[range(v)])
                            .map(|(a, b)| a * b)
                            .sum::<f64>();
                    }
                    col += v.dof();
                }
            } else {
                y[global] += row[local];
            }
        }
    }
    /// Accumulate the selected block's product, or its diagonal when x is None.
    pub fn block_add(&self, index: usize, y: &[f64], x: Option<&[f64]>) -> Result<Vec<f64>> {
        if y.len() < self.n || x.is_some_and(|v| v.len() < self.n || !finite(v)) {
            return Err(InvalidInput);
        }
        let mut out = y.to_vec();
        self.add_block(self.blocks.get(index).ok_or(InvalidInput)?, &mut out, x);
        checked(out)
    }
    /// Upper diagonal followed by negative compliance. The isolated lower
    /// diagonal has the opposite sign, as in BuildDiagonalVectorLower.
    pub fn diagonal(&self) -> Result<Vec<f64>> {
        let mut y = vec![0.; self.n];
        for b in &self.blocks {
            self.add_block(b, &mut y, None);
        }
        for v in self.active() {
            v.add_mass_diagonal_into(&mut y, self.mass_factor)?;
        }
        y.extend(self.active_rows().map(|r| -r.flags.compliance()));
        checked(y)
    }
    pub fn lower_diagonal(&self) -> Vec<f64> {
        self.active_rows().map(|r| r.flags.compliance()).collect()
    }
    fn sides<'a>(&'a self, r: &'a DescriptorRow) -> impl Iterator<Item = (usize, &'a [f64])> + 'a {
        r.variables.iter().zip(&r.jacobian).filter_map(|(&id, j)| {
            let v = &self.variables[id];
            v.is_active().then_some((v.offset() as usize, j.as_slice()))
        })
    }
    /// Unscaled matrix-free product. Split input can use physical multipliers
    /// by setting negate_lambda. The result is the upper then lower vector.
    pub fn product_parts(
        &self,
        v: &[f64],
        lambda: &[f64],
        negate_lambda: bool,
    ) -> Result<Vec<f64>> {
        if v.len() != self.n || lambda.len() != self.k || !finite(v) || !finite(lambda) {
            return Err(InvalidInput);
        }
        let mut y = vec![0.; self.n + self.k];
        for a in self.active() {
            a.add_mass_times_into(&mut y, v, self.mass_factor)?;
        }
        for b in &self.blocks {
            self.add_block(b, &mut y, Some(v));
        }
        for (i, r) in self.active_rows().enumerate() {
            let l = if negate_lambda { -lambda[i] } else { lambda[i] };
            for (start, j) in self.sides(r) {
                let mut sum = 0.;
                for (k, &a) in j.iter().enumerate() {
                    y[start + k] += a * l;
                    sum += a * v[start + k];
                }
                y[self.n + i] += sum;
            }
            y[self.n + i] -= r.flags.compliance() * l;
        }
        checked(y)
    }
    pub fn product(&self, x: &[f64]) -> Result<Vec<f64>> {
        let (q, l) = x.split_at_checked(self.n).ok_or(InvalidInput)?;
        self.product_parts(q, l, false)
    }
}

impl SystemDescriptor {
    /// Assemble `[[s*(mass_factor*M+KRM), J^T], [J, -compliance/s]]`.
    /// Use a unit scale to obtain the same operator as [Self::product].
    pub fn matrix(&self, scale: f64) -> Result<SparseMatrix> {
        let n = self.n + self.k;
        let mut mat = SparseMatrix::new(n, n, false)?;
        self.write(&mut mat, MatrixPart::MassKrm, [0, 0], scale)?;
        for transpose in [false, true] {
            self.write(
                &mut mat,
                MatrixPart::Jacobian {
                    transpose,
                    bilateral_only: false,
                },
                if transpose { [0, self.n] } else { [self.n, 0] },
                scale,
            )?;
        }
        self.write(
            &mut mat,
            MatrixPart::Compliance {
                bilateral_only: false,
            },
            [self.n, self.n],
            scale,
        )?;
        Ok(mat)
    }

    /// Paste at a row and column origin. Mass entries overwrite before KRM
    /// is added. Jacobian entries are always unscaled. Failure is atomic.
    pub fn paste_into(
        &self,
        mat: &mut SparseMatrix,
        part: MatrixPart,
        origin: [usize; 2],
        scale: f64,
    ) -> Result<()> {
        let mut copy = mat.clone();
        self.write(&mut copy, part, origin, scale)?;
        *mat = copy;
        Ok(())
    }

    fn write(
        &self,
        m: &mut SparseMatrix,
        part: MatrixPart,
        origin: [usize; 2],
        scale: f64,
    ) -> Result<()> {
        let [r, c] = origin;
        if m.is_complex() || !scale.is_finite() || r > m.rows() || c > m.columns() {
            return Err(InvalidInput);
        }
        let paste = |m: &mut SparseMatrix, b: &KrmBlock, overwrite| {
            let (width, slots) = self.slots(b);
            for &(i, row) in &slots {
                for &(j, col) in &slots {
                    m.set_element(
                        r + row,
                        c + col,
                        scale * b.matrix[i * width + j],
                        0.,
                        overwrite,
                    )?;
                }
            }
            Ok(())
        };
        match part {
            MatrixPart::MassKrm => {
                for v in self.active() {
                    v.paste_mass_into(m, r, c, scale * self.mass_factor)?;
                }
                for b in &self.blocks {
                    paste(m, b, false)?;
                }
            }
            MatrixPart::Block { index, overwrite } => {
                paste(m, self.blocks.get(index).ok_or(InvalidInput)?, overwrite)?
            }
            MatrixPart::Jacobian {
                transpose,
                bilateral_only,
            } => {
                for (i, row) in self
                    .active_rows()
                    .filter(|a| !bilateral_only || a.flags.mode() == ConstraintMode::Lock)
                    .enumerate()
                {
                    for (start, side) in self.sides(row) {
                        for (j, &value) in side.iter().enumerate() {
                            let (u, v) = if transpose {
                                (start + j, i)
                            } else {
                                (i, start + j)
                            };
                            m.set_element(r + u, c + v, value, 0., true)?;
                        }
                    }
                }
            }
            MatrixPart::Compliance { bilateral_only } => {
                if scale == 0. {
                    return Err(InvalidInput);
                }
                for (i, row) in self
                    .active_rows()
                    .filter(|a| !bilateral_only || a.flags.mode() == ConstraintMode::Lock)
                    .enumerate()
                {
                    m.set_element(
                        r + i,
                        c + i,
                        -scale.recip() * row.flags.compliance(),
                        0.,
                        true,
                    )?;
                }
            }
        }
        Ok(())
    }
}
