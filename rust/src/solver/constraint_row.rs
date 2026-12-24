//! ChConstraint over any number of variable blocks: ChConstraintNgeneric, the
//! two- and three-block classes (ChConstraintTwoGeneric, ChConstraintThreeGeneric,
//! ChConstraintTwoBodies, ChConstraintThreeBBShaft, ChConstraintTwoGenericBoxed)
//! and the tuple pairs of ChConstraintTwoTuples with the ChConstraintTuple_1vars,
//! _2vars and _3vars templates, from which ChConstraintContactNormal,
//! ChConstraintContactTangential, ChConstraintRollingNormal and
//! ChConstraintRollingTangential derive.
//!
//! A row refers to its blocks by index into a pool of [Variables], where C++
//! keeps pointers. Every operation takes the pool and refuses an index past its
//! end or a block whose degree count no longer matches the stored Jacobian.
//! A C++ null pointer is `None` in [ConstraintRow::set_variables]: the row
//! becomes invalid and keeps its blocks, as the two- and three-block classes do.
//!
//! Each class computes the same quantities in the same order: `Eq_i =
//! M_i^-1 Cq_i'` and `g_i = sum Cq_i Eq_i (+ cfm_i)` over the active blocks,
//! `c_i = Cq q + cfm_i l_i + b_i`. Jacobian entries are in the units of the
//! constraint per unit of the block coordinate (1 per metre, per radian or
//! dimensionless); multipliers are the reaction impulses of the row.

use crate::{
    descriptor::{ConstraintFlags, ConstraintMode},
    linear::LinearError,
    sparsity::SparseMatrix,
    variables::{archive_number, archive_root, Variables},
    vehicle_json::Object,
};
use LinearError::InvalidInput;

type Result<T> = std::result::Result<T, LinearError>;

/// Most blocks a ChConstraintNgeneric row refers to.
pub const MAX_SIDES: usize = 64;

/// The C++ class of a [ConstraintRow].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConstraintClass {
    /// ChConstraintNgeneric: any number of blocks of any size.
    Ngeneric,
    /// ChConstraintTwoGeneric: two blocks of any size.
    TwoGeneric,
    /// ChConstraintThreeGeneric: three blocks of any size.
    ThreeGeneric,
    /// ChConstraintTwoBodies: two body blocks of 6 coordinates.
    TwoBodies,
    /// ChConstraintThreeBBShaft: two body blocks and a 1-coordinate shaft.
    ThreeBBShaft,
    /// ChConstraintTwoGenericBoxed: two blocks and a multiplier box.
    TwoGenericBoxed,
    /// ChConstraintTwoTuples: two tuples of 1 to 3 blocks each.
    TwoTuples,
    /// ChConstraintContactNormal: the normal row of a friction cone.
    ContactNormal,
    /// ChConstraintContactTangential: a tangential row of a friction cone.
    ContactTangential,
    /// ChConstraintRollingNormal: the spinning row of a rolling cone.
    RollingNormal,
    /// ChConstraintRollingTangential: a rolling row of a rolling cone.
    RollingTangential,
}

impl ConstraintClass {
    /// Every class, in the order of [Self::code].
    pub const ALL: [Self; 11] = [
        Self::Ngeneric,
        Self::TwoGeneric,
        Self::ThreeGeneric,
        Self::TwoBodies,
        Self::ThreeBBShaft,
        Self::TwoGenericBoxed,
        Self::TwoTuples,
        Self::ContactNormal,
        Self::ContactTangential,
        Self::RollingNormal,
        Self::RollingTangential,
    ];

    /// A number from 0 (Ngeneric) to 10 (RollingTangential) for the Wasm interface.
    pub fn code(self) -> u32 {
        Self::ALL.iter().position(|&c| c == self).unwrap_or(0) as u32
    }

    pub fn from_code(code: u32) -> Option<Self> {
        Self::ALL.get(code as usize).copied()
    }

    /// The C++ class name.
    pub fn class_name(self) -> &'static str {
        match self {
            Self::Ngeneric => "ChConstraintNgeneric",
            Self::TwoGeneric => "ChConstraintTwoGeneric",
            Self::ThreeGeneric => "ChConstraintThreeGeneric",
            Self::TwoBodies => "ChConstraintTwoBodies",
            Self::ThreeBBShaft => "ChConstraintThreeBBShaft",
            Self::TwoGenericBoxed => "ChConstraintTwoGenericBoxed",
            Self::TwoTuples => "ChConstraintTwoTuples",
            Self::ContactNormal => "ChConstraintContactNormal",
            Self::ContactTangential => "ChConstraintContactTangential",
            Self::RollingNormal => "ChConstraintRollingNormal",
            Self::RollingTangential => "ChConstraintRollingTangential",
        }
    }

    /// True for the classes built on ChConstraintTwoTuples.
    pub fn is_tuple(self) -> bool {
        self.code() >= Self::TwoTuples.code()
    }

    /// `IsLinear`: false for the two tangential classes only.
    pub fn is_linear(self) -> bool {
        !matches!(self, Self::ContactTangential | Self::RollingTangential)
    }

    /// The degree counts a class requires of its blocks, or None for any count.
    fn sizes(self) -> Option<&'static [Option<usize>]> {
        match self {
            Self::TwoGeneric | Self::TwoGenericBoxed => Some(&[None, None]),
            Self::ThreeGeneric => Some(&[None, None, None]),
            Self::TwoBodies => Some(&[Some(6), Some(6)]),
            Self::ThreeBBShaft => Some(&[Some(6), Some(6), Some(1)]),
            _ => None,
        }
    }

    /// The version keys of the archive, outermost class first: classes without a
    /// version registration appear by their mangled type name, as C++ writes them.
    fn versions(self) -> &'static [&'static str] {
        const BASE: &str = "_version_N6chrono12ChConstraintE";
        const TWO: &str = "_version_N6chrono15ChConstraintTwoE";
        const THREE: &str = "_version_N6chrono17ChConstraintThreeE";
        match self {
            Self::Ngeneric => &["_version_ChConstraintNgeneric", BASE],
            Self::TwoGeneric => &["_version_ChConstraintTwoGeneric", TWO, BASE],
            Self::ThreeGeneric => &["_version_ChConstraintThreeGeneric", THREE, BASE],
            Self::TwoBodies => &["_version_ChConstraintTwoBodies", TWO, BASE],
            Self::ThreeBBShaft => &["_version_ChConstraintThreeBBShaft", THREE, BASE],
            Self::TwoGenericBoxed => &[
                "_version_ChConstraintTwoGenericBoxed",
                "_version_ChConstraintTwoGeneric",
                TWO,
                BASE,
            ],
            _ => &[BASE],
        }
    }
}

/// One scalar constraint `c_i = Cq_i q + cfm_i l_i + b_i` over a list of
/// variable blocks: the data and the operations of ChConstraint and of the
/// classes of [ConstraintClass].
#[derive(Clone, Debug)]
pub struct ConstraintRow {
    class: ConstraintClass,
    variables: Vec<usize>,
    /// Tuple classes: the number of blocks of tuple a.
    split: usize,
    jacobian: Vec<Vec<f64>>,
    eq: Vec<Vec<f64>>,
    flags: ConstraintFlags,
    bias: f64,
    lambda: f64,
    residual: f64,
    schur: f64,
    offset: u32,
    bounds: [f64; 2],
    friction: f64,
    cohesion: f64,
    rolling: f32,
    spinning: f32,
    links: [Option<usize>; 3],
}

impl ConstraintRow {
    /// The default constructor of the class: not valid, active, LOCK (FRICTION
    /// for the contact and rolling classes, which assign the mode without
    /// updating the active flag), zero multiplier, bias and compliance, the
    /// box [-1, 1], no blocks. A ChConstraintTwoBodies or ChConstraintThreeBBShaft
    /// row has zero Jacobians of 6, 6 (and 1) entries, as its fixed-size members.
    pub fn new(class: ConstraintClass) -> Self {
        let mut flags = ConstraintFlags::default();
        if matches!(
            class,
            ConstraintClass::ContactNormal
                | ConstraintClass::ContactTangential
                | ConstraintClass::RollingNormal
                | ConstraintClass::RollingTangential
        ) {
            flags.set_mode(ConstraintMode::Friction);
            flags.set_active(true);
        }
        let fixed = match class {
            ConstraintClass::TwoBodies => vec![vec![0.; 6]; 2],
            ConstraintClass::ThreeBBShaft => vec![vec![0.; 6], vec![0.; 6], vec![0.; 1]],
            _ => vec![],
        };
        Self {
            class,
            variables: vec![],
            split: 0,
            eq: fixed.clone(),
            jacobian: fixed,
            flags,
            bias: 0.,
            lambda: 0.,
            residual: 0.,
            schur: 0.,
            offset: 0,
            bounds: [-1., 1.],
            friction: 0.,
            cohesion: 0.,
            rolling: 0.,
            spinning: 0.,
            links: [None; 3],
        }
    }

    /// The constructor that takes the blocks: [Self::new] then [Self::set_variables].
    pub fn with_variables(
        class: ConstraintClass,
        blocks: &[Option<usize>],
        pool: &[Variables],
    ) -> Result<Self> {
        let mut row = Self::new(class);
        row.set_variables(blocks, pool)?;
        Ok(row)
    }

    pub fn class(&self) -> ConstraintClass {
        self.class
    }

    /// The C++ class name.
    pub fn class_name(&self) -> &'static str {
        self.class.class_name()
    }

    /// `SetVariables` of the non-tuple classes. The count must match the class
    /// (at most [MAX_SIDES] for Ngeneric), each index must be in the pool, the
    /// body blocks of TwoBodies and ThreeBBShaft need 6 coordinates and the
    /// shaft 1. A `None` block makes the row invalid and changes nothing else.
    /// Otherwise the row becomes valid with zero Jacobians sized to the blocks;
    /// ChConstraintTwoBodies keeps its Jacobians, as its SetVariables does.
    /// Refused with the row unchanged for a tuple class or a mismatch.
    pub fn set_variables(&mut self, blocks: &[Option<usize>], pool: &[Variables]) -> Result<()> {
        if self.class.is_tuple() || blocks.len() > MAX_SIDES {
            return Err(InvalidInput);
        }
        if let Some(sizes) = self.class.sizes() {
            if sizes.len() != blocks.len() {
                return Err(InvalidInput);
            }
        }
        for (n, block) in blocks.iter().enumerate() {
            if let Some(i) = *block {
                let dof = pool.get(i).ok_or(InvalidInput)?.dof();
                let need = self.class.sizes().and_then(|s| s[n]);
                if need.is_some_and(|d| d != dof) {
                    return Err(InvalidInput);
                }
            }
        }
        if blocks.iter().any(Option::is_none) {
            self.flags.set_valid(false);
            return Ok(());
        }
        self.flags.set_valid(true);
        self.variables = blocks.iter().flatten().copied().collect();
        if self.class != ConstraintClass::TwoBodies {
            self.jacobian = self
                .variables
                .iter()
                .map(|&i| vec![0.; pool[i].dof()])
                .collect();
            self.eq = self.jacobian.clone();
        }
        Ok(())
    }

    /// `SetTuples` of the tuple classes, with ChConstraintTuple_1vars, _2vars or
    /// _3vars tuples over the blocks `a` and `b` (1 to 3 each). The tuples start
    /// with zero Jacobians; the flags are not touched, so a new row stays invalid
    /// yet active until a setter updates the active flag, as in C++.
    pub fn set_tuples(&mut self, a: &[usize], b: &[usize], pool: &[Variables]) -> Result<()> {
        let sized = |n: usize| (1..=3).contains(&n);
        if !self.class.is_tuple() || !sized(a.len()) || !sized(b.len()) {
            return Err(InvalidInput);
        }
        let dofs = a
            .iter()
            .chain(b)
            .map(|&i| pool.get(i).map(Variables::dof).ok_or(InvalidInput))
            .collect::<Result<Vec<_>>>()?;
        self.variables = a.iter().chain(b).copied().collect();
        self.split = a.len();
        self.jacobian = dofs.iter().map(|&d| vec![0.; d]).collect();
        self.eq = self.jacobian.clone();
        Ok(())
    }

    /// The pool indices of the blocks (`GetVariables_N`, `GetVariables_a`, ...),
    /// tuple a before tuple b.
    pub fn variables(&self) -> &[usize] {
        &self.variables
    }

    /// The block counts of tuples a and b, for a tuple class with tuples.
    pub fn tuple_sizes(&self) -> Option<[usize; 2]> {
        (self.class.is_tuple() && !self.variables.is_empty())
            .then(|| [self.split, self.variables.len() - self.split])
    }

    /// `Get_Cq_N`, `Get_Cq_a` ... or `Cq1` ... of a tuple: the Jacobian of side `n`.
    pub fn jacobian(&self, n: usize) -> Option<&[f64]> {
        self.jacobian.get(n).map(Vec::as_slice)
    }

    /// Write the Jacobian of side `n`; the length must match and the entries be finite.
    pub fn set_jacobian(&mut self, n: usize, values: &[f64]) -> Result<()> {
        let side = self.jacobian.get_mut(n).ok_or(InvalidInput)?;
        if side.len() != values.len() || !values.iter().all(|v| v.is_finite()) {
            return Err(InvalidInput);
        }
        side.copy_from_slice(values);
        Ok(())
    }

    /// `Get_Eq_N`, `Get_Eq_a` ... or `Eq1` ...: `M^-1 Cq'` of side `n` as the last
    /// [Self::update_auxiliary] left it (zero before; kept for an inactive block).
    pub fn eq(&self, n: usize) -> Option<&[f64]> {
        self.eq.get(n).map(Vec::as_slice)
    }

    /// The blocks with their Jacobian, or an error for an unset row of a class
    /// with a fixed count, an index past the pool or a changed degree count.
    fn sides<'a>(&self, pool: &'a [Variables]) -> Result<Vec<&'a Variables>> {
        if self.variables.is_empty() && self.class != ConstraintClass::Ngeneric {
            return Err(InvalidInput);
        }
        self.variables
            .iter()
            .zip(&self.jacobian)
            .map(|(&i, cq)| {
                pool.get(i)
                    .filter(|v| v.dof() == cq.len())
                    .ok_or(InvalidInput)
            })
            .collect()
    }

    /// `UpdateAuxiliary`: `Eq = M^-1 Cq'` for every active block and the Schur
    /// diagonal `g_i = sum Cq Eq` plus a nonzero compliance. Atomic.
    pub fn update_auxiliary(&mut self, pool: &[Variables]) -> Result<()> {
        let sides = self.sides(pool)?;
        let mut eq = self.eq.clone();
        let mut g = 0.;
        for (n, v) in sides.iter().enumerate() {
            if v.is_active() && v.dof() > 0 {
                eq[n] = v.inverse_times(&self.jacobian[n])?;
                g += dot(&self.jacobian[n], &eq[n]);
            }
        }
        if self.flags.compliance() != 0. {
            g += self.flags.compliance();
        }
        if !g.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        self.eq = eq;
        self.schur = g;
        Ok(())
    }

    /// `ComputeJacobianTimesState`: `Cq q` over the active blocks.
    pub fn jacobian_times_state(&self, pool: &[Variables]) -> Result<f64> {
        let sides = self.sides(pool)?;
        Ok(sides
            .iter()
            .zip(&self.jacobian)
            .filter(|(v, _)| v.is_active())
            .fold(0., |sum, (v, cq)| sum + dot(cq, v.state())))
    }

    /// `ComputeResidual`: store and return `c_i = Cq q + cfm_i l_i + b_i`.
    pub fn compute_residual(&mut self, pool: &[Variables]) -> Result<f64> {
        let c =
            self.jacobian_times_state(pool)? + self.flags.compliance() * self.lambda + self.bias;
        self.residual = c;
        Ok(c)
    }

    /// `GetResidual`: the last [Self::compute_residual].
    pub fn residual(&self) -> f64 {
        self.residual
    }

    /// `IncrementState`: `q += Eq deltal` for every active block, in side order.
    /// Atomic: nothing is written if a block would get a nonfinite state.
    pub fn increment_state(&self, pool: &mut [Variables], deltal: f64) -> Result<()> {
        let sides = self.sides(pool)?;
        let mut next: Vec<(usize, Vec<f64>)> = vec![];
        for (n, v) in sides.iter().enumerate() {
            if !v.is_active() || self.eq[n].len() != v.dof() {
                continue;
            }
            let index = self.variables[n];
            let slot = match next.iter().position(|(i, _)| *i == index) {
                Some(k) => k,
                None => {
                    next.push((index, v.state().to_vec()));
                    next.len() - 1
                }
            };
            for (q, e) in next[slot].1.iter_mut().zip(&self.eq[n]) {
                *q += e * deltal;
            }
        }
        if !next.iter().all(|(_, q)| q.iter().all(|v| v.is_finite())) {
            return Err(LinearError::NumericalBreakdown);
        }
        for (i, q) in next {
            pool[i].set_state(&q)?;
        }
        Ok(())
    }

    /// The offset ranges of the active blocks in a global vector of `len` entries.
    fn segments(&self, pool: &[Variables], len: usize) -> Result<Vec<(usize, usize)>> {
        let sides = self.sides(pool)?;
        let mut out = vec![];
        for (n, v) in sides.iter().enumerate() {
            if v.is_active() {
                let start = v.offset() as usize;
                if start + v.dof() > len {
                    return Err(InvalidInput);
                }
                out.push((n, start));
            }
        }
        Ok(out)
    }

    /// `AddJacobianTimesVectorInto`: `result + Cq vect`, with `vect` indexed by
    /// the block offsets.
    pub fn add_jacobian_times_vector_into(
        &self,
        result: f64,
        vect: &[f64],
        pool: &[Variables],
    ) -> Result<f64> {
        Ok(self
            .segments(pool, vect.len())?
            .into_iter()
            .fold(result, |sum, (n, start)| {
                let cq = &self.jacobian[n];
                sum + dot(cq, &vect[start..start + cq.len()])
            }))
    }

    /// `AddJacobianTransposedTimesScalarInto`: `result += Cq' l` at the block
    /// offsets. Atomic.
    pub fn add_jacobian_transposed_times_scalar_into(
        &self,
        result: &mut [f64],
        l: f64,
        pool: &[Variables],
    ) -> Result<()> {
        let mut next = result.to_vec();
        for (n, start) in self.segments(pool, result.len())? {
            for (r, c) in next[start..].iter_mut().zip(&self.jacobian[n]) {
                *r += c * l;
            }
        }
        if !next.iter().all(|v| v.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        result.copy_from_slice(&next);
        Ok(())
    }

    /// `PasteJacobianInto`: overwrite the entries `(start_row, offset +
    /// start_col + j)` with the Jacobian of each active block, explicit zeros
    /// included, as `PasteMatrix` stores them. Atomic.
    pub fn paste_jacobian_into(
        &self,
        mat: &mut SparseMatrix,
        start_row: usize,
        start_col: usize,
        pool: &[Variables],
    ) -> Result<()> {
        self.paste(mat, start_row, start_col, pool, false)
    }

    /// `PasteJacobianTransposedInto`: the transposed entries `(offset + start_row
    /// + j, start_col)`. Atomic.
    pub fn paste_jacobian_transposed_into(
        &self,
        mat: &mut SparseMatrix,
        start_row: usize,
        start_col: usize,
        pool: &[Variables],
    ) -> Result<()> {
        self.paste(mat, start_row, start_col, pool, true)
    }

    fn paste(
        &self,
        mat: &mut SparseMatrix,
        start_row: usize,
        start_col: usize,
        pool: &[Variables],
        transpose: bool,
    ) -> Result<()> {
        if mat.is_complex() {
            return Err(InvalidInput);
        }
        let mut copy = mat.clone();
        for (n, start) in self.segments(pool, usize::MAX)? {
            for (j, &value) in self.jacobian[n].iter().enumerate() {
                let along = start.checked_add(j).ok_or(InvalidInput)?;
                let (r, c) = if transpose {
                    (along.checked_add(start_row), Some(start_col))
                } else {
                    (Some(start_row), along.checked_add(start_col))
                };
                copy.set_element(
                    r.ok_or(InvalidInput)?,
                    c.ok_or(InvalidInput)?,
                    value,
                    0.,
                    true,
                )?;
            }
        }
        *mat = copy;
        Ok(())
    }

    /// The ChConstraint flags: valid, disabled, redundant, broken, active, the
    /// mode and the compliance `cfm_i`.
    pub fn flags(&self) -> &ConstraintFlags {
        &self.flags
    }

    pub fn flags_mut(&mut self) -> &mut ConstraintFlags {
        &mut self.flags
    }

    /// `IsLinear`.
    pub fn is_linear(&self) -> bool {
        self.class.is_linear()
    }

    /// `ChConstraint::operator==`: the compliance, the five flags and the mode.
    pub fn same_flags(&self, other: &Self) -> bool {
        self.flags == other.flags
    }

    /// `GetRightHandSide`: `b_i`.
    pub fn right_hand_side(&self) -> f64 {
        self.bias
    }

    /// `SetRightHandSide`; refused if nonfinite.
    pub fn set_right_hand_side(&mut self, b: f64) -> Result<()> {
        self.bias = finite(b)?;
        Ok(())
    }

    /// `GetLagrangeMultiplier`: `l_i`.
    pub fn lagrange_multiplier(&self) -> f64 {
        self.lambda
    }

    /// `SetLagrangeMultiplier`; refused if nonfinite.
    pub fn set_lagrange_multiplier(&mut self, l: f64) -> Result<()> {
        self.lambda = finite(l)?;
        Ok(())
    }

    /// `GetSchurComplement`: `g_i` of the last [Self::update_auxiliary].
    pub fn schur_complement(&self) -> f64 {
        self.schur
    }

    /// `SetSchurComplement`; refused if nonfinite.
    pub fn set_schur_complement(&mut self, g: f64) -> Result<()> {
        self.schur = finite(g)?;
        Ok(())
    }

    /// `GetOffset`: the place of the row in the global multiplier vector.
    pub fn offset(&self) -> u32 {
        self.offset
    }

    /// `SetOffset`.
    pub fn set_offset(&mut self, offset: u32) {
        self.offset = offset;
    }

    /// `GetBoxedMin` and `GetBoxedMax` of ChConstraintTwoGenericBoxed.
    pub fn boxed_min_max(&self) -> Option<[f64; 2]> {
        (self.class == ConstraintClass::TwoGenericBoxed).then_some(self.bounds)
    }

    /// `SetBoxedMinMax`: refused unless boxed with `min <= max`, both not NaN.
    pub fn set_boxed_min_max(&mut self, min: f64, max: f64) -> Result<()> {
        if self.class != ConstraintClass::TwoGenericBoxed
            || min.is_nan()
            || max.is_nan()
            || min > max
        {
            return Err(InvalidInput);
        }
        self.bounds = [min, max];
        Ok(())
    }

    /// `GetFrictionCoefficient` and `GetCohesion` of ChConstraintContactNormal.
    pub fn friction_cohesion(&self) -> Option<[f64; 2]> {
        (self.class == ConstraintClass::ContactNormal).then_some([self.friction, self.cohesion])
    }

    /// `SetFrictionCoefficient` and `SetCohesion`: refused unless a contact
    /// normal row with finite values.
    pub fn set_friction_cohesion(&mut self, friction: f64, cohesion: f64) -> Result<()> {
        if self.class != ConstraintClass::ContactNormal {
            return Err(InvalidInput);
        }
        self.friction = finite(friction)?;
        self.cohesion = finite(cohesion)?;
        Ok(())
    }

    /// The rolling and spinning coefficients of ChConstraintRollingNormal, as
    /// the single-precision members hold them.
    pub fn rolling_spinning(&self) -> Option<[f64; 2]> {
        (self.class == ConstraintClass::RollingNormal)
            .then_some([self.rolling as f64, self.spinning as f64])
    }

    /// `SetRollingFrictionCoefficient` and `SetSpinningFrictionCoefficient`:
    /// stored in single precision, as the C++ float members. Refused unless a
    /// rolling normal row with values finite in single precision.
    pub fn set_rolling_spinning(&mut self, rolling: f64, spinning: f64) -> Result<()> {
        let (r, s) = (rolling as f32, spinning as f32);
        if self.class != ConstraintClass::RollingNormal || !r.is_finite() || !s.is_finite() {
            return Err(InvalidInput);
        }
        self.rolling = r;
        self.spinning = s;
        Ok(())
    }

    /// The rows a cone projection reads, as indices into the row list given to
    /// [project_rows]: a contact normal row's U and V tangential rows
    /// (`GetTangentialConstraintU`, `V`), a rolling normal row's U and V rolling
    /// rows and its contact normal row (`GetNormalConstraint`).
    pub fn links(&self) -> [Option<usize>; 3] {
        self.links
    }

    /// `SetTangentialConstraintU`, `V` for a contact normal row, or
    /// `SetRollingConstraintU`, `V` and `SetNormalConstraint` for a rolling normal
    /// row (third entry). Refused for other classes, or a third link on a
    /// contact normal row.
    pub fn set_links(&mut self, links: [Option<usize>; 3]) -> Result<()> {
        match self.class {
            ConstraintClass::ContactNormal if links[2].is_none() => {}
            ConstraintClass::RollingNormal => {}
            _ => return Err(InvalidInput),
        }
        self.links = links;
        Ok(())
    }

    /// `Project` of a row that needs no other row: clamp a UNILATERAL multiplier
    /// at zero, a boxed one into its box. A cone row without links is left as it
    /// is, as C++ returns on a null link; one with links goes through
    /// [project_rows], and is refused here.
    pub fn project(&mut self) -> Result<()> {
        match self.class {
            ConstraintClass::TwoGenericBoxed => {
                let [min, max] = self.bounds;
                if self.lambda < min {
                    self.lambda = min;
                }
                if self.lambda > max {
                    self.lambda = max;
                }
            }
            ConstraintClass::ContactNormal | ConstraintClass::RollingNormal => {
                if self.links.iter().any(Option::is_some) {
                    return Err(InvalidInput);
                }
            }
            _ => {
                if self.flags.mode() == ConstraintMode::Unilateral && self.lambda < 0. {
                    self.lambda = 0.;
                }
            }
        }
        Ok(())
    }

    /// `Violation(mc_i)`: zero for a positive UNILATERAL residual, for a boxed
    /// multiplier within 1e-4 of a bound (`10e-5` in C++) and for the tangential
    /// classes; otherwise `mc_i`.
    pub fn violation(&self, mc: f64) -> f64 {
        match self.class {
            ConstraintClass::TwoGenericBoxed => {
                let [min, max] = self.bounds;
                if self.lambda - 10e-5 < min || self.lambda + 10e-5 > max {
                    0.
                } else {
                    mc
                }
            }
            ConstraintClass::ContactTangential | ConstraintClass::RollingTangential => 0.,
            _ if self.flags.mode() == ConstraintMode::Unilateral && mc > 0. => 0.,
            _ => mc,
        }
    }

    /// `operator=`: copy `other` of the same class. ChConstraint::operator= copies
    /// every value field and flag but not the offset, which stays. With
    /// `compiled_quirks` a tuple class copies only its tuples and the class
    /// fields, keeping the multiplier, bias, flags and mode of the target, as
    /// ChConstraintTwoTuples::operator= skips the base class.
    pub fn assign_from(&mut self, other: &Self, compiled_quirks: bool) -> Result<()> {
        if other.class != self.class {
            return Err(InvalidInput);
        }
        let mut next = other.clone();
        next.offset = self.offset;
        if compiled_quirks && self.class.is_tuple() {
            next.flags = self.flags;
            next.bias = self.bias;
            next.lambda = self.lambda;
            next.residual = self.residual;
            next.schur = self.schur;
        }
        *self = next;
        Ok(())
    }

    /// The JSON archive of the class ArchiveOut under the name `constraint`:
    /// the version keys, `cfm_i`, the four flags, the mode and, for a boxed
    /// row, `l_min` and `l_max`. Tuple classes write the ChConstraint record.
    /// Keys are sorted and the text is compact.
    pub fn archive_json(&self) -> Option<String> {
        let mut record = Object::archive_components([]);
        for key in self.class.versions() {
            record.insert_integer(key, 0);
        }
        archive_number(&mut record, "cfm_i", self.flags.compliance());
        record.insert_boolean("valid", self.flags.is_valid());
        record.insert_boolean("disabled", self.flags.is_disabled());
        record.insert_boolean("redundant", self.flags.is_redundant());
        record.insert_boolean("broken", self.flags.is_broken());
        record.insert_text("mode", mode_name(self.flags.mode()));
        if self.class == ConstraintClass::TwoGenericBoxed {
            archive_number(&mut record, "l_min", self.bounds[0]);
            archive_number(&mut record, "l_max", self.bounds[1]);
        }
        Object::archive_record([("constraint", record)]).to_archive()
    }

    /// The class ArchiveIn: read a record of [Self::archive_json] or of C++ with
    /// exactly the keys of the class, then update the active flag. Refused with
    /// the row unchanged for another key set, a nonzero version, a negative or
    /// nonfinite compliance, an unknown mode or a box with `l_min > l_max`.
    pub fn read_archive(&mut self, text: &str) -> Result<()> {
        let root = archive_root(text)?;
        let record = root
            .object("constraint")
            .filter(|_| root.only_keys(&["constraint"]))
            .ok_or(InvalidInput)?;
        let versions = self.class.versions();
        let mut keys: Vec<&str> = versions.to_vec();
        keys.extend(["cfm_i", "valid", "disabled", "redundant", "broken", "mode"]);
        if self.class == ConstraintClass::TwoGenericBoxed {
            keys.extend(["l_min", "l_max"]);
        }
        if !record.only_keys(&keys) || keys.iter().any(|k| !record.contains(k)) {
            return Err(InvalidInput);
        }
        if versions.iter().any(|k| record.id(k) != Some(0)) {
            return Err(InvalidInput);
        }
        let flag = |key| record.boolean(key).ok_or(InvalidInput);
        let mode = record
            .string("mode")
            .and_then(|name| {
                (0..4)
                    .filter_map(ConstraintMode::from_code)
                    .find(|&m| mode_name(m) == name)
            })
            .ok_or(InvalidInput)?;
        let mut next = self.clone();
        if !next
            .flags
            .set_compliance(record.number("cfm_i").ok_or(InvalidInput)?)
        {
            return Err(InvalidInput);
        }
        next.flags.set_valid(flag("valid")?);
        next.flags.set_disabled(flag("disabled")?);
        next.flags.set_redundant(flag("redundant")?);
        next.flags.set_broken(flag("broken")?);
        next.flags.set_mode(mode);
        if self.class == ConstraintClass::TwoGenericBoxed {
            let min = record.number("l_min").ok_or(InvalidInput)?;
            let max = record.number("l_max").ok_or(InvalidInput)?;
            next.set_boxed_min_max(min, max)?;
        }
        *self = next;
        Ok(())
    }
}

/// `Project` of the row at `index` in a list of rows, reading and writing the
/// linked rows of a cone. A ChConstraintContactNormal row with friction `mu` and
/// cohesion `c` projects `(l_n + c, l_u, l_v)` onto the cone `|t| <= mu n`; a
/// ChConstraintRollingNormal row projects its spinning multiplier with the
/// normal one onto the spinning cone, then the rolling pair with the normal
/// multiplier read before the spinning step onto the rolling cone, as C++ does;
/// the squared coefficient of each denominator is formed in single precision.
/// A missing link leaves every row as it is. Other classes call
/// [ConstraintRow::project]. Refused with every row unchanged for a link past
/// the list.
pub fn project_rows(rows: &mut [ConstraintRow], index: usize) -> Result<()> {
    let row = rows.get(index).ok_or(InvalidInput)?;
    let class = row.class;
    if !matches!(
        class,
        ConstraintClass::ContactNormal | ConstraintClass::RollingNormal
    ) {
        return rows[index].project();
    }
    let needed = if class == ConstraintClass::ContactNormal {
        2
    } else {
        3
    };
    let links = row.links;
    if links.iter().flatten().any(|&i| i >= rows.len()) {
        return Err(InvalidInput);
    }
    let Some(linked) = links[..needed]
        .iter()
        .copied()
        .collect::<Option<Vec<usize>>>()
    else {
        return Ok(());
    };
    let get = |rows: &[ConstraintRow], i: usize| rows[i].lambda;
    let mut writes: Vec<(usize, f64)> = vec![];
    if class == ConstraintClass::ContactNormal {
        let (u, v) = (linked[0], linked[1]);
        let (friction, cohesion) = (row.friction, row.cohesion);
        let f_n = row.lambda + cohesion;
        if friction == 0. {
            writes.extend([(u, 0.), (v, 0.)]);
            if f_n < 0. {
                writes.push((index, 0.));
            }
        } else {
            let (f_u, f_v) = (get(rows, u), get(rows, v));
            let mu2 = friction * friction;
            let f_n2 = f_n * f_n;
            let f_t2 = f_v * f_v + f_u * f_u;
            if (f_n <= 0. && f_t2 < f_n2 / mu2) || (f_n < 1e-14 && f_n > -1e-14) {
                writes.extend([(index, 0.), (u, 0.), (v, 0.)]);
            } else if f_t2 >= f_n2 * mu2 {
                let f_t = f_t2.sqrt();
                let f_n_proj = (f_t * friction + f_n) / (mu2 + 1.);
                let f_t_proj = f_n_proj * friction;
                let ratio = f_t_proj / f_t;
                writes.extend([
                    (index, f_n_proj - cohesion),
                    (u, ratio * f_u),
                    (v, ratio * f_v),
                ]);
            }
        }
    } else {
        let (u, v, n) = (linked[0], linked[1], linked[2]);
        let (rolling, spinning) = (row.rolling as f64, row.spinning as f64);
        let f_n = get(rows, n);
        let t_n = row.lambda;
        let (t_u, t_v) = (get(rows, u), get(rows, v));
        let t_tang = (t_v * t_v + t_u * t_u).sqrt();
        let t_sptang = t_n.abs();
        if spinning != 0. && t_sptang >= spinning * f_n {
            if t_sptang < -(1. / spinning) * f_n || f_n.abs() < 10e-15 {
                writes.extend([(n, 0.), (index, 0.)]);
            } else {
                let f_n_proj =
                    (t_sptang * spinning + f_n) / (row.spinning * row.spinning + 1.) as f64;
                let t_tang_proj = f_n_proj * spinning;
                let ratio = t_tang_proj / t_sptang;
                writes.extend([(n, f_n_proj), (index, ratio * t_n)]);
            }
        }
        if rolling == 0. {
            writes.extend([(u, 0.), (v, 0.)]);
            if f_n < 0. {
                writes.push((n, 0.));
            }
        } else if t_tang < rolling * f_n {
        } else if t_tang < -(1. / rolling) * f_n || f_n.abs() < 10e-15 {
            writes.extend([(n, 0.), (u, 0.), (v, 0.)]);
        } else {
            let f_n_proj = (t_tang * rolling + f_n) / (row.rolling * row.rolling + 1.) as f64;
            let t_tang_proj = f_n_proj * rolling;
            let ratio = t_tang_proj / t_tang;
            writes.extend([(n, f_n_proj), (u, ratio * t_u), (v, ratio * t_v)]);
        }
    }
    if !writes.iter().all(|(_, l)| l.is_finite()) {
        return Err(LinearError::NumericalBreakdown);
    }
    for (i, l) in writes {
        rows[i].lambda = l;
    }
    Ok(())
}

/// The C++ enumerator name of a mode in the archive.
fn mode_name(mode: ConstraintMode) -> &'static str {
    match mode {
        ConstraintMode::Free => "FREE",
        ConstraintMode::Lock => "LOCK",
        ConstraintMode::Unilateral => "UNILATERAL",
        ConstraintMode::Friction => "FRICTION",
    }
}

fn finite(value: f64) -> Result<f64> {
    value.is_finite().then_some(value).ok_or(InvalidInput)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).fold(0., |sum, (x, y)| sum + x * y)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pool() -> Vec<Variables> {
        let mut shaft = Variables::shaft();
        shaft.set_shaft_inertia(0.5).unwrap();
        shaft.set_offset(6);
        vec![Variables::body(), shaft]
    }

    #[test]
    fn refused_inputs_leave_the_row_unchanged() {
        let pool = pool();
        let mut row = ConstraintRow::new(ConstraintClass::ThreeBBShaft);
        // The shaft must have one coordinate and the bodies six.
        assert!(row
            .set_variables(&[Some(0), Some(1), Some(1)], &pool)
            .is_err());
        assert!(row
            .set_variables(&[Some(0), Some(0), Some(2)], &pool)
            .is_err());
        assert!(row.set_variables(&[Some(0), Some(0)], &pool).is_err());
        assert!(!row.flags().is_valid());
        row.set_variables(&[Some(0), Some(0), Some(1)], &pool)
            .unwrap();
        assert!(row.flags().is_valid());
        assert!(row.set_jacobian(2, &[1., 2.]).is_err());
        assert!(row.set_jacobian(3, &[1.]).is_err());
        assert!(row.set_jacobian(2, &[f64::NAN]).is_err());
        assert!(row.set_boxed_min_max(0., 1.).is_err());
        assert!(row.set_tuples(&[0], &[1], &pool).is_err());
        // A null block invalidates the row and keeps the blocks.
        row.set_variables(&[None, Some(0), Some(1)], &pool).unwrap();
        assert!(!row.flags().is_valid());
        assert_eq!(row.variables(), &[0, 0, 1]);
        // A pool without the blocks is refused.
        assert!(row.update_auxiliary(&pool[..1]).is_err());
        let mut boxed = ConstraintRow::new(ConstraintClass::TwoGenericBoxed);
        assert!(boxed.set_boxed_min_max(1., 0.).is_err());
        assert_eq!(boxed.boxed_min_max(), Some([-1., 1.]));
        // An unset two-block row has nothing to multiply.
        assert!(boxed.jacobian_times_state(&pool).is_err());
        let mut tuple = ConstraintRow::new(ConstraintClass::TwoTuples);
        assert!(tuple.set_tuples(&[0, 1, 0, 1], &[1], &pool).is_err());
        assert!(tuple.set_tuples(&[0], &[], &pool).is_err());
        assert!(tuple.set_variables(&[Some(0)], &pool).is_err());
        let mut out = vec![0.; 6];
        tuple.set_tuples(&[0], &[1], &pool).unwrap();
        assert!(tuple
            .add_jacobian_transposed_times_scalar_into(&mut out, 1., &pool)
            .is_err());
    }

    #[test]
    fn cone_links_must_be_in_the_list() {
        let mut rows = vec![ConstraintRow::new(ConstraintClass::ContactNormal)];
        rows[0].set_friction_cohesion(0.5, 0.).unwrap();
        rows[0].set_links([Some(1), Some(2), None]).unwrap();
        rows[0].set_lagrange_multiplier(-1.).unwrap();
        assert!(project_rows(&mut rows, 0).is_err());
        assert!(rows[0].project().is_err());
        assert_eq!(rows[0].lagrange_multiplier(), -1.);
        assert!(rows[0].set_links([Some(1), Some(2), Some(3)]).is_err());
        assert!(ConstraintRow::new(ConstraintClass::TwoTuples)
            .set_links([Some(1), None, None])
            .is_err());
    }
}
