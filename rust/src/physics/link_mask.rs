//! `ChLinkMask` and `ChLinkMaskLF` from src/chrono/physics/ChLinkMask.h,
//! with the flags of the `ChConstraint` rows that they own.
//!
//! A mask is the list of scalar constraint rows of a link. A row takes
//! part in the solve when it is active: valid, not disabled, not redundant,
//! not broken and not FREE. As in C++, the active flag is cached: every
//! setter recomputes it, `set_active` overrides it, and a new row starts
//! active although it is not valid until `set_valid(true)`.
//!
//! The C++ copy constructor of ChConstraint does not copy the active flag,
//! so a mask copied by `ChLinkMask::operator=` or its copy constructor
//! holds indeterminate flags (ChConstraint.cpp, copy constructor). An
//! indeterminate read has no value to reproduce: [LinkMask::copy_from]
//! keeps every flag, as `ChConstraint::operator=` does.

/// `ChConstraint::Mode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ConstraintMode {
    /// Enforces nothing.
    Free,
    /// Bilateral `c = 0`, the default.
    #[default]
    Lock,
    /// Complementarity `c >= 0, l >= 0, l c = 0`.
    Unilateral,
    /// One of the three reactions of a friction cone.
    Friction,
}

impl ConstraintMode {
    /// The C++ enumerator value: FREE 0, LOCK 1, UNILATERAL 2, FRICTION 3.
    pub fn code(self) -> u8 {
        match self {
            Self::Free => 0,
            Self::Lock => 1,
            Self::Unilateral => 2,
            Self::Friction => 3,
        }
    }

    pub fn from_code(code: u32) -> Option<Self> {
        Some(match code {
            0 => Self::Free,
            1 => Self::Lock,
            2 => Self::Unilateral,
            3 => Self::Friction,
            _ => return None,
        })
    }
}

/// The state of one `ChConstraint` row that a mask reads and writes.
#[derive(Clone, Copy, Debug)]
pub struct ConstraintFlags {
    cfm: f64,
    valid: bool,
    disabled: bool,
    redundant: bool,
    broken: bool,
    active: bool,
    mode: ConstraintMode,
}

impl Default for ConstraintFlags {
    /// `ChConstraint()`: not valid, yet active, LOCK, zero compliance.
    fn default() -> Self {
        Self {
            cfm: 0.,
            valid: false,
            disabled: false,
            redundant: false,
            broken: false,
            active: true,
            mode: ConstraintMode::Lock,
        }
    }
}

/// `ChConstraint::operator==`: compliance, the five flags and the mode.
impl PartialEq for ConstraintFlags {
    fn eq(&self, o: &Self) -> bool {
        o.cfm == self.cfm
            && o.valid == self.valid
            && o.active == self.active
            && o.disabled == self.disabled
            && o.redundant == self.redundant
            && o.broken == self.broken
            && o.mode == self.mode
    }
}

impl ConstraintFlags {
    /// A LOCK row whose variables are set: `ChConstraintTwo::SetVariables` calls `SetValid(true)`.
    pub fn valid() -> Self {
        let mut flags = Self::default();
        flags.set_valid(true);
        flags
    }

    /// `SetMode` on a copy.
    pub fn with_mode(mut self, mode: ConstraintMode) -> Self {
        self.set_mode(mode);
        self
    }

    /// `SetDisabled` on a copy.
    pub fn with_disabled(mut self, on: bool) -> Self {
        self.set_disabled(on);
        self
    }

    /// `SetComplianceTerm` on a copy, or None for a negative or non-finite term.
    pub fn with_compliance(mut self, cfm: f64) -> Option<Self> {
        self.set_compliance(cfm).then_some(self)
    }

    fn update_active(&mut self) {
        self.active = self.valid
            && !self.disabled
            && !self.redundant
            && !self.broken
            && self.mode != ConstraintMode::Free;
    }

    pub fn is_valid(&self) -> bool {
        self.valid
    }
    pub fn set_valid(&mut self, on: bool) {
        self.valid = on;
        self.update_active();
    }
    pub fn is_disabled(&self) -> bool {
        self.disabled
    }
    pub fn set_disabled(&mut self, on: bool) {
        self.disabled = on;
        self.update_active();
    }
    pub fn is_redundant(&self) -> bool {
        self.redundant
    }
    pub fn set_redundant(&mut self, on: bool) {
        self.redundant = on;
        self.update_active();
    }
    pub fn is_broken(&self) -> bool {
        self.broken
    }
    pub fn set_broken(&mut self, on: bool) {
        self.broken = on;
        self.update_active();
    }
    pub fn mode(&self) -> ConstraintMode {
        self.mode
    }
    pub fn set_mode(&mut self, mode: ConstraintMode) {
        self.mode = mode;
        self.update_active();
    }
    /// `IsUnilateral`: true for UNILATERAL only, not for FRICTION.
    pub fn is_unilateral(&self) -> bool {
        self.mode == ConstraintMode::Unilateral
    }
    pub fn is_active(&self) -> bool {
        self.active
    }
    /// `SetActive`: overrides the cached flag until the next setter.
    pub fn set_active(&mut self, on: bool) {
        self.active = on;
    }
    /// `GetComplianceTerm`, the cfm_i term.
    pub fn compliance(&self) -> f64 {
        self.cfm
    }
    /// `SetComplianceTerm`. A negative or non-finite term is rejected and
    /// the old one kept.
    pub fn set_compliance(&mut self, cfm: f64) -> bool {
        if !(cfm.is_finite() && cfm >= 0.) {
            return false;
        }
        self.cfm = cfm;
        true
    }
}

/// Most rows a mask holds.
pub const MAX_ROWS: usize = 4096;

/// `ChLinkMask`: an ordered list of constraint rows.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LinkMask {
    rows: Vec<ConstraintFlags>,
}

impl LinkMask {
    /// `ChLinkMask(n)`: `n` default rows, at most [MAX_ROWS].
    pub fn new(n: usize) -> Option<Self> {
        (n <= MAX_ROWS).then(|| Self {
            rows: vec![ConstraintFlags::default(); n],
        })
    }

    /// `ChLinkMaskLF()`: seven rows for x, y, z and the four quaternion
    /// components e0 to e3.
    pub fn lf() -> Self {
        Self {
            rows: vec![ConstraintFlags::default(); 7],
        }
    }

    /// `ChLinkMaskLF::SetLockMask`: LOCK or FREE for x, y, z, e0, e1, e2,
    /// e3. A mask with other than seven rows is rejected unchanged.
    pub fn set_lock_mask(&mut self, lock: [bool; 7]) -> bool {
        if self.rows.len() != 7 {
            return false;
        }
        for (row, on) in self.rows.iter_mut().zip(lock) {
            row.set_mode(if on {
                ConstraintMode::Lock
            } else {
                ConstraintMode::Free
            });
        }
        true
    }

    /// `operator=` and the copy constructor: every flag of every row,
    /// the active flag included.
    pub fn copy_from(&mut self, other: &Self) {
        self.rows.clone_from(&other.rows);
    }

    /// `GetNumConstraints`.
    pub fn len(&self) -> usize {
        self.rows.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    /// `SetNumConstraints`: a different count replaces every row by a
    /// default row; the same count keeps them. Above [MAX_ROWS] it is
    /// rejected unchanged.
    pub fn set_len(&mut self, n: usize) -> bool {
        if n > MAX_ROWS {
            return false;
        }
        if n != self.rows.len() {
            self.rows = vec![ConstraintFlags::default(); n];
        }
        true
    }

    /// `AddConstraint`: append a row, unless the mask is full.
    pub fn add(&mut self, row: ConstraintFlags) -> bool {
        if self.rows.len() >= MAX_ROWS {
            return false;
        }
        self.rows.push(row);
        true
    }

    /// `GetConstraint`, with a range check the C++ leaves to an assert.
    pub fn row(&self, i: usize) -> Option<&ConstraintFlags> {
        self.rows.get(i)
    }

    pub fn row_mut(&mut self, i: usize) -> Option<&mut ConstraintFlags> {
        self.rows.get_mut(i)
    }

    /// `GetActiveConstraint`: the index of the `k`-th active row.
    pub fn active_row(&self, k: usize) -> Option<usize> {
        self.rows
            .iter()
            .enumerate()
            .filter(|(_, r)| r.active)
            .nth(k)
            .map(|(i, _)| i)
    }

    /// `IsEqual`: the same count and equal rows.
    pub fn is_equal(&self, other: &Self) -> bool {
        self == other
    }

    /// `GetNumConstraintsActive`.
    pub fn active(&self) -> usize {
        self.rows.iter().filter(|r| r.active).count()
    }

    /// `GetNumConstraintsUnilateralActive`.
    pub fn unilateral_active(&self) -> usize {
        self.rows
            .iter()
            .filter(|r| r.active && r.is_unilateral())
            .count()
    }

    /// `GetNumConstraintsBilateralActive`: active rows that are not
    /// UNILATERAL, FRICTION rows included.
    pub fn bilateral_active(&self) -> usize {
        self.active() - self.unilateral_active()
    }

    /// `SetAllDisabled`: the number of rows whose flag changed.
    pub fn set_all_disabled(&mut self, on: bool) -> usize {
        let mut count = 0;
        for row in self.rows.iter_mut().filter(|r| r.disabled != on) {
            row.set_disabled(on);
            count += 1;
        }
        count
    }

    /// `SetAllBroken`: the number of rows whose flag changed.
    pub fn set_all_broken(&mut self, on: bool) -> usize {
        let mut count = 0;
        for row in self.rows.iter_mut().filter(|r| r.broken != on) {
            row.set_broken(on);
            count += 1;
        }
        count
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn active_flag_follows_every_setter() {
        let mut r = ConstraintFlags::default();
        assert!(r.is_active() && !r.is_valid());
        r.set_mode(ConstraintMode::Lock);
        assert!(!r.is_active());
        r.set_valid(true);
        assert!(r.is_active());
        r.set_mode(ConstraintMode::Free);
        assert!(!r.is_active());
        r.set_active(true);
        assert!(r.is_active());
        assert!(!r.set_compliance(-1.));
        assert_eq!(r.compliance(), 0.);
        let mut m = LinkMask::lf();
        assert!(LinkMask::new(MAX_ROWS + 1).is_none());
        assert!(!m.set_len(MAX_ROWS + 1));
        assert_eq!(m.len(), 7);
        let mut c = LinkMask::default();
        m.row_mut(0).unwrap().set_valid(true);
        m.row_mut(1).unwrap().set_active(false);
        c.copy_from(&m);
        assert!(c.is_equal(&m));
        assert!(!c.row(1).unwrap().is_active());
    }
}
