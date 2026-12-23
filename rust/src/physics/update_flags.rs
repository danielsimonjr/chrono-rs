//! `UpdateFlags` from src/chrono/physics/ChUpdateFlags.h: the bit set that
//! selects the work of `ChPhysicsItem::Update`.
//!
//! In the compiled tree only VISUAL_ASSETS is ever tested: `ChObj::Update`
//! refreshes the visual model and the cameras, `ChSystem::Update` notifies
//! the visual system, and ChLinkLockGear and ChLinkLockPulley re-place
//! their markers. DYNAMICS and JACOBIANS are carried and combined but no
//! C++ code branches on them.

use core::ops::{BitAnd, BitAndAssign, BitOr, BitOrAssign, BitXor, BitXorAssign, Not};

/// `enum class UpdateFlags : uint8_t`. Any of the 256 bit patterns is a
/// value, as the C++ operators produce them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct UpdateFlags(pub u8);

impl UpdateFlags {
    pub const NONE: Self = Self(0);
    pub const DYNAMICS: Self = Self(1);
    pub const JACOBIANS: Self = Self(1 << 1);
    pub const VISUAL_ASSETS: Self = Self(1 << 2);
    pub const UPDATE_ALL: Self = Self(1 | 1 << 1 | 1 << 2);
    pub const UPDATE_ALL_NO_VISUAL: Self = Self(1 | 1 << 1);

    /// `has_flag(flags, flag)`: true when the two share any bit. So
    /// `has_flag(f, NONE)` is always false and `has_flag(DYNAMICS,
    /// UPDATE_ALL)` is true.
    pub const fn has(self, flag: Self) -> bool {
        self.0 & flag.0 != 0
    }
}

impl BitOr for UpdateFlags {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl BitAnd for UpdateFlags {
    type Output = Self;
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

impl BitXor for UpdateFlags {
    type Output = Self;
    fn bitxor(self, rhs: Self) -> Self {
        Self(self.0 ^ rhs.0)
    }
}

/// `operator~` flips all eight bits, including the five unnamed ones.
impl Not for UpdateFlags {
    type Output = Self;
    fn not(self) -> Self {
        Self(!self.0)
    }
}

impl BitOrAssign for UpdateFlags {
    fn bitor_assign(&mut self, rhs: Self) {
        *self = *self | rhs;
    }
}

impl BitAndAssign for UpdateFlags {
    fn bitand_assign(&mut self, rhs: Self) {
        *self = *self & rhs;
    }
}

impl BitXorAssign for UpdateFlags {
    fn bitxor_assign(&mut self, rhs: Self) {
        *self = *self ^ rhs;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn has_flag_tests_any_shared_bit() {
        let f = UpdateFlags::UPDATE_ALL_NO_VISUAL;
        assert!(!f.has(UpdateFlags::VISUAL_ASSETS));
        assert!(f.has(UpdateFlags::UPDATE_ALL));
        assert!(!UpdateFlags::UPDATE_ALL.has(UpdateFlags::NONE));
        let mut g = UpdateFlags::NONE;
        g |= UpdateFlags::VISUAL_ASSETS;
        g ^= UpdateFlags::UPDATE_ALL;
        assert_eq!(g, UpdateFlags::UPDATE_ALL_NO_VISUAL);
        g &= !UpdateFlags::DYNAMICS;
        assert_eq!(g, UpdateFlags::JACOBIANS);
        assert_eq!((!UpdateFlags::NONE).0, 255);
    }
}
