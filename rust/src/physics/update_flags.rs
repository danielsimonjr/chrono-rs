//! `UpdateFlags` of src/chrono/physics/ChUpdateFlags.h: the bit set that selects the work of an Update call. The
//! rigid world refreshes everything in each step, so no Rust update takes the flags; they are kept for callers that
//! mirror C++ code.
use std::ops::{BitAnd, BitAndAssign, BitOr, BitOrAssign, BitXor, BitXorAssign, Not};

/// `UpdateFlags`, an 8-bit set (`enum class UpdateFlags : uint8_t`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct UpdateFlags(pub u8);

impl UpdateFlags {
    /// `UpdateFlags::NONE`.
    pub const NONE: Self = Self(0);
    /// `UpdateFlags::DYNAMICS`, bit 0.
    pub const DYNAMICS: Self = Self(1);
    /// `UpdateFlags::JACOBIANS`, bit 1.
    pub const JACOBIANS: Self = Self(1 << 1);
    /// `UpdateFlags::VISUAL_ASSETS`, bit 2.
    pub const VISUAL_ASSETS: Self = Self(1 << 2);
    /// `UpdateFlags::UPDATE_ALL`: dynamics, Jacobians and visual assets.
    pub const UPDATE_ALL: Self = Self(Self::DYNAMICS.0 | Self::JACOBIANS.0 | Self::VISUAL_ASSETS.0);
    /// `UpdateFlags::UPDATE_ALL_NO_VISUAL`: dynamics and Jacobians.
    pub const UPDATE_ALL_NO_VISUAL: Self = Self(Self::DYNAMICS.0 | Self::JACOBIANS.0);

    /// `has_flag(flags, flag)`: whether the two sets share a bit.
    pub fn has_flag(self, flag: Self) -> bool {
        self.0 & flag.0 != 0
    }
}

impl BitOr for UpdateFlags {
    type Output = Self;
    /// `operator|`.
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl BitAnd for UpdateFlags {
    type Output = Self;
    /// `operator&`.
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

impl BitXor for UpdateFlags {
    type Output = Self;
    /// `operator^`.
    fn bitxor(self, rhs: Self) -> Self {
        Self(self.0 ^ rhs.0)
    }
}

impl Not for UpdateFlags {
    type Output = Self;
    /// `operator~`: all eight bits flipped, as the cast of `~` to `uint8_t`.
    fn not(self) -> Self {
        Self(!self.0)
    }
}

impl BitOrAssign for UpdateFlags {
    /// `operator|=`.
    fn bitor_assign(&mut self, rhs: Self) {
        *self = *self | rhs;
    }
}

impl BitAndAssign for UpdateFlags {
    /// `operator&=`.
    fn bitand_assign(&mut self, rhs: Self) {
        *self = *self & rhs;
    }
}

impl BitXorAssign for UpdateFlags {
    /// `operator^=`.
    fn bitxor_assign(&mut self, rhs: Self) {
        *self = *self ^ rhs;
    }
}
