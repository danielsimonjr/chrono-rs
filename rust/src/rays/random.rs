//! The random numbers of a pixel, equal on the CPU and in WGSL.

/// A 32-bit permuted congruential generator. cuRAND is not portable, so the
/// noise of an image differs from the one of the C++ program. Its statistics
/// do not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Random(u32);

impl Random {
    /// An independent stream for each pixel of a frame.
    pub fn new(seed: u32, pixel: u32) -> Self {
        Self(seed.wrapping_add(pixel.wrapping_mul(0x9e37_79b9)))
    }

    /// The stream that starts after this state.
    pub(crate) fn from_state(state: u32) -> Self {
        Self(state)
    }

    /// The next 32 random bits.
    pub(crate) fn bits(&mut self) -> u32 {
        self.0 = (self.0.wrapping_mul(747_796_405)).wrapping_add(2_891_336_453);
        let x = ((self.0 >> ((self.0 >> 28) + 4)) ^ self.0).wrapping_mul(277_803_737);
        (x >> 22) ^ x
    }

    /// A multiple of 2⁻²⁴ in (0, 1], the range of `curand_uniform`.
    pub fn uniform(&mut self) -> f64 {
        f64::from((self.bits() >> 8) + 1) / f64::from(1 << 24)
    }
}
