//! Portable random stream of the lidar, camera and physics-based camera
//! filters, which stand in for the curand streams of the CUDA kernels.
//! The noise models of the dynamic sensors (ChNoiseModel) reproduce the C++
//! sequence exactly and live in `sensor::noise_model`.

/// Modulus `2³¹ − 1` of the minimal standard generators.
pub const MODULUS: u32 = 2_147_483_647;

/// Lehmer (Park-Miller) generator `x ← A x mod (2³¹ − 1)` of libstdc++'s `std::linear_congruential_engine`, with its
/// seeding and `generate_canonical<double, 53>`. [`Minstd`] is `std::minstd_rand`, [`Minstd0`] is
/// `std::minstd_rand0`. The sensor noise models, the phases of the random terrain surface and the start vectors of
/// the Lanczos solver share it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lehmer<const A: u32>(pub(crate) u32);

/// `std::minstd_rand` (multiplier 48271).
pub type Minstd = Lehmer<48_271>;
/// `std::minstd_rand0` (multiplier 16807).
pub type Minstd0 = Lehmer<16_807>;

impl<const A: u32> Lehmer<A> {
    /// The state of `seed(seed)`: a seed that is a multiple of 2³¹ − 1 starts from one.
    pub fn new(seed: u32) -> Self {
        Self((seed % MODULUS).max(1))
    }

    /// The value that the stream output of `std::linear_congruential_engine` writes, and the seed that restores it.
    pub fn state(&self) -> u32 {
        self.0
    }

    /// Next raw value in `[1, 2³¹ − 2]`.
    pub fn next_u32(&mut self) -> u32 {
        self.0 = (u64::from(self.0) * u64::from(A) % u64::from(MODULUS)) as u32;
        self.0
    }

    /// `generate_canonical<float, 24>`: one engine value makes one float in `[0, 1)`.
    pub fn canonical_single(&mut self) -> f32 {
        let value = (self.next_u32() - 1) as f32 / (MODULUS - 1) as f32;
        value.min(1f32.next_down())
    }

    /// `generate_canonical<double, 53>`: two engine values make one double in `[0, 1)`.
    pub fn canonical(&mut self) -> f64 {
        const RANGE: f64 = (MODULUS - 1) as f64;
        let low = f64::from(self.next_u32() - 1);
        let high = f64::from(self.next_u32() - 1);
        let value = (low + high * RANGE) / (RANGE * RANGE);
        if value >= 1. {
            1f64.next_down()
        } else {
            value
        }
    }
}

// The stream of the filters keeps the raw seed of its caller until the first draw, then the state of `Minstd`.
// Explicit Box-Muller sampling avoids relying on the implementation-defined sequence of std::normal_distribution.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Generator(pub(crate) u32);

impl Generator {
    fn uniform(&mut self) -> f64 {
        self.0 = Minstd::new(self.0).next_u32();
        f64::from(self.0) / f64::from(MODULUS)
    }

    pub(crate) fn gaussian(&mut self) -> f64 {
        (-2. * self.uniform().ln()).sqrt() * (std::f64::consts::TAU * self.uniform()).cos()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn engines_follow_the_standard() {
        // The C++ standard requires the 10000th value of a default-seeded engine.
        let mut rand = Minstd::new(1);
        let mut rand0 = Minstd0::new(1);
        for _ in 1..10_000 {
            rand.next_u32();
            rand0.next_u32();
        }
        assert_eq!(rand.next_u32(), 399_268_537);
        assert_eq!(rand0.next_u32(), 1_043_618_065);
        assert_eq!(Minstd0::new(MODULUS), Minstd0::new(0));
        // The filter stream: a raw seed of zero or of the modulus draws as seed one.
        let mut a = Generator(0);
        let mut b = Generator(MODULUS);
        assert_eq!(a.uniform(), b.uniform());
        assert_eq!(a.0, 48_271);
    }
}
