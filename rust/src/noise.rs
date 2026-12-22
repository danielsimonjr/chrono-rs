//! Portable random stream of the lidar, camera and physics-based camera
//! filters, which stand in for the curand streams of the CUDA kernels.
//! The noise models of the dynamic sensors (ChNoiseModel) reproduce the C++
//! sequence exactly and live in `sensor::noise_model`.

// Same engine as std::minstd_rand. Explicit Box–Muller sampling avoids relying
// on the implementation-defined sequence of std::normal_distribution.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Generator(pub(crate) u32);

impl Generator {
    fn uniform(&mut self) -> f64 {
        const MOD: u64 = 2_147_483_647;
        self.0 = ((u64::from(self.0) % MOD).max(1) * 48_271 % MOD) as u32;
        f64::from(self.0) / MOD as f64
    }

    pub(crate) fn gaussian(&mut self) -> f64 {
        (-2. * self.uniform().ln()).sqrt() * (std::f64::consts::TAU * self.uniform()).cos()
    }
}
