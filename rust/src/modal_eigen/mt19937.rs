//! The 32-bit Mersenne Twister of `std::mt19937`, so that the start vectors of
//! the iterations match those of the C++ code.

const N: usize = 624;
const M: usize = 397;

/// `std::mt19937` with its default seed 5489.
#[derive(Clone, Debug)]
pub struct Mt19937 {
    state: [u32; N],
    index: usize,
}

impl Mt19937 {
    /// Generator with the default seed of `std::mt19937`.
    pub fn new() -> Self {
        Self::with_seed(5489)
    }

    pub fn with_seed(seed: u32) -> Self {
        let mut state = [0u32; N];
        state[0] = seed;
        for i in 1..N {
            state[i] = 1812433253u32
                .wrapping_mul(state[i - 1] ^ (state[i - 1] >> 30))
                .wrapping_add(i as u32);
        }
        Self { state, index: N }
    }

    /// Next 32-bit output (`generator()` in C++).
    pub fn next_u32(&mut self) -> u32 {
        if self.index >= N {
            for i in 0..N {
                let y = (self.state[i] & 0x8000_0000) | (self.state[(i + 1) % N] & 0x7fff_ffff);
                let mut x = self.state[(i + M) % N] ^ (y >> 1);
                if y & 1 != 0 {
                    x ^= 0x9908_b0df;
                }
                self.state[i] = x;
            }
            self.index = 0;
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^ (y >> 18)
    }

    /// `2.0 * generator() / generator.max() - 1`, a value in [-1, 1].
    pub fn uniform_signed(&mut self) -> f64 {
        2.0 * f64::from(self.next_u32()) / f64::from(u32::MAX) - 1.
    }
}

impl Default for Mt19937 {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_check_value() {
        let mut g = Mt19937::new();
        let mut last = 0;
        for _ in 0..10000 {
            last = g.next_u32();
        }
        assert_eq!(last, 4123659995);
    }
}
