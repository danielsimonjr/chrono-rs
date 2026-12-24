//! Chrono scalar random distributions with explicit, reproducible streams.
//!
//! Each `Random` owns an MT19937 engine and a cached standard normal variate.
//! Use one per distribution for independent sequences, like the private
//! generators in Chrono. The sampling algorithms target Linux libstdc++.
//! Other C++ libraries may combine random words or transform draws differently,
//! and transcendental functions can vary slightly across platforms.

const N: usize = 624;

/// Seeded equivalent of `ChRandom`, independent of particles and sensors.
#[derive(Clone, Debug)]
pub struct Random {
    state: [u32; N],
    cursor: usize,
    spare: Option<f64>,
}

impl Random {
    pub fn new(seed: u32) -> Self {
        let mut state = [0; N];
        state[0] = seed;
        for i in 1..N {
            let prev = state[i - 1];
            state[i] = 1_812_433_253u32
                .wrapping_mul(prev ^ (prev >> 30))
                .wrapping_add(i as u32);
        }
        Self {
            state,
            cursor: 0,
            spare: None,
        }
    }

    /// Restart the stream and discard any unused normal variate.
    pub fn reseed(&mut self, seed: u32) {
        *self = Self::new(seed);
    }

    /// Match the double parameter of `ChRandom::SetSeed`, truncating its
    /// fractional part. Accept only the portable range `[0, 2^32)`.
    /// Invalid inputs preserve both the stream and the normal cache.
    pub fn set_seed(&mut self, seed: f64) -> bool {
        if !(0.0..4_294_967_296.).contains(&seed) {
            return false;
        }
        self.reseed(seed as u32);
        true
    }

    /// Advance one word of the MT19937 recurrence in a circular buffer: the raw
    /// output of `std::mt19937`.
    pub(crate) fn word(&mut self) -> u32 {
        let i = self.cursor;
        self.cursor = (i + 1) % N;
        let joined = (self.state[i] & 0x8000_0000) | (self.state[self.cursor] & 0x7fff_ffff);
        let mut x = self.state[(i + 397) % N] ^ (joined >> 1);
        if joined & 1 != 0 {
            x ^= 0x9908_b0df;
        }
        self.state[i] = x;
        x ^= x >> 11;
        x ^= (x << 7) & 0x9d2c_5680;
        x ^= (x << 15) & 0xefc6_0000;
        x ^ (x >> 18)
    }

    /// Uniform draw in `[0, 1)`, using the first word as the low 32 bits.
    pub fn get(&mut self) -> f64 {
        let low = u64::from(self.word());
        let high = u64::from(self.word());
        let value = ((high << 32) | low) as f64 / 18_446_744_073_709_551_616.;
        value.min(1f64.next_down())
    }

    fn normal(&mut self) -> f64 {
        if let Some(x) = self.spare.take() {
            return x;
        }
        // Marsaglia polar method, returning the Y component first.
        loop {
            let x = 2. * self.get() - 1.;
            let y = 2. * self.get() - 1.;
            let r2 = x * x + y * y;
            if r2 > 0. && r2 <= 1. {
                let scale = (-2. * r2.ln() / r2).sqrt();
                self.spare = Some(x * scale);
                return y * scale;
            }
        }
    }
}

/// Validated scalar distribution. Generators may share a distribution
/// without sharing sampling state.
#[derive(Clone, Debug)]
pub struct Distribution(Law);

#[derive(Clone, Debug)]
enum Law {
    Constant(f64),
    Uniform(f64, f64),
    Normal(f64, f64),
    Weibull(f64, f64),
    Zhang(f64, f64),
    Table {
        // The input ordinates cannot be recovered from the normalized CDF.
        points: Vec<[f64; 2]>,
        x: Vec<f64>,
        cdf: Vec<f64>,
        // Only continuous tables have a lower interpolation endpoint.
        start: Option<f64>,
    },
}

impl Distribution {
    /// A constant draw consumes no random numbers.
    pub fn constant(value: f64) -> Option<Self> {
        value.is_finite().then_some(Self(Law::Constant(value)))
    }

    pub fn uniform(min: f64, max: f64) -> Option<Self> {
        (min <= max && (max - min).is_finite()).then_some(Self(Law::Uniform(min, max)))
    }

    pub fn normal(mean: f64, std_dev: f64) -> Option<Self> {
        (mean.is_finite() && std_dev.is_finite() && std_dev > 0.)
            .then_some(Self(Law::Normal(mean, std_dev)))
    }

    pub fn weibull(shape: f64, scale: f64) -> Option<Self> {
        (shape.is_finite() && shape > 0. && scale.is_finite() && scale > 0.)
            .then_some(Self(Law::Weibull(shape, scale)))
    }

    /// Modified exponential size distribution with `average > minimum >= 0`.
    pub fn zhang(average: f64, minimum: f64) -> Option<Self> {
        let rate = 1. / (average - minimum);
        (minimum >= 0. && rate > 0. && rate.is_finite() && (minimum + rate.recip()).is_finite())
            .then_some(Self(Law::Zhang(minimum, rate)))
    }

    /// The normal law's mean and standard deviation.
    pub fn normal_parameters(&self) -> Option<(f64, f64)> {
        match self.0 {
            Law::Normal(mean, deviation) => Some((mean, deviation)),
            _ => None,
        }
    }

    /// The Weibull law's shape and scale.
    pub fn weibull_parameters(&self) -> Option<(f64, f64)> {
        match self.0 {
            Law::Weibull(shape, scale) => Some((shape, scale)),
            _ => None,
        }
    }

    /// The Zhang law's average and minimum size. Chrono recovers the
    /// average from the stored rate, which can round differently from the input.
    pub fn zhang_parameters(&self) -> Option<(f64, f64)> {
        match self.0 {
            Law::Zhang(minimum, rate) => Some((minimum + 1. / rate, minimum)),
            _ => None,
        }
    }

    /// Increasing abscissae and nonnegative probability densities. Chrono
    /// integrates adjacent points as trapezoids and assigns their cumulative
    /// probabilities to the interval midpoints.
    pub fn continuum(points: &[[f64; 2]]) -> Option<Self> {
        Self::table(points, true)
    }

    /// Arbitrarily ordered values and their nonnegative weights.
    pub fn discrete(points: &[[f64; 2]]) -> Option<Self> {
        Self::table(points, false)
    }

    fn table(points: &[[f64; 2]], continuous: bool) -> Option<Self> {
        let n = points.len();
        if n == 0
            || (continuous && n < 2)
            || n > 1_000_000
            || !points
                .iter()
                .all(|&[x, w]| x.is_finite() && w.is_finite() && w >= 0.)
        {
            return None;
        }
        let mut x = Vec::with_capacity(n);
        let mut cdf = Vec::with_capacity(n);
        let mut total = 0.;
        if continuous {
            for pair in points.windows(2) {
                let [a, w] = pair[0];
                let [b, v] = pair[1];
                let mid = 0.5 * (a + b);
                if b <= a || !mid.is_finite() {
                    return None;
                }
                total += 0.5 * (w + v) * (b - a);
                x.push(mid);
                cdf.push(total);
            }
        } else {
            for &[value, weight] in points {
                total += weight;
                x.push(value);
                cdf.push(total);
            }
        }
        if !total.is_finite() || !total.recip().is_finite() {
            return None;
        }
        for y in &mut cdf {
            *y *= 1. / total;
        }
        if continuous {
            x.push(points[n - 1][0]);
            cdf.push(1.);
        } else {
            cdf[n - 1] = 1.;
        }
        Some(Self(Law::Table {
            points: points.to_vec(),
            x,
            cdf,
            start: continuous.then_some(points[0][0]),
        }))
    }

    /// Original ordinate pairs before integration or normalization. For
    /// discrete laws these are the values and their unnormalized weights.
    pub fn probability_points(&self) -> Option<&[[f64; 2]]> {
        match &self.0 {
            Law::Table { points, .. } => Some(points),
            _ => None,
        }
    }

    /// Normalized CDF for tabulated laws, with midpoints followed by the last
    /// abscissa for continuum and the original values for discrete.
    pub fn cdf(&self) -> Option<(&[f64], &[f64])> {
        match &self.0 {
            Law::Table { x, cdf, .. } => Some((x, cdf)),
            _ => None,
        }
    }

    /// Invert a tabulated law using Chrono's left-open, right-closed bins.
    /// As in ChDiscreteDistribution, an exact zero draw returns zero.
    pub fn quantile(&self, probability: f64) -> Option<f64> {
        let Law::Table { x, cdf, start, .. } = &self.0 else {
            return None;
        };
        if !(0.0..=1.0).contains(&probability) {
            return None;
        }
        if probability == 0. {
            // Avoid 0/0 for a zero-area first continuum interval.
            return Some(start.unwrap_or(0.));
        }
        let i = cdf.partition_point(|&y| y < probability);
        let Some(first) = start else {
            return Some(x[i]);
        };
        let (x0, y0) = if i == 0 {
            (*first, 0.)
        } else {
            (x[i - 1], cdf[i - 1])
        };
        let value = x0 + ((probability - y0) / (cdf[i] - y0)) * (x[i] - x0);
        value.is_finite().then_some(value)
    }

    /// Draw from the supplied stream. The normal cache belongs to the stream.
    /// Numerical overflow returns `None` after consuming the draw.
    pub fn sample(&self, rng: &mut Random) -> Option<f64> {
        let value = match self.0 {
            Law::Constant(value) => value,
            Law::Uniform(a, b) => rng.get() * (b - a) + a,
            Law::Normal(mean, deviation) => rng.normal() * deviation + mean,
            Law::Weibull(shape, scale) => scale * (-(1. - rng.get()).ln()).powf(1. / shape),
            Law::Zhang(minimum, rate) => minimum + (1. / rate) * -rng.get().max(1e-100).ln(),
            Law::Table { .. } => return self.quantile(rng.get()),
        };
        value.is_finite().then_some(value)
    }
}
