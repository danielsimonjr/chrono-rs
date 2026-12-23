//! ChNoiseNone, ChNoiseNormal, ChNoiseNormalDrift and ChNoiseRandomWalks with
//! the exact random sequence of `std::minstd_rand` and the GCC libstdc++
//! distributions. Chrono seeds each generator from the clock; here the seed
//! is explicit, so a run can be repeated. Values keep the units of the data
//! they perturb.

use crate::math::Vec3;

pub use crate::noise::Minstd;
use crate::noise::MODULUS;
// Largest number of random walk substeps in one call.
const WALK_LIMIT: f64 = 1e7;

/// `std::minstd_rand` with libstdc++'s distributions: Marsaglia polar normals and the downscaling
/// `uniform_int_distribution`.
impl Minstd {
    /// Both variates of one Marsaglia polar draw: the returned one and the
    /// one that a `std::normal_distribution` object keeps for its next call.
    pub fn polar(&mut self) -> (f64, f64) {
        loop {
            let x = 2. * self.canonical() - 1.;
            let y = 2. * self.canonical() - 1.;
            let r2 = x * x + y * y;
            if r2 <= 1. && r2 != 0. {
                let scale = (-2. * r2.ln() / r2).sqrt();
                return (y * scale, x * scale);
            }
        }
    }

    /// One value of a freshly constructed `std::normal_distribution(mean, stdev)`.
    pub fn normal(&mut self, mean: f64, stdev: f64) -> f64 {
        self.polar().0 * stdev + mean
    }

    /// One value of `std::uniform_int_distribution<int>(-1, 1)`.
    pub fn sign(&mut self) -> i32 {
        self.uniform(2) as i32 - 1
    }
}

/// The parts of libstdc++ that draw integers from a Lehmer engine.
impl<const A: u32> crate::noise::Lehmer<A> {
    /// One value of `std::uniform_int_distribution` over `[0, range]` with
    /// the two-division downscaling of libstdc++, which applies because the
    /// engine range `2³¹ − 3` is not a full word. A larger `range` gives a
    /// raw value of that engine range, as for an equal one.
    pub fn uniform(&mut self, range: u64) -> u64 {
        const ENGINE: u64 = (MODULUS - 2) as u64;
        if range >= ENGINE {
            return u64::from(self.next_u32() - 1);
        }
        let scaling = ENGINE / (range + 1);
        let past = (range + 1) * scaling;
        loop {
            let value = u64::from(self.next_u32() - 1);
            if value < past {
                return value / scaling;
            }
        }
    }

    /// `std::shuffle` of libstdc++. While the square of the length fits
    /// the engine range (up to 46,340 items), one draw places two items and
    /// an even length first swaps the second item alone. Returns `None`
    /// for a slice longer than the engine range, which needs upscaling.
    pub fn shuffle<T>(&mut self, items: &mut [T]) -> Option<()> {
        const ENGINE: u64 = (MODULUS - 2) as u64;
        let n = items.len() as u64;
        if n == 0 {
            return Some(());
        }
        if n > ENGINE {
            return None;
        }
        if ENGINE / n >= n {
            let mut i = 1;
            if n.is_multiple_of(2) {
                items.swap(1, self.uniform(1) as usize);
                i = 2;
            }
            while i < items.len() {
                let bound = i as u64 + 1;
                // __gen_two_uniform_ints(bound, bound + 1).
                let x = self.uniform(bound * (bound + 1) - 1);
                items.swap(i, (x / (bound + 1)) as usize);
                items.swap(i + 1, (x % (bound + 1)) as usize);
                i += 2;
            }
        } else {
            for i in 1..items.len() {
                items.swap(i, self.uniform(i as u64) as usize);
            }
        }
        Some(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    None,
    Normal {
        mean: Vec3,
        stdev: Vec3,
    },
    Drift {
        rate: f64,
        mean: Vec3,
        stdev: Vec3,
        drift_bias: f64,
        tau_drift: f64,
        bias: Vec3,
    },
    Walk {
        mean: f32,
        sigma: f32,
        step: f64,
        max_velocity: f64,
        max_acceleration: f64,
        last: f32,
        position: Vec3,
        velocity: Vec3,
    },
}

/// One ChNoiseModel with its generator state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NoiseModel {
    rng: Minstd,
    kind: Kind,
}

fn finite_vector(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn nonnegative(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite() && *v >= 0.)
}

impl Default for NoiseModel {
    fn default() -> Self {
        Self::none()
    }
}

impl NoiseModel {
    /// ChNoiseNone: data passes unchanged.
    pub fn none() -> Self {
        Self {
            rng: Minstd::new(1),
            kind: Kind::None,
        }
    }

    /// ChNoiseNormal(mean, stdev). Each call adds one independent normal value
    /// per axis. Standard deviations must be finite and not negative.
    pub fn normal(seed: u32, mean: Vec3, stdev: Vec3) -> Option<Self> {
        (finite_vector(mean) && nonnegative(&[stdev.x, stdev.y, stdev.z])).then_some(Self {
            rng: Minstd::new(seed),
            kind: Kind::Normal { mean, stdev },
        })
    }

    /// ChNoiseNormalDrift(updateRate, mean, stdev, drift_bias, tau_drift).
    /// The bias makes a random walk with the standard deviation
    /// `drift_bias / sqrt(updateRate tau_drift)` per call. A bias or time
    /// constant that does not exceed the machine epsilon disables it.
    pub fn normal_drift(
        seed: u32,
        update_rate: f64,
        mean: Vec3,
        stdev: Vec3,
        drift_bias: f64,
        tau_drift: f64,
    ) -> Option<Self> {
        let valid = finite_vector(mean)
            && nonnegative(&[stdev.x, stdev.y, stdev.z, drift_bias, tau_drift])
            && update_rate.is_finite()
            && update_rate > 0.;
        let model = Self {
            rng: Minstd::new(seed),
            kind: Kind::Drift {
                rate: update_rate,
                mean,
                stdev,
                drift_bias,
                tau_drift,
                bias: Vec3::ZERO,
            },
        };
        (valid && model.drift_stdev().is_none_or(f64::is_finite)).then_some(model)
    }

    /// ChNoiseRandomWalks(mean, sigma, noise_model_update_rate, max_velocity,
    /// max_acceleration, gps_reference). The walk integrates a clamped
    /// acceleration (m/s²) twice with steps of `1 / update_rate` seconds and
    /// limits the speed in m/s. Like Chrono, the mean has no effect and the
    /// reference is not needed.
    pub fn random_walks(
        seed: u32,
        mean: f32,
        sigma: f32,
        update_rate: f32,
        max_velocity: f64,
        max_acceleration: f64,
    ) -> Option<Self> {
        let step = f64::from(1. / update_rate);
        let valid = mean.is_finite()
            && nonnegative(&[f64::from(sigma), max_velocity, max_acceleration])
            && update_rate > 0.
            && step.is_finite()
            && step > 0.;
        valid.then_some(Self {
            rng: Minstd::new(seed),
            kind: Kind::Walk {
                mean,
                sigma,
                step,
                max_velocity,
                max_acceleration,
                last: 0.,
                position: Vec3::ZERO,
                velocity: Vec3::ZERO,
            },
        })
    }

    /// [NoiseModel::random_walks] that also accepts an update rate of zero,
    /// as compiled: Chrono divides by zero (ChNoiseModel.cpp:80 and 99), so
    /// the step is infinite and each call integrates one step over its whole
    /// interval. An infinite or negative rate, negative zero included, still
    /// returns None: the C++ loop never ends (ChNoiseModel.cpp:118). A NaN
    /// rate also returns None: the C++ walk is NaN.
    pub fn random_walks_compiled(
        seed: u32,
        mean: f32,
        sigma: f32,
        update_rate: f32,
        max_velocity: f64,
        max_acceleration: f64,
    ) -> Option<Self> {
        // A negative zero gives a step of minus infinity, which hangs in C++.
        if update_rate != 0. || update_rate.is_sign_negative() {
            return Self::random_walks(
                seed,
                mean,
                sigma,
                update_rate,
                max_velocity,
                max_acceleration,
            );
        }
        let mut model = Self::random_walks(seed, mean, sigma, 1., max_velocity, max_acceleration)?;
        if let Kind::Walk { step, .. } = &mut model.kind {
            *step = f64::INFINITY;
        }
        Some(model)
    }

    /// The constructor without limits: 0.03 m/s and 0.005 m/s².
    pub fn random_walks_default(
        seed: u32,
        mean: f32,
        sigma: f32,
        update_rate: f32,
    ) -> Option<Self> {
        Self::random_walks(seed, mean, sigma, update_rate, 0.03, 0.005)
    }

    fn drift_stdev(&self) -> Option<f64> {
        match self.kind {
            Kind::Drift {
                rate,
                drift_bias,
                tau_drift,
                ..
            } if tau_drift > f64::EPSILON && drift_bias > f64::EPSILON => {
                Some(drift_bias * (1. / (rate * tau_drift)).sqrt())
            }
            _ => None,
        }
    }

    /// Type and parameters: `[0]` for none; `[1, mean xyz, stdev xyz]`;
    /// `[2, update rate, mean xyz, stdev xyz, drift bias, tau]`; or
    /// `[3, mean, sigma, step, maximum speed, maximum acceleration]`.
    pub fn parameters(&self) -> Vec<f64> {
        let v = |v: Vec3| [v.x, v.y, v.z];
        match self.kind {
            Kind::None => vec![0.],
            Kind::Normal { mean, stdev } => {
                [vec![1.], v(mean).to_vec(), v(stdev).to_vec()].concat()
            }
            Kind::Drift {
                rate,
                mean,
                stdev,
                drift_bias,
                tau_drift,
                ..
            } => [
                vec![2., rate],
                v(mean).to_vec(),
                v(stdev).to_vec(),
                vec![drift_bias, tau_drift],
            ]
            .concat(),
            Kind::Walk {
                mean,
                sigma,
                step,
                max_velocity,
                max_acceleration,
                ..
            } => vec![
                3.,
                f64::from(mean),
                f64::from(sigma),
                step,
                max_velocity,
                max_acceleration,
            ],
        }
    }

    /// `AddNoise(data)`. The random walk only adds noise over an interval and
    /// returns the data unchanged here, like Chrono.
    pub fn add_noise(&mut self, data: Vec3) -> Vec3 {
        let drift = self.drift_stdev();
        match &mut self.kind {
            Kind::None | Kind::Walk { .. } => data,
            Kind::Normal { mean, stdev } => {
                // GCC evaluates the three constructor arguments from right to left.
                let z = self.rng.normal(mean.z, stdev.z);
                let y = self.rng.normal(mean.y, stdev.y);
                let x = self.rng.normal(mean.x, stdev.x);
                data + Vec3::new(x, y, z)
            }
            Kind::Drift {
                mean, stdev, bias, ..
            } => {
                let x = self.rng.normal(mean.x, stdev.x);
                let y = self.rng.normal(mean.y, stdev.y);
                let z = self.rng.normal(mean.z, stdev.z);
                let noise = Vec3::new(x, y, z);
                if let Some(s) = drift {
                    // One distribution object: the second value is the cached one.
                    let (first, cached) = self.rng.polar();
                    let third = self.rng.polar().0;
                    *bias += Vec3::new(first * s, cached * s, third * s);
                }
                data + (noise + *bias)
            }
        }
    }

    /// `AddNoise(data, last_ch_time, ch_time)`. The random walk advances from
    /// the end of its previous call to `time` (seconds, single precision as in
    /// Chrono) and adds its accumulated position. The previous time is
    /// unused. Returns None and keeps the state if `time` is not finite or
    /// needs more than ten million substeps.
    pub fn add_noise_interval(&mut self, data: Vec3, _last_time: f32, time: f32) -> Option<Vec3> {
        let Kind::Walk {
            sigma,
            step,
            max_velocity,
            max_acceleration,
            last,
            position,
            velocity,
            ..
        } = &mut self.kind
        else {
            return time.is_finite().then(|| self.add_noise(data));
        };
        let target = f64::from(time);
        if !target.is_finite() || (target - f64::from(*last)) / *step > WALK_LIMIT {
            return None;
        }
        let sigma = f64::from(*sigma);
        let clamp = |v: f64| {
            let v = if v > *max_acceleration {
                *max_acceleration
            } else {
                v
            };
            if v < -*max_acceleration {
                -*max_acceleration
            } else {
                v
            }
        };
        let mut current = f64::from(*last);
        while current < target {
            let dt = step.min(target - current);
            // Chrono draws a sign and then overwrites it with -1.
            self.rng.sign();
            let c = Vec3::new(-position.x, -position.y, -position.z);
            let x = self.rng.normal(sigma * 0.2 * c.x, sigma);
            let y = self.rng.normal(sigma * 0.2 * c.y, sigma);
            let z = self.rng.normal(sigma * 0.2 * c.z, sigma);
            *velocity += Vec3::new(clamp(x), clamp(y), clamp(z)) * dt;
            let speed = velocity.norm();
            if speed > *max_velocity {
                *velocity = *velocity / speed * *max_velocity;
            }
            *position += *velocity * dt;
            current += dt;
        }
        *last = time;
        Some(data + *position)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uniform_rejects_the_draw_at_the_bound() {
        // For [0, 1] libstdc++ rejects the raw draws 2^31 - 3 and 2^31 - 2.
        // Seed the engine so that its first draw is 2^31 - 3: the value is the
        // second draw, scaled.
        let m = u64::from(MODULUS);
        let pow = |mut b: u64, mut e: u64| {
            let mut r = 1;
            while e > 0 {
                if e & 1 == 1 {
                    r = r * b % m;
                }
                b = b * b % m;
                e >>= 1;
            }
            r
        };
        let inverse = pow(16_807, m - 2);
        let seed = ((m - 2) * inverse % m) as u32;
        let mut engine = crate::noise::Minstd0::new(seed);
        let first = engine.next_u32();
        assert_eq!(first, MODULUS - 2);
        let second = u64::from(engine.next_u32() - 1);
        let value = crate::noise::Minstd0::new(seed).uniform(1);
        assert_eq!(value, second / ((u64::from(MODULUS) - 3) / 2));
        assert!(value <= 1);
    }

    #[test]
    fn engine_matches_the_standard_sequence() {
        // The C++ standard requires the 10000th value of a default minstd_rand.
        let mut rng = Minstd::new(1);
        let value = (0..10_000).fold(0, |_, _| rng.next_u32());
        assert_eq!(value, 399_268_537);
        assert_eq!(Minstd::new(MODULUS), Minstd::new(1));
        let mut rng = Minstd::new(5);
        for _ in 0..1000 {
            let u = rng.canonical();
            assert!((0. ..1.).contains(&u));
            assert!((-1..=1).contains(&rng.sign()));
        }
    }

    #[test]
    fn invalid_parameters_are_rejected() {
        assert!(NoiseModel::normal(1, Vec3::ZERO, Vec3::new(-1., 0., 0.)).is_none());
        assert!(NoiseModel::normal(1, Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO).is_none());
        assert!(NoiseModel::normal_drift(1, 0., Vec3::ZERO, Vec3::ZERO, 1., 1.).is_none());
        assert!(NoiseModel::normal_drift(1, 1e-300, Vec3::ZERO, Vec3::ZERO, 1e300, 1.).is_none());
        assert!(NoiseModel::random_walks_default(1, 0., -1., 10.).is_none());
        assert!(NoiseModel::random_walks_default(1, 0., 1., 0.).is_none());
        assert!(NoiseModel::random_walks_default(1, 0., 1., 1e-45).is_none());
        for rate in [f32::INFINITY, -10., f32::NAN, -0.] {
            assert!(NoiseModel::random_walks_default(1, 0., 1., rate).is_none());
            assert!(NoiseModel::random_walks_compiled(1, 0., 1., rate, 0.03, 0.005).is_none());
        }
        let mut walk = NoiseModel::random_walks_default(1, 0., 1., 1000.).unwrap();
        let before = walk;
        assert_eq!(walk.add_noise_interval(Vec3::ZERO, 0., f32::INFINITY), None);
        assert_eq!(walk.add_noise_interval(Vec3::ZERO, 0., 1e5), None);
        assert_eq!(walk, before);
    }

    #[test]
    fn compiled_walk_with_zero_rate_takes_one_step_per_call() {
        assert!(NoiseModel::random_walks(7, 0., 1., 0., 0.03, 0.005).is_none());
        let mut walk = NoiseModel::random_walks_compiled(7, 0., 1., 0., 0.03, 0.005).unwrap();
        // Sigma 1 saturates the 0.005 m/s² clamp: one step of 0.5 s moves
        // each axis by 0.005 0.5², and a second step of 0.75 s by
        // (0.005 0.5 ± 0.005 0.75) 0.75.
        let p = walk.add_noise_interval(Vec3::ZERO, 0., 0.5).unwrap();
        assert_eq!([p.x.abs(), p.y.abs(), p.z.abs()], [0.00125; 3]);
        let q = walk.add_noise_interval(Vec3::ZERO, 0.5, 1.25).unwrap() - p;
        for (a, b) in [(p.x, q.x), (p.y, q.y), (p.z, q.z)] {
            let options = [0.0046875, -0.0009375];
            assert!(options.iter().any(|o| (b * a.signum() - o).abs() < 1e-17));
        }
        // The values of the compiled class with the generator seeded with 7.
        assert_eq!(
            q + p,
            Vec3::new(
                0.005_937_500_000_000_001,
                0.005_937_500_000_000_001,
                -0.00031250000000000017
            )
        );
        // No elapsed time, no step.
        assert_eq!(walk.add_noise_interval(Vec3::ZERO, 1.25, 1.25), Some(q + p));
    }

    #[test]
    fn zero_deviation_returns_the_mean_and_walk_ignores_plain_calls() {
        let mut normal = NoiseModel::normal(3, Vec3::new(1., 2., 3.), Vec3::ZERO).unwrap();
        assert_eq!(normal.add_noise(Vec3::X), Vec3::new(2., 2., 3.));
        let mut walk = NoiseModel::random_walks_default(3, 7., 1., 10.).unwrap();
        assert_eq!(walk.add_noise(Vec3::X), Vec3::X);
        // Without elapsed time the walk stays at the origin.
        assert_eq!(walk.add_noise_interval(Vec3::X, 0., 0.), Some(Vec3::X));
        // The speed never exceeds the limit: after one second at most 0.03 m.
        let p = walk.add_noise_interval(Vec3::ZERO, 0., 1.).unwrap();
        assert!(p.norm() <= 0.03 + 1e-15);
    }
}
