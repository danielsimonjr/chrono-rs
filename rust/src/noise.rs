//! Seeded ChNoiseModel variants and fixed-rate vector sensor delivery.
//! Rates are in Hz and times in seconds. The first update starts the clock.
//! Intermediate samples use linear interpolation between input vectors.
//! Apply GPS random walk in Cartesian metres before conversion to GPS.

use crate::math::Vec3;
use std::collections::VecDeque;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidParameters,
    InvalidReading,
    InvalidTime,
    CapacityExceeded,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Acquisition time, excluding transport lag.
    pub time: f64,
    pub value: Vec3,
}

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

    fn vector(&mut self) -> Vec3 {
        Vec3::new(self.gaussian(), self.gaussian(), self.gaussian())
    }
}

#[derive(Clone, Copy, Debug, Default)]
enum Model {
    #[default]
    Ideal,
    Gaussian {
        mean: Vec3,
        stdev: Vec3,
        bias: Vec3,
        drift_scale: f64,
    },
    Walk {
        sigma: f64,
        rate: f64,
        max_velocity: f64,
        max_acceleration: f64,
        velocity: Vec3,
        position: Vec3,
    },
}

/// Rebuild with the same seed to reproduce a sequence. The default is noiseless.
#[derive(Clone, Copy, Debug)]
pub struct Noise {
    rng: Generator,
    model: Model,
}

impl Default for Noise {
    fn default() -> Self {
        Self {
            rng: Generator(1),
            model: Model::Ideal,
        }
    }
}

fn nonnegative(v: f64) -> bool {
    v.is_finite() && v >= 0.
}

fn valid_rate(rate: f64) -> bool {
    rate.is_finite() && rate > 0. && rate.recip().is_finite()
}

// Limit work and delayed readings per sensor, including on 32-bit Wasm.
// Large simulation jumps can be split into smaller advances.
const LIMIT: usize = 1_000_000;

impl Noise {
    pub fn normal(seed: u32, mean: Vec3, stdev: Vec3) -> Result<Self, Error> {
        Self::drift(seed, mean, stdev, 0., 1.)
    }

    /// Independent Gaussian measurement errors plus a persistent random
    /// bias. A zero bias or time constant disables the drift term.
    pub fn drift(seed: u32, mean: Vec3, stdev: Vec3, bias: f64, tau: f64) -> Result<Self, Error> {
        if !mean.is_finite()
            || ![stdev.x, stdev.y, stdev.z, bias, tau]
                .into_iter()
                .all(nonnegative)
        {
            return Err(Error::InvalidParameters);
        }
        let drift_scale = if tau > f64::EPSILON && bias > f64::EPSILON {
            bias / tau.sqrt()
        } else {
            0.
        };
        if !drift_scale.is_finite() {
            return Err(Error::InvalidParameters);
        }
        Ok(Self {
            rng: Generator(seed),
            model: Model::Gaussian {
                mean,
                stdev,
                bias: Vec3::ZERO,
                drift_scale,
            },
        })
    }

    /// ChNoiseRandomWalks with an independent integration rate. Chrono's
    /// default limits are 0.03 m/s and 0.005 m/s² per acceleration axis.
    pub fn random_walk(
        seed: u32,
        sigma: f64,
        rate: f64,
        max_velocity: f64,
        max_acceleration: f64,
    ) -> Result<Self, Error> {
        if !valid_rate(rate)
            || ![sigma, max_velocity, max_acceleration]
                .into_iter()
                .all(nonnegative)
        {
            return Err(Error::InvalidParameters);
        }
        Ok(Self {
            rng: Generator(seed),
            model: Model::Walk {
                sigma,
                rate,
                max_velocity,
                max_acceleration,
                velocity: Vec3::ZERO,
                position: Vec3::ZERO,
            },
        })
    }

    fn measure(
        &mut self,
        input: Vec3,
        period: f64,
        first: bool,
        budget: &mut usize,
    ) -> Result<Vec3, Error> {
        let value = match &mut self.model {
            Model::Ideal => input,
            Model::Gaussian {
                mean,
                stdev,
                bias,
                drift_scale,
            } => {
                let g = self.rng.vector();
                if *drift_scale > 0. {
                    *bias += self.rng.vector() * (*drift_scale * period.sqrt());
                }
                input + *mean + Vec3::new(g.x * stdev.x, g.y * stdev.y, g.z * stdev.z) + *bias
            }
            Model::Walk {
                sigma,
                rate,
                max_velocity,
                max_acceleration,
                velocity,
                position,
            } => {
                // At t=0 no physical time has elapsed for the walk.
                let steps = if first {
                    0
                } else {
                    (period * *rate).ceil() as usize
                };
                *budget = budget.checked_sub(steps).ok_or(Error::CapacityExceeded)?;
                for i in 0..steps {
                    let dt = (period - i as f64 / *rate).min(rate.recip());
                    let raw = (self.rng.vector() - *position * 0.2) * *sigma;
                    let limit = |v: f64| v.clamp(-*max_acceleration, *max_acceleration);
                    *velocity += Vec3::new(limit(raw.x), limit(raw.y), limit(raw.z)) * dt;
                    if velocity.norm() > *max_velocity {
                        *velocity = velocity.normalized() * *max_velocity;
                    }
                    *position += *velocity * dt;
                }
                input + *position
            }
        };
        if !value.is_finite() {
            return Err(Error::InvalidReading);
        }
        Ok(value)
    }
}

#[derive(Clone, Debug)]
pub struct Sampler {
    rate: f64,
    lag: f64,
    noise: Noise,
    epoch: f64,
    next: u64,
    previous: Option<Sample>,
    delayed: VecDeque<Sample>,
}

impl Sampler {
    /// The delayed queue can hold up to one million samples.
    pub fn new(rate: f64, lag: f64, noise: Noise) -> Result<Self, Error> {
        if !valid_rate(rate) || !nonnegative(lag) {
            return Err(Error::InvalidParameters);
        }
        if lag * rate > LIMIT as f64 {
            return Err(Error::CapacityExceeded);
        }
        Ok(Self {
            rate,
            lag,
            noise,
            epoch: 0.,
            next: 0,
            previous: None,
            delayed: VecDeque::new(),
        })
    }

    /// Return the newest newly delivered reading or None if none is due.
    /// Repeated timestamps are allowed. Backwards time is rejected.
    /// Each update supports up to one million acquisitions and walk substeps.
    pub fn update(&mut self, time: f64, value: Vec3) -> Result<Option<Sample>, Error> {
        if !time.is_finite() || time < 0. || self.previous.is_some_and(|p| time < p.time) {
            return Err(Error::InvalidTime);
        }
        if !value.is_finite() {
            return Err(Error::InvalidReading);
        }
        let now = Sample { time, value };
        let previous = self.previous.unwrap_or(now);
        let epoch = self.previous.map_or(time, |_| self.epoch);
        let elapsed = (time - epoch) * self.rate;
        if elapsed >= (self.next + LIMIT as u64) as f64 {
            return Err(Error::CapacityExceeded);
        }
        // Compute acquisition times from integer ticks rather than accumulating dt.
        let due = |t: f64| t <= time || (t.is_finite() && t - time <= 4. * f64::EPSILON * t.abs());
        let mut next = self.next;
        let mut noise = self.noise;
        let mut readings = VecDeque::new();
        let mut budget = LIMIT;
        while due(epoch + next as f64 / self.rate) {
            if readings.len() >= LIMIT {
                return Err(Error::CapacityExceeded);
            }
            let t = epoch + next as f64 / self.rate;
            if !t.is_finite()
                || !(t + self.lag).is_finite()
                || epoch + (next + 1) as f64 / self.rate <= t
            {
                return Err(Error::InvalidTime);
            }
            let f = if previous.time == time {
                1.
            } else {
                ((t - previous.time) / (time - previous.time)).clamp(0., 1.)
            };
            let input = previous.value * (1. - f) + value * f;
            let measured = noise.measure(input, self.rate.recip(), next == 0, &mut budget)?;
            readings.push_back(Sample {
                time: t,
                value: measured,
            });
            next += 1;
        }
        self.previous = Some(now);
        self.epoch = epoch;
        self.next = next;
        self.noise = noise;
        self.delayed.append(&mut readings);
        let mut latest = None;
        while self
            .delayed
            .front()
            .is_some_and(|sample| due(sample.time + self.lag))
        {
            latest = self.delayed.pop_front();
        }
        Ok(latest)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolated_acquisition_and_lag() {
        let mut sampler = Sampler::new(10., 0.2, Noise::default()).unwrap();
        assert_eq!(sampler.update(0., Vec3::ZERO), Ok(None));
        let first = sampler.update(0.25, Vec3::X * 2.5).unwrap().unwrap();
        assert_eq!(
            first,
            Sample {
                time: 0.,
                value: Vec3::ZERO
            }
        );
        let second = sampler.update(0.3, Vec3::X * 3.).unwrap().unwrap();
        assert_eq!(
            second,
            Sample {
                time: 0.1,
                value: Vec3::X
            }
        );
        assert_eq!(sampler.update(0.3, Vec3::X * 3.), Ok(None));
        assert_eq!(
            sampler.update(1., Vec3::X * 10.).unwrap().unwrap().time,
            0.8
        );
    }

    #[test]
    fn seeded_drift_independent_of_simulation_step() {
        let model = Noise::drift(12, Vec3::Y, Vec3::Z, 0.01, 1.).unwrap();
        let mut a = Sampler::new(20., 0., model).unwrap();
        let mut b = a.clone();
        for i in 0..20 {
            a.update(i as f64 / 20., Vec3::ZERO).unwrap();
        }
        b.update(0., Vec3::ZERO).unwrap();
        assert_eq!(b.update(1., Vec3::ZERO), a.update(1., Vec3::ZERO));
        let mut c = Sampler::new(20., 0., Noise::normal(1, Vec3::Y, Vec3::ZERO).unwrap()).unwrap();
        assert_eq!(
            c.update(0., Vec3::X).unwrap().unwrap().value,
            Vec3::X + Vec3::Y
        );
    }

    #[test]
    fn gaussian_statistics() {
        let mut s = Sampler::new(
            1.,
            0.,
            Noise::normal(2025, 2. * Vec3::X, 3. * Vec3::X).unwrap(),
        )
        .unwrap();
        let (mut sum, mut sum2) = (0., 0.);
        for i in 0..10000 {
            let v = s.update(i as f64, Vec3::ZERO).unwrap().unwrap().value;
            assert_eq!(v.y, 0.);
            sum += v.x;
            sum2 += v.x * v.x;
        }
        let mean = sum / 10000.;
        assert!((mean - 2.).abs() < 0.1);
        assert!((sum2 / 10000. - mean * mean - 9.).abs() < 0.4);
    }

    #[test]
    fn integrated_walk_limits_speed() {
        let mut s =
            Sampler::new(3., 0., Noise::random_walk(1, 1., 10., 0.03, 1.).unwrap()).unwrap();
        let mut previous = s.update(0., Vec3::ZERO).unwrap().unwrap().value;
        assert_eq!(previous, Vec3::ZERO);
        for i in 1..100 {
            let v = s.update(i as f64 / 3., Vec3::ZERO).unwrap().unwrap().value;
            assert!((v - previous).norm() <= 0.01000000001);
            previous = v;
        }
        assert!(previous.norm() > 0.);
    }

    #[test]
    fn failed_update_does_not_advance_noise_or_queue() {
        let noise = Noise::normal(10, Vec3::ZERO, Vec3::X).unwrap();
        let mut sampler = Sampler::new(2., 0.1, noise).unwrap();
        sampler.update(1., Vec3::ZERO).unwrap();
        let mut control = sampler.clone();
        assert_eq!(sampler.update(0., Vec3::ZERO), Err(Error::InvalidTime));
        assert_eq!(
            sampler.update(1e20, Vec3::ZERO),
            Err(Error::CapacityExceeded)
        );
        assert_eq!(
            sampler.update(2., Vec3::ZERO),
            control.update(2., Vec3::ZERO)
        );
        assert!(Sampler::new(0., 0., noise).is_err());
        assert!(Noise::normal(1, Vec3::X, -Vec3::X).is_err());
    }
}
