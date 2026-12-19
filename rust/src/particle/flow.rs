//! Particle scheduling and finite reservoirs following ChParticleEmitter.
//! Count flow waits for a whole particle. Mass flow can overshoot its target
//! by the last particle and carries that excess into subsequent steps.

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Rate {
    /// Particles per second.
    Count(f64),
    /// Kilograms per second.
    Mass(f64),
}

// Compensated cumulative totals avoid losing small steps or particle masses
// when the emitter has already been running for a long time.
#[derive(Clone, Copy, Debug, Default)]
struct Total {
    sum: f64,
    correction: f64,
}

impl Total {
    fn add(&mut self, amount: f64) -> Option<()> {
        let adjusted = amount - self.correction;
        let next = self.sum + adjusted;
        if !next.is_finite() {
            return None;
        }
        self.correction = (next - self.sum) - adjusted;
        self.sum = next;
        Some(())
    }
}

// Treat a few units of roundoff at exact rate boundaries as equality.
// Use a relative comparison so a small positive mass can still start flow.
fn below(value: f64, target: f64) -> bool {
    target - value > 4.0 * f64::EPSILON * target
}

#[derive(Clone, Debug)]
pub struct Flow {
    rate: Rate,
    particle_limit: u32,
    mass_limit: Option<f64>,
    target: Total,
    emitted: u32,
    mass: Total,
}

impl Flow {
    /// Both independent reservoirs are optional. A zero rate or an empty
    /// reservoir suppresses emission. Masses are measured in kilograms.
    pub fn new(rate: Rate, particle_limit: Option<u32>, mass_limit: Option<f64>) -> Option<Self> {
        let (Rate::Count(value) | Rate::Mass(value)) = rate;
        if !value.is_finite()
            || value < 0.0
            || mass_limit.is_some_and(|m| !m.is_finite() || m < 0.0)
        {
            return None;
        }
        Some(Self {
            rate,
            particle_limit: particle_limit.unwrap_or(u32::MAX),
            mass_limit,
            target: Total::default(),
            emitted: 0,
            mass: Total::default(),
        })
    }

    /// Accrue credit for a positive interval in seconds. Pending emissions
    /// remain available if the caller defers particle creation.
    pub fn advance(&mut self, dt: f64) -> Option<()> {
        if !dt.is_finite() || dt <= 0.0 {
            return None;
        }
        let (Rate::Count(rate) | Rate::Mass(rate)) = self.rate;
        self.target.add(rate * dt)
    }

    /// True when the flow target and both reservoirs permit one more particle.
    pub fn due(&self) -> bool {
        if self.emitted >= self.particle_limit
            || self
                .mass_limit
                .is_some_and(|limit| !below(self.mass.sum, limit))
        {
            return false;
        }
        match self.rate {
            Rate::Count(_) => !below(self.target.sum, f64::from(self.emitted + 1)),
            Rate::Mass(_) => below(self.mass.sum, self.target.sum),
        }
    }

    /// Account for one particle after successful creation. The final particle
    /// may cross the mass reservoir limit. Rejected calls preserve all totals.
    pub fn record(&mut self, mass: f64) -> Option<()> {
        if !mass.is_finite() || mass <= 0.0 || !self.due() {
            return None;
        }
        self.mass.add(mass)?;
        self.emitted += 1;
        Some(())
    }

    pub fn count(&self) -> u32 {
        self.emitted
    }

    pub fn mass(&self) -> f64 {
        self.mass.sum
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fractional_credit_accumulates_without_emitting_early() {
        let mut f = Flow::new(Rate::Count(2.5), None, None).unwrap();
        assert!(!f.due());
        for step in 1..=40_000 {
            f.advance(0.1).unwrap();
            assert_eq!(f.due(), step % 4 == 0);
            if f.due() {
                f.record(0.1).unwrap();
            }
            assert_eq!(f.count(), step / 4);
            assert!(!f.due());
        }
        assert_eq!(f.mass(), 1000.0);
    }

    #[test]
    fn mass_overshoot_delays_next_particle_until_credit_recovers() {
        let mut f = Flow::new(Rate::Mass(1.0), None, None).unwrap();
        f.advance(0.1).unwrap();
        f.record(0.3).unwrap();
        f.advance(0.2).unwrap();
        assert!(!f.due());
        f.advance(0.2).unwrap();
        f.record(0.05).unwrap();
        assert!(f.due());
        f.record(0.15).unwrap();
        assert!(!f.due());
        assert_eq!(f.count(), 3);
    }

    #[test]
    fn independent_reservoirs_stop_either_flow_mode() {
        for rate in [Rate::Count(10.0), Rate::Mass(10.0)] {
            for (count_limit, mass_limit, expected) in [
                (Some(2), Some(5.0), 2),
                (Some(10), Some(2.5), 3),
                (None, Some(0.0), 0),
                (Some(0), None, 0),
            ] {
                let mut f = Flow::new(rate, count_limit, mass_limit).unwrap();
                f.advance(1.0).unwrap();
                while f.due() {
                    f.record(1.0).unwrap();
                }
                f.advance(1.0).unwrap();
                assert!(!f.due());
                assert_eq!(f.count(), expected);
            }
        }
    }

    #[test]
    fn invalid_updates_and_overflow_preserve_credits_and_totals() {
        assert!(Flow::new(Rate::Mass(f64::NAN), None, None).is_none());
        assert!(Flow::new(Rate::Count(-1.0), None, None).is_none());
        assert!(Flow::new(Rate::Count(1.0), None, Some(-1.0)).is_none());
        let mut f = Flow::new(Rate::Count(2.0), None, None).unwrap();
        assert!(f.record(1.0).is_none());
        assert!(f.advance(f64::MAX).is_none());
        assert!(f.advance(-1.0).is_none());
        assert!(!f.due());
        f.advance(1.0).unwrap();
        assert!(f.record(0.0).is_none());
        f.record(f64::MAX).unwrap();
        assert!(f.record(f64::MAX).is_none());
        assert_eq!(f.count(), 1);
        assert_eq!(f.mass(), f64::MAX);
        assert!(f.due());
    }
}
