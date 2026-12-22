//! Neumaier compensated summation.

/// A running total that keeps a small term between large opposing terms.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Neumaier {
    pub(crate) value: f64,
    pub(crate) correction: f64,
}

impl Neumaier {
    pub(crate) fn add(&mut self, x: f64) {
        let next = self.value + x;
        self.correction += if self.value.abs() >= x.abs() {
            (self.value - next) + x
        } else {
            (x - next) + self.value
        };
        self.value = next;
    }

    /// The compensated total. It is not finite when any partial sum overflows.
    pub(crate) fn total(&self) -> f64 {
        self.value + self.correction
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_a_small_term_between_large_opposing_terms() {
        let mut sum = Neumaier::default();
        for x in [1e16, 1., -1e16] {
            sum.add(x);
        }
        assert_eq!(sum.total(), 1.);
        assert_eq!([1e16, 1., -1e16].iter().sum::<f64>(), 0.);
    }
}
