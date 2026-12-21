// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Tabulated cumulative integral following ChFunctionIntegral.
use crate::functions::{self, Sample};

/// First integral with linear interpolation between uniformly spaced samples.
/// The C++ implementation always performs one trapezoidal pass.
#[derive(Clone, Debug, PartialEq)]
pub struct Integral {
    start: f64,
    end: f64,
    table: Vec<f64>,
    order: i32,
}

impl Integral {
    /// Build the initial table. For consistency with Chrono, evaluate
    /// both ends of each interval, including the repeated interior points.
    pub fn new(
        start: f64,
        end: f64,
        samples: usize,
        offset: f64,
        mut f: impl FnMut(f64) -> f64,
    ) -> Option<Self> {
        if !(2..=1_000_000).contains(&samples) || !offset.is_finite() {
            return None;
        }
        let step = (end - start) / (samples - 1) as f64;
        if !step.is_finite() || step <= 0. || start + step == start || end - step == end {
            return None;
        }
        let mut table = Vec::with_capacity(samples);
        let mut sum = offset;
        table.push(sum);
        for i in 1..samples {
            let b = start + i as f64 * step;
            let a = b - step;
            if !b.is_finite() || !a.is_finite() {
                return None;
            }
            sum += step * (f(a) + f(b)) * 0.5;
            if !sum.is_finite() {
                return None;
            }
            table.push(sum);
        }
        Some(Self {
            start,
            end,
            table,
            order: 1,
        })
    }

    /// Recompute all samples, preserving the current table on failure.
    pub fn setup(
        &mut self,
        start: f64,
        end: f64,
        samples: usize,
        offset: f64,
        f: impl FnMut(f64) -> f64,
    ) -> Option<()> {
        let mut table = Self::new(start, end, samples, offset, f)?;
        table.order = self.order;
        *self = table;
        Some(())
    }

    /// Chrono retains this metadata while Setup always integrates once.
    pub fn set_order(&mut self, order: i32) {
        self.order = order;
    }

    pub fn order(&self) -> i32 {
        self.order
    }
    pub fn start(&self) -> f64 {
        self.start
    }
    pub fn end(&self) -> f64 {
        self.end
    }
    pub fn offset(&self) -> f64 {
        self.table[0]
    }
    pub fn sample_count(&self) -> usize {
        self.table.len()
    }

    /// Chrono returns zero outside the closed integration interval, even
    /// when the initial value or total integral is nonzero.
    pub fn value(&self, x: f64) -> f64 {
        if !x.is_finite() {
            return f64::NAN;
        }
        if x < self.start || x > self.end {
            return 0.;
        }
        let last = self.table.len() - 1;
        let index = last as f64 * ((x - self.start) / (self.end - self.start));
        let left = index.floor() as usize;
        if left >= last {
            return self.table[last];
        }
        let w = index - left as f64;
        (1. - w) * self.table[left] + w * self.table[left + 1]
    }

    /// GetVal and the first three numerical derivatives from ChFunction.
    /// At jumps the one-sided difference may be large or overflow.
    pub fn sample(&self, x: f64) -> Sample {
        functions::sample(|t| self.value(t), x)
    }
}

impl functions::ScalarFunction for Integral {
    fn value(&self, x: f64) -> f64 {
        Integral::value(self, x)
    }
}
