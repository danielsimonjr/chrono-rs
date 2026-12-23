// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Tabulated cumulative integral following ChFunctionIntegral.
use crate::functions::{self, Sample, ScalarFunction};

/// First integral with linear interpolation between uniformly spaced samples.
/// The C++ implementation always performs one trapezoidal pass.
#[derive(Clone, Debug, PartialEq)]
pub struct Integral {
    start: f64,
    end: f64,
    offset: f64,
    table: Vec<f64>,
    order: i32,
}

impl Default for Integral {
    fn default() -> Self {
        Self {
            start: 0.,
            end: 1.,
            offset: 0.,
            table: vec![0.; 2000],
            order: 1,
        }
    }
}

fn spacing(start: f64, end: f64, samples: usize) -> Option<f64> {
    if !(2..=1_000_000).contains(&samples) {
        return None;
    }
    let step = (end - start) / (samples - 1) as f64;
    (step.is_finite() && step > 0. && start + step != start && end - step != end).then_some(step)
}

impl Integral {
    pub fn function_type(&self) -> crate::function_law::FunctionType {
        crate::function_law::FunctionType::Integral
    }
    /// Build the initial table. For consistency with Chrono, evaluate
    /// both ends of each interval, including the repeated interior points.
    pub fn new(
        start: f64,
        end: f64,
        samples: usize,
        offset: f64,
        mut f: impl FnMut(f64) -> f64,
    ) -> Option<Self> {
        let step = spacing(start, end, samples)?;
        if !offset.is_finite() {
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
            offset,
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
        self.offset
    }
    pub fn sample_count(&self) -> usize {
        self.table.len()
    }

    /// Remap the existing table to an interval without recomputing its
    /// entries. As for [`Self::new`], require a resolvable positive step.
    pub fn set_interval(&mut self, start: f64, end: f64) -> Option<()> {
        spacing(start, end, self.table.len())?;
        self.start = start;
        self.end = end;
        Some(())
    }

    pub fn set_start(&mut self, start: f64) -> Option<()> {
        self.set_interval(start, self.end)
    }

    pub fn set_end(&mut self, end: f64) -> Option<()> {
        self.set_interval(self.start, end)
    }

    /// Change the initial value for the next Setup, leaving the current
    /// first sample and all subsequent samples intact.
    pub fn set_offset(&mut self, offset: f64) -> Option<()> {
        if !offset.is_finite() {
            return None;
        }
        self.offset = offset;
        Some(())
    }

    /// SetNumSamples clears the entire table even if its length is unchanged.
    pub fn set_sample_count(&mut self, samples: usize) -> Option<()> {
        spacing(self.start, self.end, samples)?;
        self.table.resize(samples, 0.);
        self.table.fill(0.);
        Some(())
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

impl ScalarFunction for Integral {
    fn value(&self, x: f64) -> f64 {
        Integral::value(self, x)
    }
}

/// An integral retaining its operand for repeated Setup calls. Use a
/// [`crate::function_operator::Derivative`] as the integrand to preserve
/// an operand's analytic first derivative.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkedIntegral<F> {
    table: Integral,
    integrand: F,
}

impl<F: ScalarFunction> LinkedIntegral<F> {
    pub fn function_type(&self) -> crate::function_law::FunctionType {
        crate::function_law::FunctionType::Integral
    }
    pub fn new(start: f64, end: f64, samples: usize, offset: f64, integrand: F) -> Option<Self> {
        let table = Integral::new(start, end, samples, offset, |x| integrand.value(x))?;
        Some(Self { table, integrand })
    }

    pub fn table(&self) -> &Integral {
        &self.table
    }

    pub fn table_mut(&mut self) -> &mut Integral {
        &mut self.table
    }

    pub fn integrand(&self) -> &F {
        &self.integrand
    }

    pub fn integrand_mut(&mut self) -> &mut F {
        &mut self.integrand
    }

    /// The old table remains visible until [`Self::setup`].
    pub fn set_integrand(&mut self, integrand: F) {
        self.integrand = integrand;
    }

    /// Rebuild using the current operand, interval, sample count and offset.
    pub fn setup(&mut self) -> Option<()> {
        let t = &mut self.table;
        t.setup(t.start, t.end, t.sample_count(), t.offset, |x| {
            self.integrand.value(x)
        })
    }
}

impl<F: ScalarFunction> ScalarFunction for LinkedIntegral<F> {
    fn value(&self, x: f64) -> f64 {
        self.table.value(x)
    }
}
