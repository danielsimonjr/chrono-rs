//! First-order temperature field of ChFEModelThermal and the correction
//! loop of ChTimestepperEulerImplicit. The temperature is the state that
//! Chrono stores at velocity level, with a consistent capacity matrix.

use super::{CsrMatrix, Element, Error, HeatBalance, Interpolator, LinearError, ThermalMesh, Vec3};

/// Accepted nonlinear backward Euler step.
#[derive(Debug, Clone)]
pub struct ImplicitHeatStep {
    /// Linear corrections performed. An equilibrated state takes none.
    pub iterations: usize,
    /// Infinity norm of the free-node energy residual, in joules.
    pub residual: f64,
    pub balance: HeatBalance,
}

impl Element {
    // Order-two ChQuadratureTablesTetrahedron. The dominant barycentric
    // coordinate visits vertices 0, 3, 2 and 1, in that order.
    fn conductivities(&self, t: [f64; 4]) -> Result<[f64; 4], Error> {
        let Some(curve) = &self.curve else {
            return Ok([self.conductivity; 4]);
        };
        const A: f64 = 0.5854101966249685;
        const B: f64 = 0.1381966011250105;
        let mut result = [0.; 4];
        for (k, corner) in result.iter_mut().zip([0, 3, 2, 1]) {
            let mut temperature = 0.;
            for (i, value) in t.into_iter().enumerate() {
                let weight = if i == corner { A } else { B };
                temperature += weight * value;
            }
            *k = curve.value_slope(temperature).0;
            if !temperature.is_finite() || !k.is_finite() || *k <= 0. {
                return Err(Error::NonFinite);
            }
        }
        Ok(result)
    }

    pub(super) fn mean_conductivity(&self, t: [f64; 4]) -> Result<f64, Error> {
        if self.curve.is_none() {
            return Ok(self.conductivity);
        }
        let k = self
            .conductivities(t)?
            .iter()
            .map(|v| v * 0.25)
            .sum::<f64>();
        if !k.is_finite() || k <= 0. {
            return Err(Error::NonFinite);
        }
        Ok(k)
    }
}

impl ThermalMesh {
    /// Replace one cell's constant conductivity with (temperature,
    /// conductivity) samples. Conductivity must be positive in W/(m K). Piecewise linear interpolation holds the end values
    /// outside the table as in ChFunctionInterp. Pass None to restore the
    /// cell's original constant. Meshes with curves require [Self::step_implicit].
    pub fn set_conductivity_curve(
        &mut self,
        element: usize,
        points: Option<&[(f64, f64)]>,
    ) -> Result<(), Error> {
        let e = self
            .elements
            .get_mut(element)
            .ok_or(Error::InvalidMaterial)?;
        e.curve = match points {
            None => None,
            Some(points) => {
                if points.is_empty() || points.iter().any(|&(_, k)| k <= 0.) {
                    return Err(Error::InvalidMaterial);
                }
                Some(Interpolator::new(points.to_vec(), false).ok_or(Error::InvalidMaterial)?)
            }
        };
        self.direct = None;
        Ok(())
    }

    /// Fourier flux in W/m² at the four order-two integration points of
    /// a tetrahedron, nearest vertices 0, 3, 2 and 1 respectively.
    pub fn heat_flux_samples(&self, element: usize) -> Option<[Vec3; 4]> {
        let e = self.elements.get(element)?;
        let t = e.nodes.map(|id| self.nodes[id].temperature);
        let gradient = e.gradient(t);
        let samples = e.conductivities(t).ok()?.map(|k| -k * gradient);
        samples.iter().all(|q| q.is_finite()).then_some(samples)
    }

    /// Integrate one step with order-two tetrahedral quadrature, consistent
    /// capacity and temperature-dependent conductivity. Fixed temperatures
    /// are held. Existing power loads persist. As in ChFEModelThermal,
    /// the tangent freezes k(T) at each iterate, omitting its derivative.
    ///
    /// Each iteration tests the free residual against a strict absolute
    /// tolerance in joules before solving a correction. Supply a budget
    /// in `1..=100000` including the final test. Sparse LU admits at most
    /// one million stored entries. The entire step rolls back on failure,
    /// including exhausting the iteration budget.
    pub fn step_implicit(
        &mut self,
        dt: f64,
        max_iterations: usize,
        tolerance: f64,
    ) -> Result<ImplicitHeatStep, Error> {
        if !dt.is_finite()
            || dt <= 0.
            || !(1..=100_000).contains(&max_iterations)
            || !tolerance.is_finite()
            || tolerance <= 0.
        {
            return Err(Error::InvalidStep);
        }
        let mut count = 0;
        let free: Vec<_> = self
            .nodes
            .iter()
            .map(|node| {
                if node.fixed {
                    None
                } else {
                    count += 1;
                    Some(count - 1)
                }
            })
            .collect();
        let mut connected = vec![false; self.nodes.len()];
        for e in &self.elements {
            for id in e.nodes {
                connected[id] = true;
            }
        }
        if connected
            .iter()
            .zip(&free)
            .any(|(&used, id)| !used && id.is_some())
        {
            return Err(Error::InvalidNode);
        }
        let mut next: Vec<_> = self.nodes.iter().map(|n| n.temperature).collect();
        for iterations in 0..max_iterations {
            let mut entries = Vec::new();
            // R = dt (P - K(T) T) - C (T - T0). The diagonal and
            // off-diagonal entries of C are rho cp V / 10 and / 20.
            let mut r: Vec<_> = self.nodes.iter().map(|n| dt * n.power).collect();
            for e in &self.elements {
                let t = e.nodes.map(|i| next[i]);
                let k = e.mean_conductivity(t)?;
                let q = -k * e.gradient(t);
                for (i, gi) in e.nodes.into_iter().zip(e.gradients) {
                    r[i] += dt * e.volume * gi.dot(q);
                    for (j, gj) in e.nodes.into_iter().zip(e.gradients) {
                        let c = e.nodal_capacity * if i == j { 0.4 } else { 0.2 };
                        r[i] -= c * (next[j] - self.nodes[j].temperature);
                        if let (Some(a), Some(b)) = (free[i], free[j]) {
                            entries.push((a, b, c + dt * e.volume * k * gi.dot(gj)));
                        }
                    }
                }
            }
            if !r.iter().all(|v| v.is_finite()) {
                return Err(Error::NonFinite);
            }
            let rhs: Vec<_> = r
                .iter()
                .zip(&free)
                .filter_map(|(&v, id)| id.map(|_| v))
                .collect();
            let residual = rhs.iter().fold(0_f64, |norm, v| norm.max(v.abs()));
            if residual < tolerance {
                let rates: Vec<_> = next
                    .iter()
                    .zip(&self.nodes)
                    .map(|(&t, n)| (t - n.temperature) / dt)
                    .collect();
                let reactions: Vec<_> = r.into_iter().map(|v| -v / dt).collect();
                if !rates.iter().chain(&reactions).all(|v| v.is_finite()) {
                    return Err(Error::NonFinite);
                }
                let thermal_energy = self.heat_content(|i| next[i])?;
                self.commit(next, &rates, None);
                return Ok(ImplicitHeatStep {
                    iterations,
                    residual,
                    balance: HeatBalance {
                        rates,
                        reactions,
                        thermal_energy,
                    },
                });
            }
            let correction = CsrMatrix::from_triplets(count, entries)
                .and_then(|m| m.factor_lu_with_limit(1_000_000))
                .and_then(|lu| lu.solve(&rhs))
                .map_err(Error::Solve)?;
            for (t, id) in next.iter_mut().zip(&free) {
                if let Some(a) = *id {
                    *t += correction[a];
                    if !t.is_finite() {
                        return Err(Error::NonFinite);
                    }
                }
            }
        }
        Err(Error::Solve(LinearError::NoConvergence))
    }
}
