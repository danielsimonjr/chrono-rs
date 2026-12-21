//! Isotropic heat conduction on linear tetrahedra with persistent nodal powers.
//! The ChElementTetraCorot_4_P path uses lumped capacity. The optional
//! [ThermalMesh::step_implicit] path follows ChFEModelThermal with consistent
//! capacity and temperature-dependent conductivity.
//! Exterior surfaces are insulated unless loaded or held at temperature.

mod element;
pub use element::{ThermalElement, ThermalLoad};
mod implicit;
pub use implicit::ImplicitHeatStep;

use crate::{
    functions::Interpolator,
    linear::{CsrMatrix, LinearError, SparseLu},
    math::Vec3,
    tetra::shape_gradients,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    InvalidNode,
    InvalidElement,
    InvalidCoordinate,
    InvalidMaterial,
    DegenerateTetra,
    InvalidStep,
    UnanchoredComponent,
    NonFinite,
    Solve(LinearError),
}

#[derive(Debug, Clone)]
struct Node {
    position: Vec3,
    temperature: f64,
    rate: f64,
    fixed: bool,
    power: f64,
}

#[derive(Debug, Clone)]
struct Element {
    nodes: [usize; 4],
    gradients: [Vec3; 4],
    conductivity: f64,
    density: f64,
    specific_heat: f64,
    curve: Option<Interpolator>,
    volume: f64,
    nodal_capacity: f64,
}

impl Element {
    fn gradient(&self, temperatures: [f64; 4]) -> Vec3 {
        let mut gradient = Vec3::ZERO;
        for (&value, &g) in temperatures.iter().zip(&self.gradients).skip(1) {
            gradient += g * (value - temperatures[0]);
        }
        gradient
    }
}

/// Quantities for the accepted backward Euler step, in input node order.
#[derive(Debug, Clone)]
pub struct HeatBalance {
    /// Nodal temperature rates in K/s. The lumped path uses the free
    /// increments and prescribed changes. The consistent path uses the
    /// difference of converged and initial temperatures.
    pub rates: Vec<f64>,
    /// Nodal residual C ΔT/dt + K T − P, in watts. Positive values at
    /// fixed nodes are heat supplied by their temperature reservoirs.
    /// Free-node residuals should be zero to solver precision.
    pub reactions: Vec<f64>,
    /// Total stored heat after the step, in joules relative to zero temperature.
    pub thermal_energy: f64,
}

#[derive(Debug, Clone, Default)]
pub struct ThermalMesh {
    nodes: Vec<Node>,
    elements: Vec<Element>,
    offsets: std::sync::OnceLock<Vec<usize>>,
    // Restricted K + C/dt depends on topology, fixed DOFs, material and dt.
    direct: Option<(f64, SparseLu)>,
}

impl ThermalMesh {
    /// Coordinates in metres. Temperatures can use either K or °C consistently.
    pub fn add_node(
        &mut self,
        position: Vec3,
        temperature: f64,
        fixed: bool,
    ) -> Result<usize, Error> {
        if !position.is_finite() || !temperature.is_finite() {
            return Err(Error::NonFinite);
        }
        self.direct = None;
        self.offsets.take();
        self.nodes.push(Node {
            position,
            temperature,
            rate: 0.,
            fixed,
            power: 0.,
        });
        Ok(self.nodes.len() - 1)
    }

    /// Conductivity in W/(m K), density in kg/m³ and specific heat in J/(kg K).
    pub fn add_tetra(
        &mut self,
        nodes: [usize; 4],
        conductivity: f64,
        density: f64,
        specific_heat: f64,
    ) -> Result<usize, Error> {
        if nodes.iter().any(|&id| id >= self.nodes.len()) {
            return Err(Error::InvalidNode);
        }
        let (volume, gradients) = shape_gradients(nodes.map(|id| self.nodes[id].position))
            .ok_or(Error::DegenerateTetra)?;
        let nodal_capacity = element::capacity(volume, conductivity, density, specific_heat)?;
        self.direct = None;
        self.elements.push(Element {
            nodes,
            gradients,
            conductivity,
            density,
            specific_heat,
            curve: None,
            volume,
            nodal_capacity,
        });
        Ok(self.elements.len() - 1)
    }

    /// Positive power heats a free node. A fixed node exchanges heat with its reservoir.
    pub fn set_power(&mut self, node: usize, watts: f64) -> Result<(), Error> {
        if !watts.is_finite() {
            return Err(Error::NonFinite);
        }
        self.nodes.get_mut(node).ok_or(Error::InvalidNode)?.power = watts;
        Ok(())
    }

    pub fn temperature(&self, node: usize) -> Option<f64> {
        self.nodes.get(node).map(|n| n.temperature)
    }

    /// Hold or release a node at its current temperature. Applied power
    /// persists. A change in the free set invalidates the direct factors.
    pub fn set_fixed(&mut self, node: usize, fixed: bool) -> Result<(), Error> {
        let n = self.nodes.get_mut(node).ok_or(Error::InvalidNode)?;
        if n.fixed != fixed {
            n.fixed = fixed;
            self.direct = None;
            self.offsets.take();
        }
        Ok(())
    }

    pub fn is_fixed(&self, node: usize) -> Option<bool> {
        self.nodes.get(node).map(|n| n.fixed)
    }

    /// Sum of lumped nodal heat capacities times temperature in joules,
    /// including the fixed nodes. The reference is zero on the supplied scale.
    pub fn thermal_energy(&self) -> Result<f64, Error> {
        self.heat_content(|i| self.nodes[i].temperature)
    }

    fn heat_content(&self, value: impl Fn(usize) -> f64) -> Result<f64, Error> {
        let mut heat = 0.;
        for e in &self.elements {
            for i in e.nodes {
                heat += e.nodal_capacity * value(i);
            }
        }
        heat.is_finite().then_some(heat).ok_or(Error::NonFinite)
    }

    /// Mean Fourier heat flux in W/m². This is constant in the element
    /// when conductivity is independent of temperature.
    pub fn heat_flux(&self, element: usize) -> Option<Vec3> {
        let e = self.elements.get(element)?;
        let t = e.nodes.map(|id| self.nodes[id].temperature);
        let flux = -e.mean_conductivity(t).ok()? * e.gradient(t);
        flux.is_finite().then_some(flux)
    }

    /// Each thermally connected component needs a temperature reference.
    pub fn solve_steady(&mut self) -> Result<(), Error> {
        // Detect a constant-temperature null mode even when the load is zero.
        let mut adjacent = vec![Vec::new(); self.nodes.len()];
        for e in &self.elements {
            let a = e.nodes[0];
            for &b in &e.nodes[1..] {
                adjacent[a].push(b);
                adjacent[b].push(a);
            }
        }
        let mut reached: Vec<_> = self.nodes.iter().map(|n| n.fixed).collect();
        let mut stack: Vec<_> = (0..self.nodes.len()).filter(|&i| reached[i]).collect();
        while let Some(i) = stack.pop() {
            for &j in &adjacent[i] {
                if !reached[j] {
                    reached[j] = true;
                    stack.push(j);
                }
            }
        }
        if reached.contains(&false) {
            return Err(Error::UnanchoredComponent);
        }
        self.solve(None, false)
    }

    /// Advance by dt seconds with backward Euler. On failure no temperatures change.
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        self.solve(Some(dt), false)
    }

    /// Backward Euler with a cached sparse LU factorization. Changing power
    /// or temperature leaves the factors valid. Adding a node or element
    /// invalidates them. Factor storage is limited to one million entries.
    pub fn step_direct(&mut self, dt: f64) -> Result<(), Error> {
        self.solve(Some(dt), true)
    }

    /// Advance by dt seconds with optional new endpoint temperatures for
    /// fixed nodes. Omitted fixed nodes hold their temperature. Repeated
    /// IDs and updates on free nodes are rejected. A failed solve or
    /// non-finite heat balance leaves temperatures and cached factors intact.
    pub fn step_prescribed(
        &mut self,
        dt: f64,
        prescribed: &[(usize, f64)],
    ) -> Result<HeatBalance, Error> {
        self.advance_prescribed(dt, prescribed, false)
    }

    /// Like [Self::step_prescribed], using a cached sparse LU factorization.
    /// Changes in the prescribed values and powers reuse the factors.
    pub fn step_direct_prescribed(
        &mut self,
        dt: f64,
        prescribed: &[(usize, f64)],
    ) -> Result<HeatBalance, Error> {
        self.advance_prescribed(dt, prescribed, true)
    }

    fn advance_prescribed(
        &mut self,
        dt: f64,
        prescribed: &[(usize, f64)],
        direct: bool,
    ) -> Result<HeatBalance, Error> {
        let mut next: Vec<_> = self.nodes.iter().map(|n| n.temperature).collect();
        let mut assigned = vec![false; next.len()];
        for &(i, t) in prescribed {
            if self.is_fixed(i) != Some(true) || assigned[i] {
                return Err(Error::InvalidNode);
            }
            if !t.is_finite() {
                return Err(Error::NonFinite);
            }
            next[i] = t;
            assigned[i] = true;
        }
        // Free increments can be much smaller than an ulp of the old
        // temperature. Retain them directly, as in ChNodeFEAxyzP::GetFieldValDt.
        let mut rates: Vec<_> = next
            .iter()
            .zip(&self.nodes)
            .map(|(&t, n)| t - n.temperature)
            .collect();
        let factors = self.solve_into(Some(dt), direct, &mut next, &mut rates)?;
        for rate in &mut rates {
            *rate /= dt;
        }
        let mut reactions: Vec<_> = self.nodes.iter().map(|n| -n.power).collect();
        for e in &self.elements {
            let flux = -e.conductivity * e.gradient(e.nodes.map(|i| next[i]));
            for (i, g) in e.nodes.into_iter().zip(e.gradients) {
                reactions[i] += e.nodal_capacity * rates[i] - e.volume * g.dot(flux);
            }
        }
        if !rates.iter().chain(&reactions).all(|v| v.is_finite()) {
            return Err(Error::NonFinite);
        }
        let thermal_energy = self.heat_content(|i| next[i])?;
        self.commit(next, &rates, factors);
        Ok(HeatBalance {
            rates,
            reactions,
            thermal_energy,
        })
    }

    fn solve(&mut self, dt: Option<f64>, direct: bool) -> Result<(), Error> {
        let mut next: Vec<_> = self.nodes.iter().map(|n| n.temperature).collect();
        let mut rates = vec![0.; self.nodes.len()];
        let factors = self.solve_into(dt, direct, &mut next, &mut rates)?;
        if let Some(dt) = dt {
            for v in &mut rates {
                *v /= dt;
                if !v.is_finite() {
                    return Err(Error::NonFinite);
                }
            }
        } else {
            rates.fill(0.);
        }
        self.commit(next, &rates, factors);
        Ok(())
    }

    fn commit(&mut self, temperatures: Vec<f64>, rates: &[f64], factors: Option<(f64, SparseLu)>) {
        if factors.is_some() {
            self.direct = factors;
        }
        for ((node, temp), &rate) in self.nodes.iter_mut().zip(temperatures).zip(rates) {
            node.temperature = temp;
            if !node.fixed {
                node.rate = rate;
            }
        }
    }

    fn solve_into(
        &self,
        dt: Option<f64>,
        direct: bool,
        temperatures: &mut [f64],
        increments: &mut [f64],
    ) -> Result<Option<(f64, SparseLu)>, Error> {
        if dt.is_some_and(|h| !h.is_finite() || h <= 0.) {
            return Err(Error::InvalidStep);
        }
        // This constant-material solve cannot use the nonlinear tangent.
        if self.elements.iter().any(|e| e.curve.is_some()) {
            return Err(Error::InvalidMaterial);
        }
        let cached = self
            .direct
            .as_ref()
            .filter(|(h, _)| direct && Some(*h) == dt);
        // Free increments solve (K + C/dt) ΔT = P − K T*, where T* uses
        // new prescribed values and old free values. The diagonal capacity
        // has no coupling to a prescribed node's rate.
        let mut rhs = Vec::new();
        let mut row = vec![None; self.nodes.len()];
        for (id, node) in self.nodes.iter().enumerate() {
            if !node.fixed {
                row[id] = Some(rhs.len());
                rhs.push(node.power);
            }
        }
        if rhs.is_empty() {
            return Ok(None);
        }
        let mut entries = Vec::new();
        for e in &self.elements {
            let flux = -e.conductivity * e.gradient(e.nodes.map(|i| temperatures[i]));
            for (&i, &gi) in e.nodes.iter().zip(&e.gradients) {
                let Some(r) = row[i] else { continue };
                rhs[r] += e.volume * gi.dot(flux);
                if cached.is_some() {
                    continue;
                }
                if let Some(dt) = dt {
                    entries.push((r, r, e.nodal_capacity / dt));
                }
                for (&j, &gj) in e.nodes.iter().zip(&e.gradients) {
                    if let Some(c) = row[j] {
                        entries.push((r, c, e.volume * e.conductivity * gi.dot(gj)));
                    }
                }
            }
        }
        let mut factors = None;
        let delta = if let Some((_, factor)) = cached {
            factor.solve(&rhs)
        } else {
            let matrix = CsrMatrix::from_triplets(rhs.len(), entries).map_err(Error::Solve)?;
            if let (true, Some(h)) = (direct, dt) {
                let factor = matrix
                    .factor_lu_with_limit(1_000_000)
                    .map_err(Error::Solve)?;
                let solution = factor.solve(&rhs).map_err(Error::Solve)?;
                factors = Some((h, factor));
                Ok(solution)
            } else {
                matrix.solve(&rhs, 1e-11, 4 * rhs.len() + 32)
            }
        }
        .map_err(Error::Solve)?;
        for (node, index) in row.into_iter().enumerate() {
            if let Some(i) = index {
                increments[node] = delta[i];
                let temp = &mut temperatures[node];
                *temp += delta[i];
                if !temp.is_finite() {
                    return Err(Error::NonFinite);
                }
            }
        }
        Ok(factors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_tetra(fixed_base: bool) -> ThermalMesh {
        let mut mesh = ThermalMesh::default();
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
            mesh.add_node(p, 20., fixed_base && p.z == 0.).unwrap();
        }
        // Volume 1/6, nodal heat capacity 2 J/K, apex conductance 1 W/K.
        mesh.add_tetra([0, 1, 2, 3], 6., 4., 12.).unwrap();
        mesh
    }

    #[test]
    fn heated_apex_transient_and_equilibrium() {
        let mut mesh = unit_tetra(true);
        mesh.set_power(3, 12.).unwrap();
        mesh.step(1.).unwrap();
        assert_eq!(mesh.temperature(3), Some(24.));
        mesh.solve_steady().unwrap();
        assert_eq!(mesh.temperature(3), Some(32.));
        assert_eq!(mesh.temperature(0), Some(20.));
        assert_eq!(mesh.heat_flux(0), Some(-72. * Vec3::Z));
    }

    #[test]
    fn insulated_mesh_conserves_energy() {
        let mut mesh = unit_tetra(false);
        assert_eq!(mesh.solve_steady(), Err(Error::UnanchoredComponent));
        mesh.set_power(1, 8.).unwrap();
        mesh.step(0.25).unwrap();
        mesh.set_power(1, 0.).unwrap();
        mesh.step(10.).unwrap();
        let energy: f64 = (0..4)
            .map(|i| 2. * (mesh.temperature(i).unwrap() - 20.))
            .sum();
        assert!((energy - 2.).abs() < 1e-10);
        assert!(mesh.temperature(2).unwrap() > 20.);
    }

    #[test]
    fn linear_temperature_field_across_four_tetrahedra() {
        let mut mesh = ThermalMesh::default();
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
            mesh.add_node(p, 10. + p.x + 2. * p.y + 3. * p.z, true)
                .unwrap();
        }
        mesh.add_node(Vec3::new(0.25, 0.25, 0.25), 0., false)
            .unwrap();
        for i in 0..4 {
            let mut ids = [0, 1, 2, 3];
            ids[i] = 4;
            mesh.add_tetra(ids, 2., 1., 1.).unwrap();
        }
        mesh.solve_steady().unwrap();
        assert!((mesh.temperature(4).unwrap() - 11.5).abs() < 1e-10);
        for i in 0..4 {
            assert!((mesh.heat_flux(i).unwrap() - Vec3::new(-2., -4., -6.)).norm() < 1e-10);
        }
    }

    #[test]
    fn direct_steps_follow_power_changes_and_rebuild_on_mesh_edits() {
        let mut direct = unit_tetra(false);
        let mut iterative = direct.clone();
        for (dt, power) in [(0.25, 3.), (0.25, -5.), (1., 2.), (1., 0.)] {
            direct.set_power(2, power).unwrap();
            iterative.set_power(2, power).unwrap();
            direct.step_direct(dt).unwrap();
            iterative.step(dt).unwrap();
            assert_eq!(direct.direct.as_ref().unwrap().0, dt);
            for id in 0..4 {
                assert!(
                    (direct.temperature(id).unwrap() - iterative.temperature(id).unwrap()).abs()
                        < 1e-10
                );
            }
        }
        direct.add_tetra([0, 1, 2, 3], 3., 4., 2.).unwrap();
        assert!(direct.direct.is_none());
        direct.step_direct(1.).unwrap();
        let before = direct.temperature(1);
        direct.add_node(-Vec3::X, 20., false).unwrap();
        assert!(direct.direct.is_none());
        assert!(direct.step_direct(1.).is_err());
        assert_eq!(direct.temperature(1), before);
    }

    #[test]
    fn direct_factors_survive_new_baths_and_failed_balance_but_not_a_release() {
        let mut mesh = unit_tetra(true);
        mesh.step_direct_prescribed(0.25, &[(0, 21.)]).unwrap();
        mesh.set_fixed(0, true).unwrap();
        assert_eq!(mesh.direct.as_ref().unwrap().0, 0.25);
        // Nodes 1 and 2 are not coupled to the free node 3. This passes
        // the free solve, then fails when recovering the fixed reactions.
        let before = mesh.temperature(3);
        assert!(mesh
            .step_direct_prescribed(1. / 64., &[(1, f64::MAX / 8.)])
            .is_err());
        assert_eq!(mesh.direct.as_ref().unwrap().0, 0.25);
        assert_eq!(mesh.temperature(1), Some(20.));
        assert_eq!(mesh.temperature(3), before);
        mesh.set_fixed(0, false).unwrap();
        assert!(mesh.direct.is_none());
    }

    #[test]
    fn invalid_inputs_preserve_state() {
        let mut mesh = unit_tetra(true);
        assert_eq!(
            mesh.add_tetra([0, 1, 2, 2], 1., 1., 1.),
            Err(Error::DegenerateTetra)
        );
        assert_eq!(
            mesh.add_tetra([0, 1, 2, 3], 0., 1., 1.),
            Err(Error::InvalidMaterial)
        );
        assert_eq!(mesh.step(f64::NAN), Err(Error::InvalidStep));
        mesh.add_node(-Vec3::X, 10., false).unwrap();
        assert_eq!(mesh.solve_steady(), Err(Error::UnanchoredComponent));
        assert!(mesh.step(0.5).is_err());
        assert_eq!(mesh.temperature(3), Some(20.));
    }
}
