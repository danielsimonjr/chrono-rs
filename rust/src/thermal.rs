//! Isotropic heat conduction following ChContinuumThermal and
//! ChElementTetraCorot_4_P. Linear tetrahedra use lumped heat capacity,
//! prescribed nodal temperatures and persistent nodal heat sources.
//! Exterior surfaces are insulated unless loaded or held at temperature.

use crate::{
    linear::{CsrMatrix, LinearError},
    math::Vec3,
    tetra::shape_gradients,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    InvalidNode,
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
    fixed: bool,
    power: f64,
}

#[derive(Debug, Clone)]
struct Element {
    nodes: [usize; 4],
    gradients: [Vec3; 4],
    conductivity: f64,
    volume: f64,
    nodal_capacity: f64,
}

#[derive(Debug, Clone, Default)]
pub struct ThermalMesh {
    nodes: Vec<Node>,
    elements: Vec<Element>,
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
        self.nodes.push(Node {
            position,
            temperature,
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
        if [conductivity, density, specific_heat]
            .iter()
            .any(|&v| !v.is_finite() || v <= 0.)
        {
            return Err(Error::InvalidMaterial);
        }
        let (volume, gradients) = shape_gradients(nodes.map(|id| self.nodes[id].position))
            .ok_or(Error::DegenerateTetra)?;
        let nodal_capacity = volume * density * specific_heat / 4.;
        if !nodal_capacity.is_finite() || nodal_capacity <= 0. {
            return Err(Error::InvalidMaterial);
        }
        self.elements.push(Element {
            nodes,
            gradients,
            conductivity,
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

    /// Fourier heat flux in W/m², constant inside each linear element.
    pub fn heat_flux(&self, element: usize) -> Option<Vec3> {
        let e = self.elements.get(element)?;
        let origin = self.nodes[e.nodes[0]].temperature;
        let mut gradient = Vec3::ZERO;
        for (&id, &g) in e.nodes.iter().zip(&e.gradients).skip(1) {
            gradient += g * (self.nodes[id].temperature - origin);
        }
        Some(-e.conductivity * gradient)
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
        self.solve(None)
    }

    /// Advance by dt seconds with backward Euler. On failure no temperatures change.
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidStep);
        }
        self.solve(Some(dt))
    }

    fn solve(&mut self, dt: Option<f64>) -> Result<(), Error> {
        // Solve for increments: (K + C/dt) ΔT = P - K T. Prescribed
        // temperatures have zero increment, so omit their rows and columns.
        let mut rhs = Vec::new();
        let mut row = vec![None; self.nodes.len()];
        for (id, node) in self.nodes.iter().enumerate() {
            if !node.fixed {
                row[id] = Some(rhs.len());
                rhs.push(node.power);
            }
        }
        if rhs.is_empty() {
            return Ok(());
        }
        let mut entries = Vec::new();
        for (index, e) in self.elements.iter().enumerate() {
            let flux = self.heat_flux(index).unwrap();
            for (&i, &gi) in e.nodes.iter().zip(&e.gradients) {
                let Some(r) = row[i] else { continue };
                rhs[r] += e.volume * gi.dot(flux);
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
        let matrix = CsrMatrix::from_triplets(rhs.len(), entries).map_err(Error::Solve)?;
        let mut next = matrix
            .solve(&rhs, 1e-11, 4 * rhs.len() + 32)
            .map_err(Error::Solve)?;
        for (temp, node) in next.iter_mut().zip(self.nodes.iter().filter(|n| !n.fixed)) {
            *temp += node.temperature;
            if !temp.is_finite() {
                return Err(Error::NonFinite);
            }
        }
        for (node, temp) in self.nodes.iter_mut().filter(|n| !n.fixed).zip(next) {
            node.temperature = temp;
        }
        Ok(())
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
