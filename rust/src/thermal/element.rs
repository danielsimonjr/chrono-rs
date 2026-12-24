//! Local scalar-field operations from ChElementTetraCorot_4_P.

use super::{Error, ThermalMesh, Vec3};
use crate::tetra::{polar_rotation, vector_gradient};

pub(super) fn capacity(volume: f64, k: f64, rho: f64, cp: f64) -> Result<f64, Error> {
    let c = volume * rho * cp / 4.;
    if [k, rho, cp, c].into_iter().all(|v| v.is_finite() && v > 0.) {
        Ok(c)
    } else {
        Err(Error::InvalidMaterial)
    }
}

/// Snapshot in local node order. Each scalar has one degree of freedom.
/// The C++ loadable advertises 12 slots but writes only four entries.
/// Matrix rows index nodes, and gradients are the four columns of B.
#[derive(Clone, Debug)]
pub struct ThermalElement {
    pub nodes: [usize; 4],
    pub active: [bool; 4],
    /// Count of preceding free mesh nodes. Only active slots have equations.
    pub offsets: [usize; 4],
    pub temperatures: [f64; 4],
    pub rates: [f64; 4],
    pub volume: f64,
    pub conductivity: f64,
    pub density: f64,
    pub specific_heat: f64,
    /// Each diagonal entry of the lumped heat capacity matrix in J/K.
    pub nodal_capacity: f64,
    pub gradients: [Vec3; 4],
    pub stiffness: [[f64; 4]; 4],
    /// Spatial gradient of temperature in K/m.
    pub gradient: Vec3,
    /// Internal conductive powers -K T in watts.
    pub internal: [f64; 4],
}

/// Shape functions, interpolated state and scalar load projection. For a
/// point source use `powers` directly. In volume quadrature multiply them
/// by the integration weight and the absolute Jacobian determinant.
#[derive(Clone, Copy, Debug)]
pub struct ThermalLoad {
    pub shape: [f64; 4],
    pub temperature: f64,
    pub powers: [f64; 4],
    pub det_j: f64,
}

fn weights(uvw: Vec3) -> Result<[f64; 4], Error> {
    let Vec3 { x: u, y: v, z: w } = uvw;
    let last = 1. - u - v - w;
    if !uvw.is_finite() || !last.is_finite() {
        return Err(Error::NonFinite);
    }
    Ok([u, v, w, last])
}

impl ThermalElement {
    /// K, R and M use the order in ComputeKRMmatricesGlobal. R is the
    /// lumped capacity. M vanishes for this first-order diffusion law.
    pub fn krm(&self, k: f64, r: f64, m: f64) -> Result<[[f64; 4]; 4], Error> {
        if ![k, r, m].into_iter().all(f64::is_finite) {
            return Err(Error::NonFinite);
        }
        let mut out = self.stiffness;
        for (i, row) in out.iter_mut().enumerate() {
            for a in row.iter_mut() {
                *a *= k;
            }
            row[i] += r * self.nodal_capacity;
        }
        if !out.iter().flatten().all(|x| x.is_finite()) {
            return Err(Error::NonFinite);
        }
        Ok(out)
    }

    /// Sample the field and distribute a scalar load as NᵀF.
    /// Coordinates are the weights at nodes 0, 1 and 2. As in ComputeNF, this
    /// also evaluates affine extrapolations outside the cell.
    pub fn load(&self, uvw: Vec3, value: f64) -> Result<ThermalLoad, Error> {
        let shape = weights(uvw)?;
        let powers = shape.map(|n| n * value);
        let temperature = shape
            .into_iter()
            .zip(self.temperatures)
            .map(|(n, t)| n * t)
            .sum::<f64>();
        let det_j = 6. * self.volume;
        if !powers.iter().all(|v| v.is_finite()) || !temperature.is_finite() || !det_j.is_finite() {
            return Err(Error::NonFinite);
        }
        Ok(ThermalLoad {
            shape,
            temperature,
            powers,
            det_j,
        })
    }

    /// Apply the local loadable state increment to all four temperatures,
    /// including fixed entries. The solver's active set is unaffected.
    pub fn increment(&self, delta: [f64; 4]) -> Result<[f64; 4], Error> {
        let next = std::array::from_fn(|i| self.temperatures[i] + delta[i]);
        next.iter()
            .all(|v| v.is_finite())
            .then_some(next)
            .ok_or(Error::NonFinite)
    }

    /// Polar rotation of the supplied current coordinates relative to
    /// this cell's geometry, returned as three columns. This diagnostic
    /// leaves the reference-frame scalar operators unchanged. A singular
    /// deformation is rejected; a mirrored one gets the negated reflection,
    /// as ChElementTetraCorot_4_P::UpdateRotation (ChElementTetraCorot_4.cpp:474-476).
    pub fn rotation(&self, positions: [Vec3; 4]) -> Result<[Vec3; 3], Error> {
        polar_rotation(vector_gradient(self.gradients, positions))
            .map_err(|_| Error::DegenerateTetra)
    }
}

impl ThermalMesh {
    /// Store a nodal field derivative in K/s for state exchange. First-order
    /// thermal solves take their initial conditions from temperatures alone.
    /// Fixed nodes retain this value until released, even when a prescribed
    /// temperature jump contributes to the heat balance.
    pub fn set_temperature_rate(&mut self, node: usize, rate: f64) -> Result<(), Error> {
        if !rate.is_finite() {
            return Err(Error::NonFinite);
        }
        self.nodes.get_mut(node).ok_or(Error::InvalidNode)?.rate = rate;
        Ok(())
    }

    pub fn temperature_rate(&self, node: usize) -> Option<f64> {
        self.nodes.get(node).map(|n| n.rate)
    }

    /// Install a constant material and rebuild its nodal capacity. This
    /// replaces any conductivity table, invalidates cached factors and
    /// leaves temperatures, rates and applied powers unchanged.
    pub fn set_material(
        &mut self,
        id: usize,
        conductivity: f64,
        density: f64,
        specific_heat: f64,
    ) -> Result<(), Error> {
        let e = self.elements.get_mut(id).ok_or(Error::InvalidElement)?;
        e.nodal_capacity = capacity(e.volume, conductivity, density, specific_heat)?;
        e.conductivity = conductivity;
        e.density = density;
        e.specific_heat = specific_heat;
        e.curve = None;
        self.direct = None;
        Ok(())
    }

    /// Read the local operators of a constant-material tetrahedron.
    /// The first query after changing the active set builds mesh offsets.
    pub fn element(&self, id: usize) -> Result<ThermalElement, Error> {
        let e = self.elements.get(id).ok_or(Error::InvalidElement)?;
        if e.curve.is_some() {
            return Err(Error::InvalidMaterial);
        }
        let offsets = self.offsets.get_or_init(|| {
            let mut n = 0;
            self.nodes
                .iter()
                .map(|node| {
                    let i = n;
                    if !node.fixed {
                        n += 1;
                    }
                    i
                })
                .collect()
        });
        let temperatures = e.nodes.map(|i| self.nodes[i].temperature);
        let gradient = e.gradient(temperatures);
        let scale = e.volume * e.conductivity;
        let stiffness = e.gradients.map(|a| e.gradients.map(|b| scale * a.dot(b)));
        let internal = e.gradients.map(|a| -scale * a.dot(gradient));
        if !gradient.is_finite()
            || !stiffness
                .iter()
                .flatten()
                .chain(&internal)
                .all(|x| x.is_finite())
        {
            return Err(Error::NonFinite);
        }
        Ok(ThermalElement {
            nodes: e.nodes,
            active: e.nodes.map(|i| !self.nodes[i].fixed),
            offsets: e.nodes.map(|i| offsets[i]),
            temperatures,
            rates: e.nodes.map(|i| self.nodes[i].rate),
            volume: e.volume,
            conductivity: e.conductivity,
            density: e.density,
            specific_heat: e.specific_heat,
            nodal_capacity: e.nodal_capacity,
            gradients: e.gradients,
            stiffness,
            gradient,
            internal,
        })
    }

    /// Add a point heater's power in watts to the existing nodal sources
    /// at the given barycentric coordinates. Positive values heat. Fixed
    /// nodes receive their share without redistributing it to free nodes.
    pub fn add_point_power(&mut self, id: usize, uvw: Vec3, watts: f64) -> Result<(), Error> {
        let ids = self.elements.get(id).ok_or(Error::InvalidElement)?.nodes;
        let mut n = weights(uvw)?;
        // A point exactly on the last face, e.g. (0.8, 0.1, 0.1),
        // can acquire a tiny negative fourth weight after subtraction.
        if n[3] < 0. && n[3] >= -4. * f64::EPSILON {
            n[3] = 0.;
        }
        if n.into_iter().any(|x| !(0.0..=1.0).contains(&x)) {
            return Err(Error::InvalidCoordinate);
        }
        let powers: [f64; 4] = std::array::from_fn(|i| self.nodes[ids[i]].power + n[i] * watts);
        if !powers.iter().all(|v| v.is_finite()) {
            return Err(Error::NonFinite);
        }
        for (id, power) in ids.into_iter().zip(powers) {
            self.nodes[id].power = power;
        }
        Ok(())
    }
}
