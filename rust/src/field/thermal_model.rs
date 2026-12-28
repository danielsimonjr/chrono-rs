//! ChFEModelThermal and ChFEModelThermoDeformation over a mesh of field
//! elements (ChFieldElementTetrahedron4 and ChFieldElementHexahedron8).
//!
//! The temperature of a ChFieldDataTemperature is a velocity-level state:
//! the II-order steppers treat T as the speed of a dummy integral, the heat
//! capacity ρ c Nᵢ Nⱼ as mass and the conduction dNdXᵀ k dNdX as damping;
//! the K block is zero. ChFEModelThermoDeformation couples the fields only
//! through the thermal stretch of the stress (F_m = F / αₜ); its tangent
//! leaves out both cross blocks (ChFEModelThermoDeformation.h, comment in
//! PointComputeKRMmatrices), so the system matrix is block diagonal and one
//! Newton iteration solves the thermal and the mechanical block at the same
//! iterate. Temperatures in K, nodal heat in W (positive into the body),
//! time in s; the mechanical units are those of [super::model].

use super::conduction::{heat_flux_points, heat_krm, heat_loads};
use super::deformation::{internal_loads, FieldElement, PointTensors};
use super::fe_model::FieldModel;
use super::heat::{face_load, volume_source, HeatLoad, ThermalMaterial, ThermoelasticMaterial};
use super::model::{
    euler_implicit, DeformationModel, Element, Error, Implicit, NewtonReport, Stretch,
    MAX_ELEMENTS, MAX_FACTOR_ENTRIES, MAX_NODES,
};
use super::node_field::{free_offsets, FieldData, FieldKind};
use super::visual::AuxiliaryData;
use crate::constrained_hht::ImplicitSettings;
use crate::linear::CsrMatrix;
use crate::math::Vec3;

/// Most face loads and volume sources of one model.
pub const MAX_ELEMENT_LOADS: usize = 6 * MAX_ELEMENTS;
/// Most temperature links of one model.
pub const MAX_LINKS: usize = MAX_NODES;

/// A bilateral constraint on the temperature field. A first-order field
/// takes it at the velocity level: ChTimestepperEulerImplicit solves it with
/// a Lagrange multiplier in each Newton iteration and tests dt |C| with
/// the residual. The offset is the ChFunctionRamp offset + rate t (rate 0
/// for the ChFunctionConst of SetOffset(double)), at the end of the step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TemperatureLink {
    /// ChLinkField: T(node) = offset + rate t.
    Node { node: usize, offset: f64, rate: f64 },
    /// ChLinkFieldField: T(a) − T(b) = offset + rate t.
    Pair {
        a: usize,
        b: usize,
        offset: f64,
        rate: f64,
    },
}

impl TemperatureLink {
    // Constrained nodes with their Jacobian entries, and the offset at t.
    pub(super) fn terms(&self, t: f64) -> ([(usize, f64); 2], usize, f64) {
        match *self {
            Self::Node { node, offset, rate } => ([(node, 1.), (node, 0.)], 1, offset + rate * t),
            Self::Pair { a, b, offset, rate } => ([(a, 1.), (b, -1.)], 2, offset + rate * t),
        }
    }

    /// The offset at time 0 and its rate.
    pub fn offset(&self) -> (f64, f64) {
        match *self {
            Self::Node { offset, rate, .. } | Self::Pair { offset, rate, .. } => (offset, rate),
        }
    }

    /// GetConstraintViolation at time `t` from `value`, the state of the
    /// node or the difference of the states of a pair: value − offset. The
    /// pair of the class adds the offset instead (ChLinkFieldNode.cpp:277,
    /// against the − offset its IntLoadConstraint_C solves);
    /// `compiled_quirks` repeats that.
    pub fn violation(&self, value: f64, t: f64, compiled_quirks: bool) -> f64 {
        let (_, _, target) = self.terms(t);
        match self {
            Self::Pair { .. } if compiled_quirks => value + target,
            _ => value - target,
        }
    }
}

/// A heat loader on a face or on the volume of an element of the model
/// (a ChLoad in a ChLoadContainer). The loaders are not stiff: they enter
/// the residual at the current temperatures and add nothing to the tangent.
///
/// `compiled_quirks` reproduces the archived results: the face-3 Jacobian
/// of a tetrahedron and the radiation law of [HeatLoad::flux], and the
/// scatter of ChLoad::LoadIntLoadResidual_F (ChLoad.cpp:143-150), which
/// advances its row in Q only over nodes that are not fixed, so a fixed
/// node shifts the heat of the following nodes onto the nodes before them.
/// By default each node takes its own heat.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ElementLoad {
    /// ChLoaderHeatFlux, ChLoaderHeatConvection or ChLoaderHeatRadiation on
    /// a ChFieldElementLoadableSurface of a face (0–3 of a tetrahedron,
    /// 0–5 of a hexahedron), with the rule `order` (SetIntegrationPoints)
    /// and the compiled results when `compiled_quirks` is set.
    Face {
        element: usize,
        face: usize,
        load: HeatLoad,
        order: usize,
        compiled_quirks: bool,
    },
    /// ChLoaderHeatVolumetricSource on a ChFieldElementLoadableVolume, in
    /// W/m³.
    Volume {
        element: usize,
        source: f64,
        order: usize,
        compiled_quirks: bool,
    },
}

impl ElementLoad {
    /// GetVolumeHeatFlux of ChLoaderHeatVolumetricSource, in W/m³; None for
    /// a face load.
    pub fn volume_heat_flux(&self) -> Option<f64> {
        match *self {
            Self::Volume { source, .. } => Some(source),
            Self::Face { .. } => None,
        }
    }

    /// The surface load of a face load; None for a volumetric source.
    pub fn surface_load(&self) -> Option<HeatLoad> {
        match *self {
            Self::Face { load, .. } => Some(load),
            Self::Volume { .. } => None,
        }
    }

    fn compiled_quirks(&self) -> bool {
        match *self {
            Self::Face {
                compiled_quirks, ..
            }
            | Self::Volume {
                compiled_quirks, ..
            } => compiled_quirks,
        }
    }
}

/// ChFEModelThermal with its ChFieldTemperature.
#[derive(Clone, Debug)]
pub struct ThermalModel {
    material: ThermalMaterial,
    reference: Vec<Vec3>,
    temperatures: Vec<f64>,
    // The dummy position-level state of ChFieldDataTemperature.
    integral: Vec<f64>,
    fixed: Vec<bool>,
    loads: Vec<f64>,
    elements: Vec<Element>,
    element_loads: Vec<ElementLoad>,
    links: Vec<TemperatureLink>,
    // The Lagrange multipliers of the links, in W.
    multipliers: Vec<f64>,
    time: f64,
}

impl ThermalModel {
    /// An empty model with one material.
    pub fn new(material: ThermalMaterial) -> Self {
        Self {
            material,
            reference: Vec::new(),
            temperatures: Vec::new(),
            integral: Vec::new(),
            fixed: Vec::new(),
            loads: Vec::new(),
            elements: Vec::new(),
            element_loads: Vec::new(),
            links: Vec::new(),
            multipliers: Vec::new(),
            time: 0.,
        }
    }

    /// Adds a ChLinkField or ChLinkFieldField. The nodes must be free (a
    /// fixed node has no state to constrain) and distinct. Returns its index.
    pub fn add_link(&mut self, link: TemperatureLink) -> Result<usize, Error> {
        let (terms, count, _) = link.terms(0.);
        let free = |n: usize| self.fixed.get(n) == Some(&false);
        let (offset, rate) = link.offset();
        if !(offset.is_finite() && rate.is_finite())
            || !terms[..count].iter().all(|&(n, _)| free(n))
            || (count == 2 && terms[0].0 == terms[1].0)
            || self.links.len() >= MAX_LINKS
        {
            return Err(Error::InvalidInput);
        }
        self.links.push(link);
        self.multipliers.push(0.);
        Ok(self.links.len() - 1)
    }

    pub fn links(&self) -> &[TemperatureLink] {
        &self.links
    }

    /// The multiplier `react` of a link after the last step: the heat in W
    /// the link puts into its node (into node a of a pair, and out of node
    /// b), since the residual takes Cqᵀ L. ChLinkFieldField's
    /// GetReactionOnNode1 gives it with this sign; ChLinkField's
    /// GetReactionOnNode (ChLinkFieldNode.h:79) returns −react, the heat
    /// the node gives the link.
    pub fn link_reaction(&self, link: usize) -> Option<f64> {
        self.multipliers.get(link).copied()
    }

    /// GetConstraintViolation of a link at the current temperatures and
    /// time ([TemperatureLink::violation]): T − offset, or T(a) − T(b) −
    /// offset for a pair, where a satisfied pair with offset 4 reports 8
    /// with `compiled_quirks`.
    pub fn link_violation(&self, link: usize, compiled_quirks: bool) -> Option<f64> {
        let link = self.links.get(link)?;
        let (terms, count, _) = link.terms(self.time);
        let value: f64 = terms[..count]
            .iter()
            .map(|&(n, q)| q * self.temperatures[n])
            .sum();
        Some(link.violation(value, self.time, compiled_quirks))
    }

    pub fn material(&self) -> &ThermalMaterial {
        &self.material
    }
    pub fn time(&self) -> f64 {
        self.time
    }
    pub fn node_count(&self) -> usize {
        self.reference.len()
    }
    pub fn element_count(&self) -> usize {
        self.elements.len()
    }
    /// Node indices of an element, in the order given to it.
    pub fn element_nodes(&self, element: usize) -> Option<&[usize]> {
        self.elements.get(element).map(|e| e.nodes.as_slice())
    }
    pub fn temperatures(&self) -> &[f64] {
        &self.temperatures
    }

    /// A node at its reference position with a temperature in K.
    pub fn add_node(&mut self, reference: Vec3, temperature: f64) -> Result<usize, Error> {
        if !reference.is_finite() || !temperature.is_finite() || self.reference.len() >= MAX_NODES {
            return Err(Error::InvalidInput);
        }
        self.reference.push(reference);
        self.temperatures.push(temperature);
        self.integral.push(0.);
        self.fixed.push(false);
        self.loads.push(0.);
        Ok(self.reference.len() - 1)
    }

    /// ChFieldDataState::SetFixed: a fixed node keeps its temperature. A
    /// node with a link cannot be fixed.
    pub fn set_fixed(&mut self, node: usize, fixed: bool) -> Result<(), Error> {
        let linked = self.links.iter().any(|l| {
            let (terms, count, _) = l.terms(0.);
            terms[..count].iter().any(|&(n, _)| n == node)
        });
        if fixed && linked {
            return Err(Error::InvalidInput);
        }
        *self.fixed.get_mut(node).ok_or(Error::InvalidInput)? = fixed;
        Ok(())
    }

    /// ChFieldDataTemperature::T, the temperature in K.
    pub fn set_temperature(&mut self, node: usize, temperature: f64) -> Result<(), Error> {
        if !temperature.is_finite() {
            return Err(Error::InvalidInput);
        }
        *self.temperatures.get_mut(node).ok_or(Error::InvalidInput)? = temperature;
        Ok(())
    }

    /// ChFieldDataGeneric::Load, a constant nodal heat in W.
    pub fn set_load(&mut self, node: usize, heat: f64) -> Result<(), Error> {
        if !heat.is_finite() {
            return Err(Error::InvalidInput);
        }
        *self.loads.get_mut(node).ok_or(Error::InvalidInput)? = heat;
        Ok(())
    }

    /// A ChFieldElementTetrahedron4 on four nodes.
    pub fn add_tetrahedron(&mut self, nodes: [usize; 4]) -> Result<usize, Error> {
        let x = self.corners(&nodes)?;
        self.add(
            FieldElement::Tetrahedron4(std::array::from_fn(|i| x[i])),
            &nodes,
        )
    }

    /// A ChFieldElementHexahedron8 on eight nodes, in the order of the class.
    pub fn add_hexahedron(&mut self, nodes: [usize; 8]) -> Result<usize, Error> {
        let x = self.corners(&nodes)?;
        self.add(
            FieldElement::Hexahedron8(std::array::from_fn(|i| x[i])),
            &nodes,
        )
    }

    /// SetQuadratureOrder of one element; `None` restores the default.
    pub fn set_quadrature_order(
        &mut self,
        element: usize,
        order: Option<usize>,
    ) -> Result<(), Error> {
        let e = self.elements.get(element).ok_or(Error::InvalidInput)?;
        heat_loads(&e.shape, &self.material, &vec![0.; e.nodes.len()], order)?;
        self.elements[element].order = order;
        Ok(())
    }

    fn corners(&self, nodes: &[usize]) -> Result<Vec<Vec3>, Error> {
        if self.elements.len() >= MAX_ELEMENTS
            || nodes.iter().any(|&n| n >= self.reference.len())
            || (1..nodes.len()).any(|i| nodes[..i].contains(&nodes[i]))
        {
            return Err(Error::InvalidInput);
        }
        Ok(nodes.iter().map(|&n| self.reference[n]).collect())
    }

    fn add(&mut self, shape: FieldElement, nodes: &[usize]) -> Result<usize, Error> {
        // A nonpositive reference Jacobian is rejected here, not in a step.
        heat_loads(&shape, &self.material, &vec![0.; nodes.len()], None)?;
        self.elements.push(Element {
            shape,
            nodes: nodes.to_vec(),
            order: None,
            data: 0..0,
            removed: false,
        });
        Ok(self.elements.len() - 1)
    }

    fn local(&self, e: &Element) -> Vec<f64> {
        e.nodes.iter().map(|&n| self.temperatures[n]).collect()
    }

    /// Adds a face load or a volume source, checked at the current
    /// temperatures; returns its index.
    pub fn add_element_load(&mut self, load: ElementLoad) -> Result<usize, Error> {
        if self.element_loads.len() >= MAX_ELEMENT_LOADS {
            return Err(Error::InvalidInput);
        }
        self.load_heat(&load)?;
        self.element_loads.push(load);
        Ok(self.element_loads.len() - 1)
    }

    pub fn element_loads(&self) -> &[ElementLoad] {
        &self.element_loads
    }

    // The heat of one loader per model node, as (node, W) pairs.
    fn load_heat(&self, load: &ElementLoad) -> Result<Vec<(usize, f64)>, Error> {
        match *load {
            ElementLoad::Face {
                element,
                face,
                load,
                order,
                compiled_quirks,
            } => {
                let e = self.elements.get(element).ok_or(Error::InvalidInput)?;
                let q = face_load(&e.shape, &self.local(e), face, load, order, compiled_quirks)?;
                Ok(q.into_iter().map(|(i, w)| (e.nodes[i], w)).collect())
            }
            ElementLoad::Volume {
                element,
                source,
                order,
                ..
            } => {
                let e = self.elements.get(element).ok_or(Error::InvalidInput)?;
                let q = volume_source(&e.shape, source, order)?;
                Ok(e.nodes.iter().copied().zip(q).collect())
            }
        }
    }

    /// IntLoadResidual_F: per node the internal heat, the nodal load and the
    /// element loads, in W; zero at fixed nodes.
    pub fn residual(&self) -> Result<Vec<f64>, Error> {
        let mut r: Vec<f64> = self
            .loads
            .iter()
            .zip(&self.fixed)
            .map(|(&l, &fixed)| if fixed { 0. } else { l })
            .collect();
        for e in self.elements.iter().filter(|e| !e.removed) {
            let q = heat_loads(&e.shape, &self.material, &self.local(e), e.order)?;
            for (&n, qi) in e.nodes.iter().zip(q) {
                if !self.fixed[n] {
                    r[n] += qi;
                }
            }
        }
        for load in &self.element_loads {
            let heat = self.load_heat(load)?;
            let mut row = heat.iter().map(|&(_, q)| q);
            for &(n, q) in &heat {
                if self.fixed[n] {
                    continue;
                }
                // The compiled scatter takes the next row of Q for each free
                // node, whatever node the row belongs to.
                let qi = if load.compiled_quirks() {
                    row.next().unwrap_or(0.)
                } else {
                    q
                };
                r[n] += qi;
            }
        }
        Ok(r)
    }

    fn offsets(&self) -> (Vec<Option<usize>>, usize) {
        free_offsets(self.fixed.iter().copied(), 1)
    }

    // r R + m M over the free nodes.
    fn assemble(
        &self,
        offsets: &[Option<usize>],
        size: usize,
        r: f64,
        m: f64,
    ) -> Result<CsrMatrix, Error> {
        CsrMatrix::from_triplets(size, self.triplets(offsets, r, m, 0)?)
            .map_err(|_| Error::SolveFailed)
    }

    // The entries of r R + m M, with room for `extra` more.
    fn triplets(
        &self,
        offsets: &[Option<usize>],
        r: f64,
        m: f64,
        extra: usize,
    ) -> Result<Vec<(usize, usize, f64)>, Error> {
        let mut triplets = Vec::with_capacity(
            self.elements
                .iter()
                .map(|e| e.nodes.len().pow(2))
                .sum::<usize>()
                + extra,
        );
        for e in self.elements.iter().filter(|e| !e.removed) {
            let h = heat_krm(&e.shape, &self.material, &self.local(e), r, m, e.order)?;
            let width = e.nodes.len();
            for (a, &na) in e.nodes.iter().enumerate() {
                let Some(oa) = offsets[na] else { continue };
                for (b, &nb) in e.nodes.iter().enumerate() {
                    let Some(ob) = offsets[nb] else { continue };
                    triplets.push((oa, ob, h[a * width + b]));
                }
            }
        }
        Ok(triplets)
    }

    /// One step of ChTimestepperEulerImplicit, as
    /// [DeformationModel::step_euler_implicit] with T as the velocity:
    /// R = dt F(T) + M (T₀ − T) in J, H = M + dt R. On error the state is
    /// unchanged.
    pub fn step_euler_implicit(
        &mut self,
        dt: f64,
        settings: ImplicitSettings,
    ) -> Result<NewtonReport, Error> {
        euler_implicit(self, dt, settings)
    }
}

fn solve(matrix: &CsrMatrix, rhs: &[f64]) -> Result<Vec<f64>, Error> {
    let lu = matrix
        .factor_lu_ordered(MAX_FACTOR_ENTRIES)
        .map_err(|_| Error::SolveFailed)?;
    let x = lu.solve(rhs).map_err(|_| Error::SolveFailed)?;
    if x.iter().all(|v| v.is_finite()) {
        Ok(x)
    } else {
        Err(Error::SolveFailed)
    }
}

impl Implicit for ThermalModel {
    fn gather(&self) -> (Vec<f64>, Vec<f64>) {
        let free = |values: &[f64]| -> Vec<f64> {
            values
                .iter()
                .zip(&self.fixed)
                .filter(|(_, &f)| !f)
                .map(|(&v, _)| v)
                .collect()
        };
        (free(&self.integral), free(&self.temperatures))
    }
    fn scatter(&mut self, x: &[f64], v: &[f64]) {
        let (offsets, _) = self.offsets();
        for (n, offset) in offsets.iter().enumerate() {
            if let Some(o) = *offset {
                self.integral[n] = x[o];
                self.temperatures[n] = v[o];
            }
        }
    }
    fn newton_residual(&mut self, dt: f64, w: &[f64]) -> Result<Vec<f64>, Error> {
        let (offsets, size) = self.offsets();
        let f = self.residual()?;
        // M w element by element, fixed nodes left out.
        let mut out = vec![0.; size];
        for e in self.elements.iter().filter(|e| !e.removed) {
            let m = heat_krm(&e.shape, &self.material, &self.local(e), 0., 1., e.order)?;
            let width = e.nodes.len();
            for (a, &na) in e.nodes.iter().enumerate() {
                let Some(oa) = offsets[na] else { continue };
                let mut sum = 0.;
                for (b, &nb) in e.nodes.iter().enumerate() {
                    let Some(ob) = offsets[nb] else { continue };
                    sum += m[a * width + b] * w[ob];
                }
                out[oa] += sum;
            }
        }
        for (n, offset) in offsets.iter().enumerate() {
            if let Some(o) = *offset {
                out[o] += f[n] * dt;
            }
        }
        // dt Cqᵀ L, then dt C of each link (LoadConstraint_C with
        // c_vel = 1, scaled by dt as the convergence test does).
        let t = self.time + dt;
        let mut violations = Vec::with_capacity(self.links.len());
        for (link, &l) in self.links.iter().zip(&self.multipliers) {
            let (terms, count, target) = link.terms(t);
            let mut c = -target;
            for &(n, q) in &terms[..count] {
                let o = offsets[n].ok_or(Error::InvalidInput)?;
                out[o] += dt * q * l;
                c += q * self.temperatures[n];
            }
            violations.push(dt * c);
        }
        out.extend(violations);
        Ok(out)
    }
    fn newton_solve(&mut self, dt: f64, rhs: &[f64]) -> Result<Vec<f64>, Error> {
        let (offsets, size) = self.offsets();
        if self.links.is_empty() {
            return solve(&self.assemble(&offsets, size, dt, 1.)?, rhs);
        }
        // [H Cqᵀ; Cq 0] [Ds; y] = [R; −C], then Dl = −y and L += Dl / dt.
        // The link rows follow the temperatures; the fill-reducing order of
        // the factorization places them.
        let total = size + self.links.len();
        let mut triplets = self.triplets(&offsets, dt, 1., 4 * self.links.len())?;
        for (j, link) in self.links.iter().enumerate() {
            let (terms, count, _) = link.terms(0.);
            for &(n, q) in &terms[..count] {
                let o = offsets[n].ok_or(Error::InvalidInput)?;
                triplets.push((o, size + j, q));
                triplets.push((size + j, o, q));
            }
        }
        let kkt = CsrMatrix::from_triplets(total, triplets).map_err(|_| Error::SolveFailed)?;
        let mut b = rhs.to_vec();
        for v in &mut b[size..] {
            *v /= -dt;
        }
        let x = solve(&kkt, &b)?;
        for (l, y) in self.multipliers.iter_mut().zip(&x[size..]) {
            *l -= y / dt;
        }
        Ok(x[..size].to_vec())
    }
    fn begin_step(&mut self) {
        self.multipliers.fill(0.);
    }
    fn time(&self) -> f64 {
        self.time
    }
    fn set_time(&mut self, time: f64) {
        self.time = time;
    }
}

/// ChFEModelThermoDeformation with its ChFieldTemperature and
/// ChFieldDisplacement3D on the same nodes and elements.
#[derive(Clone, Debug)]
pub struct ThermoDeformationModel {
    mechanics: DeformationModel,
    pub(super) heat: ThermalModel,
    material: ThermoelasticMaterial,
}

impl ThermoDeformationModel {
    /// An empty model with one ChMaterial3DThermalStress: the stress law
    /// gives the stress and the mass, the thermal law the conduction and
    /// the capacity, and the density of the wrapper the automatic gravity.
    pub fn new(material: &ThermoelasticMaterial) -> Result<Self, Error> {
        let mut mechanics = DeformationModel::new(material.stress.clone())?;
        mechanics.stretch = Some(Stretch {
            coefficient: material.expansion(),
            rest: material.rest_temperature(),
            temperatures: Vec::new(),
        });
        mechanics.gravity_density = Some(material.density());
        Ok(Self {
            mechanics,
            heat: ThermalModel::new(material.thermal.clone()),
            material: material.clone(),
        })
    }

    /// GetMaterial: the ChMaterial3DThermalStress of the model.
    pub fn material(&self) -> &ThermoelasticMaterial {
        &self.material
    }

    /// GetAutomaticGravity, as [DeformationModel::automatic_gravity].
    pub fn automatic_gravity(&self) -> Option<(Vec3, usize)> {
        self.mechanics.automatic_gravity()
    }

    /// [DeformationModel::set_compiled_quirks] of the mechanical part.
    pub fn set_compiled_quirks(&mut self, compiled_quirks: bool) {
        self.mechanics.set_compiled_quirks(compiled_quirks);
    }

    /// The mechanical part, with positions, velocities and the residual.
    pub fn mechanics(&self) -> &DeformationModel {
        &self.mechanics
    }
    /// The thermal part, with temperatures and the heat residual.
    pub fn heat(&self) -> &ThermalModel {
        &self.heat
    }
    pub fn time(&self) -> f64 {
        self.heat.time
    }

    // Copies the temperatures into the stretch of the mechanical part.
    fn couple(&mut self) {
        if let Some(s) = self.mechanics.stretch.as_mut() {
            s.temperatures.clone_from(&self.heat.temperatures);
        }
    }

    /// A node at rest at its reference position, with a temperature in K.
    pub fn add_node(&mut self, reference: Vec3, temperature: f64) -> Result<usize, Error> {
        if !temperature.is_finite() {
            return Err(Error::InvalidInput);
        }
        let id = self.mechanics.add_node(reference)?;
        self.heat.add_node(reference, temperature)?;
        self.couple();
        Ok(id)
    }

    /// Fixes the displacement of a node.
    pub fn set_fixed(&mut self, node: usize, fixed: bool) -> Result<(), Error> {
        self.mechanics.set_fixed(node, fixed)
    }
    /// Fixes the temperature of a node.
    pub fn set_temperature_fixed(&mut self, node: usize, fixed: bool) -> Result<(), Error> {
        self.heat.set_fixed(node, fixed)
    }
    pub fn set_temperature(&mut self, node: usize, temperature: f64) -> Result<(), Error> {
        self.heat.set_temperature(node, temperature)?;
        self.couple();
        Ok(())
    }
    /// A constant nodal force in N.
    pub fn set_load(&mut self, node: usize, force: Vec3) -> Result<(), Error> {
        self.mechanics.set_load(node, force)
    }
    /// Apply pressure to the displacement field without adding heat.
    pub fn add_pressure(&mut self, load: super::model::FacePressure) -> Result<usize, Error> {
        self.mechanics.add_pressure(load)
    }
    /// ChFieldDataPos3D::SetPos and SetPosDt of the displacement field.
    pub fn set_state(&mut self, node: usize, position: Vec3, velocity: Vec3) -> Result<(), Error> {
        self.mechanics.set_state(node, position, velocity)
    }

    /// A constant nodal heat in W.
    pub fn set_heat_load(&mut self, node: usize, heat: f64) -> Result<(), Error> {
        self.heat.set_load(node, heat)
    }
    /// A heat loader on a face or the volume of an element, as
    /// [ThermalModel::add_element_load].
    pub fn add_element_load(&mut self, load: ElementLoad) -> Result<usize, Error> {
        self.heat.add_element_load(load)
    }
    /// SetAutomaticGravity, as [DeformationModel::set_automatic_gravity].
    pub fn set_automatic_gravity(&mut self, gravity: Option<(Vec3, usize)>) -> Result<(), Error> {
        self.mechanics.set_automatic_gravity(gravity)
    }

    /// A ChFieldElementTetrahedron4 on four nodes.
    pub fn add_tetrahedron(&mut self, nodes: [usize; 4]) -> Result<usize, Error> {
        // Both parts check the same corners: the second cannot fail.
        let id = self.mechanics.add_tetrahedron(nodes)?;
        self.heat.add_tetrahedron(nodes)?;
        Ok(id)
    }

    /// A ChFieldElementHexahedron8 on eight nodes, in the order of the class.
    pub fn add_hexahedron(&mut self, nodes: [usize; 8]) -> Result<usize, Error> {
        let id = self.mechanics.add_hexahedron(nodes)?;
        self.heat.add_hexahedron(nodes)?;
        Ok(id)
    }

    /// SetQuadratureOrder of one element; `None` restores the default.
    pub fn set_quadrature_order(
        &mut self,
        element: usize,
        order: Option<usize>,
    ) -> Result<(), Error> {
        let e = self.heat.elements.get(element).ok_or(Error::InvalidInput)?;
        heat_loads(
            &e.shape,
            &self.heat.material,
            &vec![0.; e.nodes.len()],
            order,
        )?;
        internal_loads(
            &e.shape,
            self.mechanics.material(),
            e.shape.nodes(),
            &vec![Vec3::ZERO; e.nodes.len()],
            order,
        )?;
        self.mechanics.set_quadrature_order(element, order)?;
        self.heat.set_quadrature_order(element, order)
    }

    /// The mechanical residual at the current temperatures, as
    /// [DeformationModel::residual].
    pub fn residual(&self) -> Result<Vec<Vec3>, Error> {
        self.mechanics.residual()
    }

    /// One step of ChTimestepperEulerImplicit on both fields: each Newton
    /// iteration solves the block-diagonal system at the iterate, and the
    /// stopping test takes |R|∞ over the thermal (J) and the mechanical
    /// (N s) entries together, as the class does. On error the state is
    /// unchanged.
    pub fn step_euler_implicit(
        &mut self,
        dt: f64,
        settings: ImplicitSettings,
    ) -> Result<NewtonReport, Error> {
        euler_implicit(self, dt, settings)
    }
}

impl Implicit for ThermoDeformationModel {
    fn gather(&self) -> (Vec<f64>, Vec<f64>) {
        let (mut x, mut v) = Implicit::gather(&self.heat);
        let (xm, vm) = Implicit::gather(&self.mechanics);
        x.extend(xm);
        v.extend(vm);
        (x, v)
    }
    fn scatter(&mut self, x: &[f64], v: &[f64]) {
        let n = self.heat.offsets().1;
        Implicit::scatter(&mut self.heat, &x[..n], &v[..n]);
        Implicit::scatter(&mut self.mechanics, &x[n..], &v[n..]);
        self.couple();
    }
    fn newton_residual(&mut self, dt: f64, w: &[f64]) -> Result<Vec<f64>, Error> {
        let n = self.heat.offsets().1;
        let mut r = self.heat.newton_residual(dt, &w[..n])?;
        r.extend(self.mechanics.newton_residual(dt, &w[n..])?);
        Ok(r)
    }
    fn newton_solve(&mut self, dt: f64, rhs: &[f64]) -> Result<Vec<f64>, Error> {
        let n = self.heat.offsets().1;
        // Block diagonal: no cross blocks couple the two solves.
        let mut d = if n == 0 {
            Vec::new()
        } else {
            self.heat.newton_solve(dt, &rhs[..n])?
        };
        if rhs.len() > n {
            d.extend(self.mechanics.newton_solve(dt, &rhs[n..])?);
        }
        Ok(d)
    }
    fn time(&self) -> f64 {
        self.heat.time
    }
    fn set_time(&mut self, time: f64) {
        self.heat.time = time;
        Implicit::set_time(&mut self.mechanics, time);
    }
    fn end_step(&mut self) -> Result<(), Error> {
        Implicit::end_step(&mut self.mechanics)
    }
}

#[cfg(test)]
mod tests;

impl ThermalModel {
    /// get_data_per_matpoint_aux of one element: the heat flux q of
    /// ChFieldDataAuxiliaryThermal at each point, in W/m², at the current
    /// temperatures. None for an unknown or removed element.
    pub fn heat_flux_points(&self, element: usize) -> Option<Result<Vec<Vec3>, Error>> {
        let e = self.elements.get(element).filter(|e| !e.removed)?;
        Some(
            heat_flux_points(&e.shape, &self.material, &self.local(e), e.order)
                .map_err(Error::from),
        )
    }
}

impl ThermoDeformationModel {
    /// get_data_per_matpoint_aux of one element: F, F_m and S of
    /// ChFieldDataAuxiliaryThermoDeformation at each point.
    pub fn point_tensors(&self, element: usize) -> Option<Result<Vec<PointTensors>, Error>> {
        self.mechanics.point_tensors(element)
    }

    /// The heat flux q of ChFieldDataAuxiliaryThermoDeformation at each
    /// point.
    pub fn heat_flux_points(&self, element: usize) -> Option<Result<Vec<Vec3>, Error>> {
        self.heat.heat_flux_points(element)
    }
}

impl FieldModel for ThermalModel {
    /// One ChFieldTemperature.
    fn field_kinds(&self) -> &'static [FieldKind] {
        &[FieldKind::Temperature]
    }
    fn element_slots(&self) -> usize {
        self.elements.len()
    }
    fn element_at(&self, id: usize) -> Option<(&FieldElement, &[usize])> {
        self.elements
            .get(id)
            .filter(|e| !e.removed)
            .map(|e| (&e.shape, e.nodes.as_slice()))
    }
    fn remove_element(&mut self, id: usize) -> bool {
        match self.elements.get_mut(id) {
            Some(e) if !e.removed => {
                e.removed = true;
                true
            }
            _ => false,
        }
    }
    fn node_reference(&self, node: usize) -> Option<Vec3> {
        self.reference.get(node).copied()
    }
    fn quadrature_order(&self, id: usize) -> Option<usize> {
        let e = self.elements.get(id).filter(|e| !e.removed)?;
        Some(e.order.unwrap_or(e.shape.default_order()))
    }
    /// ChFieldDataAuxiliaryThermal.
    fn auxiliary_data(&self, id: usize) -> Result<Vec<AuxiliaryData>, Error> {
        let all = self.heat_flux_points(id).transpose()?.unwrap_or_default();
        let one = |q| AuxiliaryData {
            tensors: None,
            heat_flux: Some(q),
        };
        Ok(all.into_iter().map(one).collect())
    }
    fn model_nodes(&self) -> usize {
        self.reference.len()
    }
    /// ChFieldDataTemperature: StateDt the temperature T in K (the
    /// velocity-level state of the first-order field), State its dummy
    /// position-level integral, Load the nodal heat in W.
    fn node_data(&self, node: usize, field: usize) -> Option<FieldData> {
        if field != 0 || node >= self.reference.len() {
            return None;
        }
        let mut d = FieldData::new(FieldKind::Temperature)?;
        d.set_state(&[self.integral[node]]).ok()?;
        d.set_state_dt(&[self.temperatures[node]]).ok()?;
        d.set_load(&[self.loads[node]]).ok()?;
        d.set_fixed(self.fixed[node]);
        Some(d)
    }
}

impl FieldModel for ThermoDeformationModel {
    /// The ChFieldTemperature, then the ChFieldDisplacement3D, as given to
    /// the constructor of the class.
    fn field_kinds(&self) -> &'static [FieldKind] {
        &[FieldKind::Temperature, FieldKind::Displacement3D]
    }
    fn element_slots(&self) -> usize {
        self.heat.element_slots()
    }
    fn element_at(&self, id: usize) -> Option<(&FieldElement, &[usize])> {
        self.heat.element_at(id)
    }
    fn remove_element(&mut self, id: usize) -> bool {
        // Both models hold the same elements under the same ids.
        if !self.heat.is_element_added(id) {
            return false;
        }
        self.heat.remove_element(id) && self.mechanics.remove_element(id)
    }
    fn node_reference(&self, node: usize) -> Option<Vec3> {
        self.heat.node_reference(node)
    }
    fn quadrature_order(&self, id: usize) -> Option<usize> {
        self.heat.quadrature_order(id)
    }
    /// ChFieldDataAuxiliaryThermoDeformation.
    fn auxiliary_data(&self, id: usize) -> Result<Vec<AuxiliaryData>, Error> {
        let mut all = self.mechanics.auxiliary_data(id)?;
        for (d, q) in all.iter_mut().zip(self.heat.auxiliary_data(id)?) {
            d.heat_flux = q.heat_flux;
        }
        Ok(all)
    }
    fn model_nodes(&self) -> usize {
        self.heat.model_nodes()
    }
    fn node_data(&self, node: usize, field: usize) -> Option<FieldData> {
        match field {
            0 => self.heat.node_data(node, 0),
            1 => self.mechanics.node_data(node, 0),
            _ => None,
        }
    }
}
