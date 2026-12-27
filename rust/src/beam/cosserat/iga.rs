// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Internal forces of one ChElementBeamIGA B-spline span.
//! Nodal forces are world vectors, torques are node-local.
use super::{apply, Inertia, PlasticState, Plasticity, Section};
use crate::{
    beam::euler::Load,
    bspline::Basis,
    math::{Frame, Quat, Vec3},
    quadrature::GaussLegendre,
};

use std::sync::Arc;
mod krm;
mod mesh_iga;
mod motion;
mod section;
pub use krm::{Acceleration, Krm};
pub use mesh_iga::MeshIga;
pub use motion::{Motion, Projection};

#[derive(Clone, Copy, Debug, Default)]
pub struct Node {
    pub frame: Frame,
    /// World velocity.
    pub velocity: Vec3,
    /// Angular velocity in the node frame.
    pub spin: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// Use 1 to 10 Gauss points. None uses FULL_EXACT, ceil(node_count/2).
    pub integration_points: Option<usize>,
    pub plasticity: Option<Plasticity>,
    /// Include centrifugal forces and gyroscopic moments.
    pub gyroscopic: bool,
    /// Use node speeds rather than Gauss-point speeds for quadratic terms.
    pub lumped_mass: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            integration_points: None,
            plasticity: None,
            gyroscopic: true,
            lumped_mass: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// Axial, shear Y/Z, twist, curvature Y/Z.
    pub strain: [f64; 6],
    /// Cut force and torque in section axes before damping.
    pub stress: [f64; 6],
    pub plastic: Option<PlasticState>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Response {
    pub loads: Vec<Load>,
    /// In descending knot parameter, following Chrono quadrature.
    pub points: Vec<Point>,
}

#[derive(Clone, Debug)]
struct Sample {
    values: Vec<f64>,
    derivatives: Vec<f64>,
    jacobian: f64,
    weight: f64,
    reference: [f64; 6],
}

fn weighted(nodes: &[Node], weights: &[f64], v: impl Fn(&Node) -> Vec3) -> Vec3 {
    nodes
        .iter()
        .zip(weights)
        .fold(Vec3::ZERO, |sum, (n, &a)| sum + v(n) * a)
}

fn twist(nodes: &[Node], weights: &[f64], base: Quat) -> Option<Vec3> {
    let mut sum = Vec3::ZERO;
    for (node, &a) in nodes.iter().zip(weights) {
        let (angle, axis) = (base.conjugate() * node.frame.rotation).angle_axis()?;
        sum += axis * angle * a;
    }
    Some(sum)
}

fn pair(a: Vec3, b: Vec3) -> [f64; 6] {
    [a.x, a.y, a.z, b.x, b.y, b.z]
}

impl Sample {
    // `rows` are the shape functions and their derivatives. The strains of the
    // reference nodes are subtracted from those of a deformed span.
    fn new(rows: Vec<Vec<f64>>, reference: &[Node], weight: f64) -> Option<Self> {
        let [values, derivatives]: [Vec<f64>; 2] = rows.try_into().ok()?;
        let jacobian = weighted(reference, &derivatives, |n| n.frame.position).norm();
        if !jacobian.is_normal() {
            return None;
        }
        let mut sample = Self {
            values,
            derivatives,
            jacobian,
            weight,
            reference: [0.; 6],
        };
        sample.reference = sample.geometry(reference, reference[0].frame.rotation)?.2;
        Some(sample)
    }

    // Chrono interpolates the signed angle-axis vectors relative to
    // node zero. Curvature uses a second pass relative to this cut.
    fn geometry(&self, nodes: &[Node], q0: Quat) -> Option<(Quat, Vec3, [f64; 6])> {
        let q = q0 * Quat::from_rotation_vector(twist(nodes, &self.values, q0)?)?;
        let dr = weighted(nodes, &self.derivatives, |n| n.frame.position) / self.jacobian;
        let k = twist(nodes, &self.derivatives, q)? / self.jacobian;
        let strain = pair(q.rotate_back(dr) - Vec3::X, k);
        strain
            .into_iter()
            .all(f64::is_finite)
            .then_some((q, dr, strain))
    }
}

/// A single span with 2 to 20 control frames, degree one less than the
/// frame count. Advance commits the plastic histories only, never the
/// supplied nodal kinematics. Time integration is left to the caller.
#[derive(Clone, Debug)]
pub struct Iga {
    basis: Basis,
    reference: Vec<Node>,
    samples: Vec<Sample>,
    length: f64,
    section: Arc<Section>,
    inertia: Inertia,
    options: Options,
    history: Vec<PlasticState>,
}

impl Iga {
    /// Supply the local knot window of length twice the control count,
    /// or use one clamped span on `[0,1]`. Initial strains are measured at
    /// each Gauss point and subtracted from subsequent deformations.
    /// To reproduce SetNodesCubic, explicitly select one Gauss point
    /// for the four frames. Otherwise use the generic order defaults.
    pub fn new(
        reference: &[Frame],
        knots: Option<Vec<f64>>,
        section: Section,
        inertia: Inertia,
        options: Options,
    ) -> Option<Self> {
        Self::with_section(reference, knots, Arc::new(section), inertia, options)
    }

    fn with_section(
        reference: &[Frame],
        knots: Option<Vec<f64>>,
        section: Arc<Section>,
        inertia: Inertia,
        options: Options,
    ) -> Option<Self> {
        let n = reference.len();
        let count = options.integration_points.unwrap_or(n.div_ceil(2));
        if !(2..=20).contains(&n)
            || !(1..=10).contains(&count)
            || options.plasticity.is_some_and(|law| !law.is_valid())
        {
            return None;
        }
        let nodes: Vec<_> = reference
            .iter()
            .map(|&frame| Node {
                frame,
                ..Default::default()
            })
            .collect();
        Self::validate(&nodes)?;
        let basis = Basis::new(n - 1, n, knots)?;
        let [u, v] = basis.domain();
        let (half, mid) = ((v - u) * 0.5, (v + u) * 0.5);
        let mut length = 0.;
        let mut samples = Vec::with_capacity(count);
        for &[eta, w] in GaussLegendre::new(count)?.points() {
            let (_, rows) = basis.evaluate(half * eta + mid, 1)?;
            let sample = Sample::new(rows, &nodes, w * half)?;
            length += w * sample.jacobian * half;
            samples.push(sample);
        }
        if !(length * inertia.section_mass().mass_per_length).is_normal() {
            return None;
        }
        let history = if options.plasticity.is_some() {
            vec![PlasticState::default(); count]
        } else {
            Vec::new()
        };
        Some(Self {
            basis,
            reference: nodes,
            samples,
            length,
            section,
            inertia,
            options,
            history,
        })
    }

    fn validate(nodes: &[Node]) -> Option<()> {
        nodes
            .iter()
            .all(|n| {
                n.frame.position.is_finite()
                    && (n.frame.rotation.norm() - 1.).abs() <= 1e-11
                    && n.velocity.is_finite()
                    && n.spin.is_finite()
            })
            .then_some(())
    }

    pub fn basis(&self) -> &Basis {
        &self.basis
    }
    pub fn integration_points(&self) -> usize {
        self.samples.len()
    }
    pub fn length(&self) -> f64 {
        self.length
    }
    pub fn mass_per_length(&self) -> f64 {
        self.inertia.section_mass().mass_per_length
    }
    pub fn mass(&self) -> f64 {
        self.length * self.mass_per_length()
    }
    pub fn section(&self) -> &Section {
        &self.section
    }

    /// Evaluate from the last committed material state.
    pub fn trial(&self, nodes: &[Node]) -> Option<Response> {
        if nodes.len() != self.basis.degree() + 1 {
            return None;
        }
        Self::validate(nodes)?;
        self.evaluate(nodes, nodes[0].frame.rotation)
    }

    // The first interpolation frame stays fixed while differentiating.
    fn evaluate(&self, nodes: &[Node], q0: Quat) -> Option<Response> {
        let mass = self.inertia.section_mass();
        let spin = |node: &Node| node.frame.rotation.rotate(node.spin);
        let mut loads = vec![Load::default(); nodes.len()];
        let mut points = Vec::with_capacity(self.samples.len());
        for (index, g) in self.samples.iter().enumerate() {
            let (q, dr, raw) = g.geometry(nodes, q0)?;
            let strain = std::array::from_fn(|i| raw[i] - g.reference[i]);
            let (stress, plastic) = if let Some(law) = self.options.plasticity {
                let t = law.trial(&self.section, self.history[index], strain)?;
                (t.stress, Some(t.state))
            } else {
                (apply(self.section.stiffness(), strain)?, None)
            };
            points.push(Point {
                strain,
                stress,
                plastic,
            });
            let rate = pair(
                q.rotate_back(weighted(nodes, &g.derivatives, |n| n.velocity) / g.jacobian),
                q.rotate_back(weighted(nodes, &g.derivatives, spin) / g.jacobian),
            );
            let damping = apply(self.section.damping(), rate)?;
            let [x, y, z, a, b, c] = std::array::from_fn(|i| stress[i] + damping[i]);
            let force = q.rotate(Vec3::new(x, y, z));
            let moment = q.rotate(Vec3::new(a, b, c));
            let gyro = if self.options.gyroscopic && !self.options.lumped_mass {
                let w = q.rotate_back(weighted(nodes, &g.values, spin));
                Some(mass.inertia(w, Vec3::ZERO, Vec3::ZERO).ok()?.quadratic)
            } else {
                None
            };
            for (i, (load, node)) in loads.iter_mut().zip(nodes).enumerate() {
                let dn = -g.weight * g.derivatives[i];
                let n = g.weight * g.jacobian * g.values[i];
                load.force += force * dn;
                load.torque += node
                    .frame
                    .rotation
                    .rotate_back(moment * dn + dr.cross(force) * n);
                // Consistent gyroscopic torque uses section components directly.
                if let Some(r) = gyro {
                    load.force -= q.rotate(r.force) * n;
                    load.torque -= r.torque * n;
                }
            }
        }
        if self.options.gyroscopic && self.options.lumped_mass {
            let scale = self.length / nodes.len() as f64;
            for (load, node) in loads.iter_mut().zip(nodes) {
                let gyro = mass
                    .inertia(node.spin, Vec3::ZERO, Vec3::ZERO)
                    .ok()?
                    .quadratic;
                load.force -= node.frame.rotation.rotate(gyro.force) * scale;
                load.torque -= gyro.torque * scale;
            }
        }
        loads
            .iter()
            .all(|l| l.force.is_finite() && l.torque.is_finite())
            .then_some(Response { loads, points })
    }

    pub fn advance(&mut self, nodes: &[Node]) -> Option<Response> {
        let result = self.trial(nodes)?;
        if self.options.plasticity.is_some() {
            self.history = result
                .points
                .iter()
                .map(|p| p.plastic)
                .collect::<Option<_>>()?;
        }
        Some(result)
    }

    /// Numeric entries of ChElementBeamIGA::SaveInternalState after
    /// EleDoIntegration. Current and previous histories agree at commit.
    pub fn checkpoint(&self) -> Vec<f64> {
        let mut data = vec![self.history.len() as f64];
        for state in &self.history {
            data.extend(state.checkpoint());
            data.extend(state.checkpoint());
        }
        data
    }

    /// Accept only committed checkpoints with the same number of plastic points.
    pub fn restore(&mut self, data: &[f64]) -> Option<()> {
        let (&count, values) = data.split_first()?;
        let (pairs, tail) = values.as_chunks::<26>();
        if !tail.is_empty() || pairs.len() != self.history.len() || count != pairs.len() as f64 {
            return None;
        }
        self.history = pairs
            .iter()
            .map(|row| {
                if row[..13] != row[13..] {
                    return None;
                }
                PlasticState::from_checkpoint(row[..13].try_into().ok()?)
            })
            .collect::<Option<_>>()?;
        Some(())
    }
}
