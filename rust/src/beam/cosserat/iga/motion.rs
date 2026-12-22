// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Implicit linearized Euler for overlapping ChBuilderBeamIGA knot windows.
use super::{
    pair, Acceleration, Arc, Basis, Frame, Iga, Inertia, Krm, Load, Node, Options, Quat, Section,
    Vec3,
};
use crate::linear::CsrMatrix;
mod projection;
pub use projection::Projection;

/// One spline with shared control nodes and a common section. The
/// translational and rotational DOFs of a fixed node are all constrained.
#[derive(Clone, Debug)]
pub struct Motion {
    spans: Vec<Iga>,
    basis: Basis,
    fixed: Vec<bool>,
    reference: Vec<Vec3>,
    nodes: Vec<Node>,
    acceleration: Vec<Acceleration>,
    reactions: Vec<Load>,
    time: f64,
}

impl Motion {
    pub const MAX_NODES: usize = 128;
    pub const MAX_DEGREE: usize = 9;

    /// Construct at rest. Each of the `n-degree` active knot intervals
    /// must have positive length. Use an open uniform basis and evenly
    /// spaced frames to reproduce the straight Chrono builder.
    pub fn new(
        reference: &[Frame],
        basis: Basis,
        section: Section,
        inertia: Inertia,
        options: Options,
        fixed: &[usize],
    ) -> Option<Self> {
        let n = reference.len();
        let p = basis.degree();
        if !(1..=Self::MAX_DEGREE).contains(&p)
            || n > Self::MAX_NODES
            || n <= p
            || basis.knots().len() != n + p + 1
            || fixed.len() > n
        {
            return None;
        }
        let mut clamped = vec![false; n];
        for &i in fixed {
            if std::mem::replace(clamped.get_mut(i)?, true) {
                return None;
            }
        }
        let section = Arc::new(section);
        let mut spans = Vec::with_capacity(n - p);
        for (i, frames) in reference.windows(p + 1).enumerate() {
            let knots = basis.knots()[i..i + 2 * (p + 1)].to_vec();
            spans.push(Iga::with_section(
                frames,
                Some(knots),
                section.clone(),
                inertia,
                options,
            )?);
        }
        Some(Self {
            spans,
            basis,
            fixed: clamped,
            reference: reference.iter().map(|f| f.position).collect(),
            nodes: reference
                .iter()
                .map(|&frame| Node {
                    frame,
                    ..Default::default()
                })
                .collect(),
            acceleration: vec![Acceleration::default(); n],
            reactions: vec![Load::default(); n],
            time: 0.,
        })
    }

    pub fn time(&self) -> f64 {
        self.time
    }
    pub fn basis(&self) -> &Basis {
        &self.basis
    }
    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }
    pub fn spans(&self) -> &[Iga] {
        &self.spans
    }
    pub fn accelerations(&self) -> &[Acceleration] {
        &self.acceleration
    }
    /// Clamp forces in world coordinates and torques in node coordinates.
    pub fn reactions(&self) -> &[Load] {
        &self.reactions
    }

    /// Solve (M + dt R + dt² K) v_new = M v_old + dt F. The applied loads
    /// use one world force and node-local torque per node (empty for none).
    /// Use 1e-10 for Chrono's default difference increment. Failed assembly,
    /// solve or update leaves the motion and material histories unchanged.
    pub fn step(&mut self, dt: f64, gravity: Vec3, loads: &[Load], delta: f64) -> Option<()> {
        let time = self.time + dt;
        let n = self.nodes.len();
        if !time.is_finite()
            || time <= self.time
            || !gravity.is_finite()
            || (!loads.is_empty() && loads.len() != n)
        {
            return None;
        }
        let params = Krm {
            mass: 1.,
            stiffness: dt * dt,
            damping: dt,
            delta,
            ..Default::default()
        };
        let mut rhs = vec![0.; 6 * n];
        for (load, row) in loads.iter().zip(rhs.as_chunks_mut::<6>().0) {
            *row = pair(load.force * dt, load.torque * dt);
        }
        let mut entries = Vec::new();
        let mut constraints = Vec::new();
        let width = self.basis.degree() + 1;
        let mut histories = Vec::new();
        for (start, span) in self.spans.iter().enumerate() {
            let nodes = &self.nodes[start..start + width];
            let a = &self.acceleration[start..start + width];
            let h = span.krm(nodes, a, params)?;
            let m = span.krm(nodes, &[], Krm::default())?;
            let response = span.trial(nodes)?;
            if span.options.plasticity.is_some() {
                // ChMesh commits the incoming force trial at state increment.
                histories.push(
                    response
                        .points
                        .iter()
                        .map(|p| p.plastic)
                        .collect::<Option<Vec<_>>>()?,
                );
            }
            let speeds = nodes
                .iter()
                .flat_map(|x| pair(x.velocity + dt * gravity, x.spin))
                .collect::<Vec<_>>();
            for (i, load) in response.loads.iter().enumerate() {
                for (r, f) in pair(load.force, load.torque).into_iter().enumerate() {
                    let row = 6 * (start + i) + r;
                    let k = (6 * i + r) * 6 * width;
                    rhs[row] += dt * f
                        + m[k..k + 6 * width]
                            .iter()
                            .zip(&speeds)
                            .map(|(m, v)| m * v)
                            .sum::<f64>();
                    for (j, &value) in h[k..k + 6 * width].iter().enumerate() {
                        let col = 6 * start + j;
                        if value == 0. || self.fixed[col / 6] {
                            continue;
                        }
                        if self.fixed[row / 6] {
                            constraints.push((row, col, value));
                        } else {
                            entries.push((row, col, value));
                        }
                    }
                }
            }
        }

        // Leave a unit pivot for each prescribed zero speed. Retain the
        // original support rows to recover the equivalent mate reaction.
        let mut residual = rhs.clone();
        for (i, v) in rhs.iter_mut().enumerate() {
            if self.fixed[i / 6] {
                entries.push((i, i, 1.));
                *v = 0.;
            }
        }
        let speed = CsrMatrix::from_triplets(n * 6, entries)
            .ok()?
            .factor_lu_with_limit(n * 6 * 192)
            .ok()?
            .solve(&rhs)
            .ok()?;
        for (row, col, value) in constraints {
            residual[row] -= value * speed[col];
        }

        let mut next = self.nodes.clone();
        let mut acceleration = self.acceleration.clone();
        let mut reactions = self.reactions.clone();
        for (i, node) in next.iter_mut().enumerate() {
            let k = 6 * i;
            let vec = |v: &[f64], j: usize| Vec3::new(v[j], v[j + 1], v[j + 2]);
            if self.fixed[i] {
                let force = -vec(&residual, k) / dt;
                let torque = -vec(&residual, k + 3) / dt;
                if !force.is_finite() || !torque.is_finite() {
                    return None;
                }
                reactions[i] = Load { force, torque };
            } else {
                let velocity = vec(&speed, k);
                let spin = vec(&speed, k + 3);
                let linear = (velocity - node.velocity) / dt;
                let angular = (spin - node.spin) / dt;
                if !linear.is_finite() || !angular.is_finite() {
                    return None;
                }
                acceleration[i] = Acceleration { linear, angular };
                node.velocity = velocity;
                node.spin = spin;
                node.frame.position += dt * velocity;
                node.frame.rotation =
                    (node.frame.rotation * Quat::from_rotation_vector(dt * spin)?).normalized();
            }
        }
        Iga::validate(&next)?;
        for (span, history) in self.spans.iter_mut().zip(histories) {
            span.history = history;
        }
        self.nodes = next;
        self.acceleration = acceleration;
        self.reactions = reactions;
        self.time = time;
        Some(())
    }
}
