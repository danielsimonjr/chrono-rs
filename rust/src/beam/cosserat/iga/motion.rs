// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Implicit linearized Euler for overlapping ChBuilderBeamIGA knot windows.
use super::{
    pair, Acceleration, Arc, Basis, Frame, Iga, Inertia, Krm, Load, Node, Options, Quat, Section,
    Vec3,
};
use crate::{beam::euler::Support, linear::CsrMatrix};
mod projection;
pub use projection::Projection;

/// One spline with shared control nodes and a configurable section per span. The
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

    /// Set one span's section, inertia and integration options before stepping.
    /// Other spans keep their own sections and integration histories. The
    /// default section may be shared across any number of spans. At most
    /// 262144 fibers may be stored in distinct mesh sections in this motion.
    pub fn set_span(
        &mut self,
        index: usize,
        section: Section,
        inertia: Inertia,
        options: Options,
    ) -> Option<()> {
        if self.time != 0. {
            return None;
        }
        let knots = self.spans.get(index)?.basis().knots().to_vec();
        let mut fibers = section.fibers.as_ref().map_or(0, Vec::len);
        let mut seen = std::collections::BTreeSet::new();
        for (i, span) in self.spans.iter().enumerate() {
            if i != index && seen.insert(Arc::as_ptr(&span.section)) {
                fibers += span.section.fibers.as_ref().map_or(0, Vec::len);
            }
        }
        if fibers > 4 * Section::MAX_MESH_ITEMS {
            return None;
        }
        let frames = self.nodes[index..=index + self.basis.degree()]
            .iter()
            .map(|n| n.frame)
            .collect::<Vec<_>>();
        self.spans[index] = Iga::new(&frames, Some(knots), section, inertia, options)?;
        Some(())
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
    /// Clamp forces in world coordinates and torques in incoming node coordinates.
    pub fn reactions(&self) -> &[Load] {
        &self.reactions
    }

    /// Instantaneous clamp work rate at the end of the last step.
    pub fn support_power(&self, node: usize) -> Option<f64> {
        let n = self.nodes.get(node)?;
        let r = self.reactions[node];
        Some(r.force.dot(n.velocity) + r.torque.dot(n.spin))
    }

    /// Solve (M + dt R + dt² K) v_new = M v_old + dt F. The applied loads
    /// use one world force and node-local torque per node (empty for none).
    /// Use 1e-10 for Chrono's default difference increment. Failed assembly,
    /// solve or update leaves the motion and material histories unchanged.
    pub fn step(&mut self, dt: f64, gravity: Vec3, loads: &[Load], delta: f64) -> Option<()> {
        self.step_with_supports(dt, gravity, loads, &[], delta)
    }

    /// Advance with an end-of-step world velocity and incoming-frame spin
    /// for each commanded clamp. Clamps without a command brake to rest at
    /// their current pose. The incoming momentum includes support velocities.
    pub fn step_with_supports(
        &mut self,
        dt: f64,
        gravity: Vec3,
        loads: &[Load],
        supports: &[Support],
        delta: f64,
    ) -> Option<()> {
        let time = self.time + dt;
        let n = self.nodes.len();
        if !time.is_finite()
            || time <= self.time
            || !gravity.is_finite()
            || supports.len() > n
            || (!loads.is_empty() && loads.len() != n)
        {
            return None;
        }
        let mut prescribed = vec![[0.; 6]; n];
        let mut used = [false; Self::MAX_NODES];
        for cmd in supports {
            if !*self.fixed.get(cmd.node)?
                || std::mem::replace(&mut used[cmd.node], true)
                || !cmd.velocity.is_finite()
                || !cmd.spin.is_finite()
            {
                return None;
            }
            prescribed[cmd.node] = pair(cmd.velocity, cmd.spin);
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
                histories.push((
                    start,
                    response
                        .points
                        .iter()
                        .map(|p| p.plastic)
                        .collect::<Option<Vec<_>>>()?,
                ));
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
                        if value == 0. {
                            continue;
                        }
                        if self.fixed[col / 6] {
                            // Eliminate the prescribed velocity from every
                            // equation, including the reaction rows.
                            rhs[row] -= value * prescribed[col / 6][col % 6];
                        } else if self.fixed[row / 6] {
                            constraints.push((row, col, value));
                        } else {
                            entries.push((row, col, value));
                        }
                    }
                }
            }
        }

        // Leave a unit pivot for each prescribed speed. Retain the
        // original support rows to recover the equivalent mate reaction.
        let mut residual = rhs.clone();
        for (i, v) in rhs.iter_mut().enumerate() {
            if self.fixed[i / 6] {
                entries.push((i, i, 1.));
                *v = prescribed[i / 6][i % 6];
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
            let velocity = vec(&speed, k);
            let spin = vec(&speed, k + 3);
            if self.fixed[i] {
                let force = -vec(&residual, k) / dt;
                let torque = -vec(&residual, k + 3) / dt;
                if !force.is_finite()
                    || !torque.is_finite()
                    || !(force.dot(velocity) + torque.dot(spin)).is_finite()
                {
                    return None;
                }
                reactions[i] = Load { force, torque };
            }
            let linear = (velocity - node.velocity) / dt;
            let angular = (spin - node.spin) / dt;
            if !linear.is_finite() || !angular.is_finite() {
                return None;
            }
            acceleration[i] = Acceleration { linear, angular };
            node.velocity = velocity;
            node.spin = spin;
            node.frame.position += dt * velocity;
            if !self.fixed[i] || spin != Vec3::ZERO {
                node.frame.rotation =
                    (node.frame.rotation * Quat::from_rotation_vector(dt * spin)?).normalized();
            }
        }
        Iga::validate(&next)?;
        for (index, history) in histories {
            self.spans[index].history = history;
        }
        self.nodes = next;
        self.acceleration = acceleration;
        self.reactions = reactions;
        self.time = time;
        Some(())
    }
}
