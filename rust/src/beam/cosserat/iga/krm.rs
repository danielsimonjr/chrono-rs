// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Element matrices in mixed translation (world) and rotation (local) coordinates.
use super::{pair, Iga, Load, Node, Quat, Vec3};
use crate::beam::cosserat::{InertiaOptions, Matrix};

const AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];

#[derive(Clone, Copy, Debug, Default)]
pub struct Acceleration {
    /// Linear acceleration in world coordinates.
    pub linear: Vec3,
    /// Angular acceleration in node coordinates.
    pub angular: Vec3,
}

/// Coefficients for `stiffness*K + damping*R + mass*M`. By default return M.
#[derive(Clone, Copy, Debug)]
pub struct Krm {
    pub stiffness: f64,
    pub damping: f64,
    pub mass: f64,
    /// Chrono forward difference step for the force derivatives.
    pub delta: f64,
    /// Additional local inertial tangents, independent of the force gyro flag.
    pub inertia: InertiaOptions,
}

impl Default for Krm {
    fn default() -> Self {
        Self {
            stiffness: 0.,
            damping: 0.,
            mass: 1.,
            delta: 1e-10,
            inertia: InertiaOptions::default(),
        }
    }
}

fn rotate_coupling(block: &mut Matrix, q: Quat, transpose: bool) {
    #[allow(clippy::needless_range_loop)] // Column index shared by several rows.
    for j in 3..6 {
        let v = q.rotate(Vec3::new(block[0][j], block[1][j], block[2][j]));
        for (i, x) in [v.x, v.y, v.z].into_iter().enumerate() {
            block[i][j] = x;
            if transpose {
                block[j][i] = x;
            }
        }
    }
}

fn add_block(out: &mut [f64], n: usize, i: usize, j: usize, block: &Matrix, factor: f64) {
    for (a, row) in block.iter().enumerate() {
        let start = (6 * i + a) * n + 6 * j;
        for (v, x) in out[start..start + 6].iter_mut().zip(row) {
            *v += factor * x;
        }
    }
}

impl Iga {
    /// Contribution of this element to each control node's total mass.
    /// This scalar is independent of the mass matrix quadrature.
    pub fn nodal_mass(&self) -> f64 {
        self.mass() / (self.basis.degree() + 1) as f64
    }

    fn add_mass(&self, nodes: &[Node], factor: f64, out: &mut [f64]) -> Option<()> {
        let n = nodes.len();
        let local = self.inertia.section_mass().sectional_mass(AXES, 1.).ok()?;
        for (i, node) in nodes.iter().enumerate() {
            // Both coupling blocks use the row node's rotation, even off
            // the diagonal. Consistent mass need not be exactly symmetric.
            let mut block = local;
            rotate_coupling(&mut block, node.frame.rotation, true);
            if self.options.lumped_mass {
                add_block(out, 6 * n, i, i, &block, self.length / n as f64 * factor);
            } else {
                for g in &self.samples {
                    for j in 0..n {
                        let weight = factor * g.weight * g.jacobian * (g.values[i] * g.values[j]);
                        add_block(out, 6 * n, i, j, &block, weight);
                    }
                }
            }
        }
        Some(())
    }

    /// Apply uniform world gravity through the full mass matrix, including offset moments.
    pub fn gravity(&self, nodes: &[Node], gravity: Vec3) -> Option<Vec<Load>> {
        if !gravity.is_finite() {
            return None;
        }
        let matrix = self.krm(nodes, &[], Krm::default())?;
        let n = 6 * nodes.len();
        matrix
            .chunks_exact(n * 6)
            .map(|rows| {
                let row = |i: usize| {
                    rows[n * i..n * (i + 1)]
                        .as_chunks::<6>()
                        .0
                        .iter()
                        .map(|r| r[0] * gravity.x + r[1] * gravity.y + r[2] * gravity.z)
                        .sum()
                };
                let force = Vec3::new(row(0), row(1), row(2));
                let torque = Vec3::new(row(3), row(4), row(5));
                (force.is_finite() && torque.is_finite()).then_some(Load { force, torque })
            })
            .collect()
    }

    fn differences(&self, nodes: &[Node], params: Krm, out: &mut [f64]) -> Option<()> {
        let base = nodes[0].frame.rotation;
        let initial = self.evaluate(nodes, base)?.loads;
        let n = 6 * nodes.len();
        let h = params.delta;
        // An identically zero damping matrix represents no material damper.
        let has_damper = self
            .section
            .damping()
            .as_flattened()
            .iter()
            .any(|&x| x != 0.);
        for (velocity, factor) in [(false, params.stiffness), (true, params.damping)] {
            if factor == 0. || (velocity && !has_damper) {
                continue;
            }
            let mut next = nodes.to_vec();
            for col in 0..n {
                let i = col / 6;
                let d = AXES[col % 3] * h;
                let rotational = col % 6 >= 3;
                match (velocity, rotational) {
                    (false, false) => next[i].frame.position += d,
                    (false, true) => {
                        next[i].frame.rotation =
                            nodes[i].frame.rotation * Quat::from_rotation_vector(d)?
                    }
                    (true, false) => next[i].velocity += d,
                    (true, true) => next[i].spin += d,
                }
                let shifted = self.evaluate(&next, base)?;
                for (j, (a, b)) in shifted.loads.iter().zip(&initial).enumerate() {
                    for (r, x) in pair(a.force - b.force, a.torque - b.torque)
                        .into_iter()
                        .enumerate()
                    {
                        out[(6 * j + r) * n + col] += factor * (x * (-1. / h));
                    }
                }
                // Chrono reuses the velocity scratch vector across columns.
                match (velocity, rotational) {
                    (false, _) => next[i] = nodes[i],
                    (true, false) => next[i].velocity -= d,
                    (true, true) => next[i].spin -= d,
                }
            }
        }
        Some(())
    }

    /// Dense, row-major element operator. The six columns at each node
    /// use world XYZ then local XYZ increments. Supply one acceleration
    /// per node, or an empty slice for zero. Material history is read only.
    pub fn krm(
        &self,
        nodes: &[Node],
        accelerations: &[Acceleration],
        params: Krm,
    ) -> Option<Vec<f64>> {
        let Krm {
            stiffness: k,
            damping: r,
            mass: m,
            delta,
            inertia,
        } = params;
        if nodes.len() != self.basis.degree() + 1
            || (!accelerations.is_empty() && accelerations.len() != nodes.len())
            || !accelerations
                .iter()
                .all(|a| a.linear.is_finite() && a.angular.is_finite())
            || ![k, r, m, delta].into_iter().all(f64::is_finite)
            || delta <= 0.
            || !delta.recip().is_finite()
        {
            return None;
        }
        Self::validate(nodes)?;
        let n = nodes.len() * 6;
        let mut out = vec![0.; n * n];
        if k != 0. || r != 0. {
            self.differences(nodes, params, &mut out)?;
        }
        if (k != 0. && inertia.stiffness) || (r != 0. && inertia.damping) {
            // ChElementBeamIGA accumulates KRi_loc across nodes before
            // corotating each successive diagonal block, with scale L/2.
            let mut accumulated = [[0.; 6]; 6];
            for (i, node) in nodes.iter().enumerate() {
                let a = accelerations.get(i).copied().unwrap_or_default();
                let q = node.frame.rotation;
                let result = self.inertia.evaluate(
                    node.spin,
                    a.angular,
                    q.rotate_back(a.linear),
                    inertia,
                )?;
                for (v, (ri, ki)) in accumulated.as_flattened_mut().iter_mut().zip(
                    result
                        .damping
                        .as_flattened()
                        .iter()
                        .zip(result.stiffness.as_flattened()),
                ) {
                    *v += ri * (0.5 * self.length * r);
                    *v += ki * (0.5 * self.length * k);
                }
                let mut block = accumulated;
                rotate_coupling(&mut block, q, false);
                add_block(&mut out, n, i, i, &block, 1.);
            }
        }
        if m != 0. {
            self.add_mass(nodes, m, &mut out)?;
        }
        out.iter().all(|x| x.is_finite()).then_some(out)
    }
}
