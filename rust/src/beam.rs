//! Static, small-displacement Euler–Bernoulli frames, based on
//! `ChElementBeamEuler::ComputeStiffnessMatrix` in src/chrono/fea.
//! Straight, prismatic beams with centered sections and rigid nodal joints.
//! Neglects transverse shear, geometric stiffness and section offsets.

use crate::{
    linear::{CsrMatrix, LinearError},
    math::Vec3,
};

/// Loads and positions are in the world frame. A fixed node clamps all six DOFs.
#[derive(Clone, Copy, Debug, Default)]
pub struct Node {
    pub position: Vec3,
    pub fixed: bool,
    pub force: Vec3,
    pub torque: Vec3,
}

/// The beam runs from node a to b along its local x axis. Projecting
/// `up` onto the cross section defines the principal y axis.
#[derive(Clone, Copy, Debug)]
pub struct Beam {
    pub a: usize,
    pub b: usize,
    pub up: Vec3,
    /// Axial rigidity EA.
    pub ea: f64,
    /// Torsional rigidity GJ.
    pub gj: f64,
    /// Bending rigidity about local y.
    pub eiy: f64,
    /// Bending rigidity about local z.
    pub eiz: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Displacement {
    pub translation: Vec3,
    /// Infinitesimal rotation vector in world coordinates (radians).
    pub rotation: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    InvalidNode(usize),
    InvalidBeam(usize),
    Unrestrained,
    Solve(LinearError),
}

impl Beam {
    fn stiffness(&self, nodes: &[Node]) -> Option<[[f64; 12]; 12]> {
        let delta = nodes.get(self.b)?.position - nodes.get(self.a)?.position;
        let length = delta.norm();
        let up_norm = self.up.norm();
        if !length.is_normal()
            || !up_norm.is_normal()
            || [self.ea, self.gj, self.eiy, self.eiz]
                .iter()
                .any(|k| !k.is_finite() || *k <= 0.0)
        {
            return None;
        }
        let x = delta / length;
        let normal = x.cross(self.up / up_norm);
        if normal.norm() <= 1e-12 {
            return None;
        }
        let z = normal.normalized();
        let y = z.cross(x);
        let mut k = [[0.0; 12]; 12];

        // Rank-one terms for deformations in world DOFs [u_a, θ_a, u_b, θ_b].
        // In each bending plane the chord offset from the mean tangent
        // contributes 12EI/L³ and the change of angle contributes EI/L.
        let mut add = |weight: f64, directions: [Vec3; 4]| {
            let components = directions.map(|v| [v.x, v.y, v.z]);
            let mode = components.as_flattened();
            for i in 0..12 {
                for j in i..12 {
                    k[i][j] += weight * mode[i] * mode[j];
                    k[j][i] = k[i][j];
                }
            }
        };
        let zero = Vec3::ZERO;
        add(self.ea / length, [-x, zero, x, zero]);
        add(self.gj / length, [zero, -x, zero, x]);
        for (axis, transverse, ei) in [(z, y, self.eiz), (-y, z, self.eiy)] {
            let half = axis * (-0.5 * length);
            add(
                12.0 * ei / length.powi(3),
                [-transverse, half, transverse, half],
            );
            add(ei / length, [zero, -axis, zero, axis]);
        }
        Some(k)
    }
}

/// Assemble and solve K u = f, returning one displacement per input node.
/// Every connected component must contain at least one clamped node.
pub fn solve(nodes: &[Node], beams: &[Beam]) -> Result<Vec<Displacement>, Error> {
    let mut offsets = Vec::with_capacity(nodes.len());
    let mut rhs = Vec::new();
    let mut stack = Vec::new();
    for (i, node) in nodes.iter().enumerate() {
        if !node.position.is_finite() || !node.force.is_finite() || !node.torque.is_finite() {
            return Err(Error::InvalidNode(i));
        }
        if node.fixed {
            offsets.push(None);
            stack.push(i);
        } else {
            offsets.push(Some(rhs.len()));
            for v in [node.force, node.torque] {
                rhs.extend([v.x, v.y, v.z]);
            }
        }
    }

    let mut entries = Vec::new();
    let mut neighbors = vec![Vec::new(); nodes.len()];
    for (index, beam) in beams.iter().enumerate() {
        let k = beam.stiffness(nodes).ok_or(Error::InvalidBeam(index))?;
        neighbors[beam.a].push(beam.b);
        neighbors[beam.b].push(beam.a);
        let global =
            |i: usize| offsets[if i < 6 { beam.a } else { beam.b }].map(|base| base + i % 6);
        for (i, row) in k.iter().enumerate() {
            let Some(r) = global(i) else { continue };
            for (j, &value) in row.iter().enumerate() {
                if value != 0.0 {
                    if let Some(c) = global(j) {
                        entries.push((r, c, value));
                    }
                }
            }
        }
    }
    // A floating component has rigid modes even when its load is zero.
    let mut anchored = vec![false; nodes.len()];
    while let Some(i) = stack.pop() {
        if !anchored[i] {
            anchored[i] = true;
            stack.extend_from_slice(&neighbors[i]);
        }
    }
    if anchored.contains(&false) {
        return Err(Error::Unrestrained);
    }

    let matrix = CsrMatrix::from_triplets(rhs.len(), entries).map_err(Error::Solve)?;
    let u = matrix
        .solve(&rhs, 1e-9, (rhs.len() * 10).max(50))
        .map_err(Error::Solve)?;
    let triple = |i: usize| Vec3::new(u[i], u[i + 1], u[i + 2]);
    Ok(offsets
        .into_iter()
        .map(|base| match base {
            Some(i) => Displacement {
                translation: triple(i),
                rotation: triple(i + 3),
            },
            None => Displacement::default(),
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    const ELEMENT: Beam = Beam {
        a: 0,
        b: 1,
        up: Vec3::Y,
        ea: 1e5,
        gj: 2e4,
        eiy: 3e4,
        eiz: 4e4,
    };

    #[test]
    fn chrono_cantilever_load_series() {
        // utest_FEA_beams_static.cpp, EULER_test. Compare with the bending
        // term alone since Euler–Bernoulli elements neglect shear deformation.
        let (length, e, wy, wz) = (0.4, 20.02e10, 0.012_f64, 0.025_f64);
        let eiz = e * wz * wy.powi(3) / 12.0;
        for i in 1..=5 {
            let count = i + 2;
            let load = -2.0 * i as f64;
            let mut nodes: Vec<_> = (0..=count)
                .map(|j| Node {
                    position: Vec3::X * (length * j as f64 / count as f64),
                    fixed: j == 0,
                    ..Node::default()
                })
                .collect();
            nodes[count].force = Vec3::Y * load;
            let beams: Vec<_> = (0..count)
                .map(|a| Beam {
                    a,
                    b: a + 1,
                    ea: e * wy * wz,
                    eiy: e * wy * wz.powi(3) / 12.0,
                    eiz,
                    ..ELEMENT
                })
                .collect();
            let tip = solve(&nodes, &beams).unwrap()[count];
            let expected = load * length.powi(3) / (3.0 * eiz);
            assert!((tip.translation.y / expected - 1.0).abs() < 1e-8);
            assert!((tip.rotation.z - load * length.powi(2) / (2.0 * eiz)).abs() < 1e-12);
        }
    }

    #[test]
    fn tilted_beam_combines_axial_force_torsion_and_bending() {
        let axis = Vec3::new(1.0, 2.0, 3.0).normalized();
        let z = axis.cross(Vec3::Y).normalized();
        let y = z.cross(axis);
        let nodes = [
            Node {
                fixed: true,
                ..Node::default()
            },
            Node {
                position: axis * 2.0,
                force: axis * 3.0 + z * 6.0,
                torque: axis * 4.0,
                ..Node::default()
            },
        ];
        let tip = solve(&nodes, &[ELEMENT]).unwrap()[1];
        let translation = axis * (6.0 / ELEMENT.ea) + z * (16.0 / ELEMENT.eiy);
        let rotation = axis * (8.0 / ELEMENT.gj) - y * (12.0 / ELEMENT.eiy);
        assert!((tip.translation - translation).norm() < 1e-12);
        assert!((tip.rotation - rotation).norm() < 1e-12);
    }

    #[test]
    fn rejects_parallel_up_and_free_floating_nodes() {
        let mut nodes = [
            Node::default(),
            Node {
                position: Vec3::Y,
                ..Node::default()
            },
        ];
        assert_eq!(
            solve(&nodes, &[ELEMENT]).unwrap_err(),
            Error::InvalidBeam(0)
        );
        nodes[1].position = Vec3::X;
        assert_eq!(solve(&nodes, &[ELEMENT]).unwrap_err(), Error::Unrestrained);
    }
}
