//! Connect Craig–Bampton components by identifying shared boundary coordinates.
//! Each component retains its own fixed-interface modal coordinates.

use crate::{cms::Component, dense::MAX_DOF, linear::LinearError};

#[derive(Clone, Debug)]
pub struct Assembly {
    // Local reduced index -> global coordinate, including private modes.
    parts: Vec<(Component, Vec<usize>)>,
    stiffness: Vec<f64>,
    mass: Vec<f64>,
}

impl Assembly {
    /// Each mapping lists one global ID per boundary coordinate in the order
    /// passed to the component constructor. IDs start at zero without gaps.
    /// An ID may occur across multiple components and only once per component.
    ///
    /// Global vectors start with the shared boundary coordinates, followed by
    /// the retained modes of each component in insertion order. The combined
    /// dimension is limited to 256.
    pub fn new(mut parts: Vec<(Component, Vec<usize>)>) -> Result<Self, LinearError> {
        let mut used = [false; MAX_DOF];
        let mut boundary = 0;
        let mut modes = 0;
        for (part, ids) in &parts {
            let mut local = [false; MAX_DOF];
            for &id in ids {
                if id >= MAX_DOF || local[id] {
                    return Err(LinearError::InvalidInput);
                }
                local[id] = true;
                used[id] = true;
                boundary = boundary.max(id + 1);
            }
            modes += part.frequencies().len();
            if boundary + modes > MAX_DOF {
                return Err(LinearError::InvalidInput);
            }
        }
        let n = boundary + modes;
        if n == 0 || used[..boundary].contains(&false) {
            return Err(LinearError::InvalidInput);
        }

        let mut stiffness = vec![0.; n * n];
        let mut mass = vec![0.; n * n];
        let mut next = boundary;
        for (part, ids) in &mut parts {
            let (k, m) = part.matrices();
            let end = next + part.frequencies().len();
            ids.extend(next..end);
            next = end;
            let size = ids.len();
            if size * size != k.len() || k.len() != m.len() {
                return Err(LinearError::InvalidInput);
            }
            for (i, &row) in ids.iter().enumerate() {
                for (j, &column) in ids.iter().enumerate() {
                    let dst = row * n + column;
                    let src = i * size + j;
                    stiffness[dst] += k[src];
                    mass[dst] += m[src];
                    if !stiffness[dst].is_finite() || !mass[dst].is_finite() {
                        return Err(LinearError::NumericalBreakdown);
                    }
                }
            }
        }
        Ok(Self {
            parts,
            stiffness,
            mass,
        })
    }

    /// Dense row-major stiffness and mass matrices in global coordinate order.
    pub fn matrices(&self) -> (Vec<f64>, Vec<f64>) {
        (self.stiffness.clone(), self.mass.clone())
    }

    /// Recover the full physical coordinates of each component. Shared
    /// boundary coordinates appear in every incident component.
    pub fn expand(&self, global: &[f64]) -> Result<Vec<Vec<f64>>, LinearError> {
        if global.len() != self.mass.len().isqrt() || !global.iter().all(|v| v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        self.parts
            .iter()
            .map(|(part, ids)| {
                let local: Vec<_> = ids.iter().map(|&i| global[i]).collect();
                part.expand(&local)
            })
            .collect()
    }

    /// Project full physical loads. Contributions at shared coordinates add,
    /// so apply a point load on a common boundary only once.
    pub fn project_load(&self, loads: &[Vec<f64>]) -> Result<Vec<f64>, LinearError> {
        if loads.len() != self.parts.len() {
            return Err(LinearError::InvalidInput);
        }
        let mut global = vec![0.; self.mass.len().isqrt()];
        for ((part, ids), load) in self.parts.iter().zip(loads) {
            let local = part.project_load(load)?;
            for (&id, force) in ids.iter().zip(local) {
                global[id] += force;
                if !global[id].is_finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
            }
        }
        Ok(global)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn segment(modes: usize) -> Component {
        // Two springs with a unit interior mass between the boundary masses.
        Component::new(
            &[2., -2., 0., -2., 4., -2., 0., -2., 2.],
            &[1., 0., 0., 0., 1., 0., 0., 0., 1.],
            &[0, 2],
            modes,
        )
        .unwrap()
    }

    #[test]
    fn condensed_chain_shares_displacement_and_sums_loads() {
        let part = segment(0);
        let chain = Assembly::new(vec![(part.clone(), vec![0, 1]), (part, vec![2, 1])]).unwrap();
        let (k, m) = chain.matrices();
        assert_eq!(k, vec![1., -1., 0., -1., 2., -1., 0., -1., 1.]);
        assert_eq!(m, vec![1.25, 0.25, 0., 0.25, 2.5, 0.25, 0., 0.25, 1.25]);
        let fields = chain.expand(&[0., 2., 6.]).unwrap();
        assert_eq!(fields, vec![vec![0., 1., 2.], vec![6., 4., 2.]]);
        let forces = chain
            .project_load(&[vec![0., 2., 3.], vec![0., 4., 5.]])
            .unwrap();
        assert_eq!(forces, vec![1., 11., 2.]);
    }

    #[test]
    fn private_modes_preserve_energy_and_virtual_work() {
        let part = segment(1);
        let chain = Assembly::new(vec![(part.clone(), vec![0, 1]), (part, vec![1, 2])]).unwrap();
        let u = [1., 2., 3., 4., -5.];
        let fields = chain.expand(&u).unwrap();
        assert_eq!(fields[0][2], fields[1][0]);
        let mut changed = u;
        changed[4] += 2.;
        let other = chain.expand(&changed).unwrap();
        assert_eq!(other[0], fields[0]);
        assert_ne!(other[1][1], fields[1][1]);

        let loads = [vec![2., -1., 3.], vec![1., 5., -2.]];
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
        let work = dot(&fields[0], &loads[0]) + dot(&fields[1], &loads[1]);
        assert!((work - dot(&u, &chain.project_load(&loads).unwrap())).abs() < 1e-10);

        let (k, m) = chain.matrices();
        let quadratic = |mat: &[f64]| {
            mat.chunks_exact(u.len())
                .zip(u)
                .map(|(row, v)| v * dot(row, &u))
                .sum::<f64>()
        };
        let strain: f64 = fields
            .iter()
            .flat_map(|v| v.windows(2))
            .map(|w| 2. * (w[1] - w[0]).powi(2))
            .sum();
        let inertia: f64 = fields.iter().map(|v| dot(v, v)).sum();
        assert!((quadratic(&k) - strain).abs() < 1e-10);
        assert!((quadratic(&m) - inertia).abs() < 1e-10);
    }

    #[test]
    fn rejects_invalid_maps_sizes_and_vectors() {
        let p = segment(1);
        for ids in [
            vec![0],
            vec![0, 0],
            vec![0, 2],
            vec![0, usize::MAX],
            vec![0, 1, 2],
        ] {
            assert!(Assembly::new(vec![(p.clone(), ids)]).is_err());
        }
        assert!(Assembly::new(Vec::new()).is_err());
        assert!(Assembly::new(vec![(p.clone(), vec![0, 1]); 255]).is_err());
        let a = Assembly::new(vec![(p, vec![0, 1])]).unwrap();
        assert!(a.expand(&[0., 0.]).is_err());
        assert!(a.expand(&[0., 0., f64::NAN]).is_err());
        assert!(a.project_load(&[]).is_err());
        assert!(a.project_load(&[vec![1.]]).is_err());
    }
}
