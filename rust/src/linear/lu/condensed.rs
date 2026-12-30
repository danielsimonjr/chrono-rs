//! Eliminate separate ANCF webs without allowing a local row pivot to
//! fill the entire chain. A web includes its attachment multipliers.
//! Keep the two coupling blocks separate so the tangent need not be symmetric.

use super::{CsrMatrix, LinearError, SparseLu};
use std::{collections::BTreeSet, ops::Range};

type Entries = Vec<(usize, usize, f64)>;

struct Web {
    indices: Vec<usize>,
    from_body: Entries,
    to_body: Entries,
    lu: SparseLu,
}

pub(crate) struct Condensed {
    size: usize,
    globals: Vec<usize>,
    outer: SparseLu,
    webs: Vec<Web>,
}

impl Condensed {
    /// Factor all diagonal blocks A and the Schur complement D - Σ C A⁻¹ B.
    /// The factors share one entry budget, including the final rigid solve.
    pub(crate) fn build(
        a: &CsrMatrix,
        mesh: Range<usize>,
        mut remaining: usize,
    ) -> Result<Self, LinearError> {
        let size = a.offsets.len() - 1;
        if mesh.is_empty() || mesh.end > size {
            return Err(LinearError::InvalidInput);
        }
        let (group, count) = a.mesh_components(mesh);
        // Block 0 holds the rigid degrees of freedom and rigid-only rows.
        let mut blocks = vec![Vec::new(); count + 1];
        let mut owner = vec![0; size];
        let mut order = vec![0; size];
        let mut next = 1;
        for (i, &seed) in group.iter().enumerate() {
            if seed == i {
                owner[i] = next;
                next += 1;
            } else if seed < size {
                owner[i] = owner[seed];
            }
            let block = &mut blocks[owner[i]];
            order[i] = block.len();
            block.push(i);
        }
        let globals = std::mem::take(&mut blocks[0]);
        let mut outer = Vec::new();
        let mut couplings = vec![Vec::new(); count + 1];
        for (row, &i) in globals.iter().enumerate() {
            for k in a.offsets[i]..a.offsets[i + 1] {
                let j = a.columns[k];
                let entry = (row, order[j], a.values[k]);
                if owner[j] == 0 {
                    outer.push(entry);
                } else {
                    couplings[owner[j]].push(entry);
                }
            }
        }
        let mut webs = Vec::with_capacity(count);
        let mut response = vec![0.; globals.len()];
        for (id, (indices, to_body)) in blocks.into_iter().zip(couplings).enumerate().skip(1) {
            // At most 20 six-coordinate nodes and two sets of five
            // position/slope attachments with five constraints each.
            let n = indices.len();
            if n > 20 * 6 + 2 * 5 * 5 {
                return Err(LinearError::StorageLimit);
            }
            let mut local = Vec::new();
            let mut from_body = Vec::new();
            for (row, &i) in indices.iter().enumerate() {
                for k in a.offsets[i]..a.offsets[i + 1] {
                    let j = a.columns[k];
                    let entry = (row, order[j], a.values[k]);
                    match owner[j] {
                        0 => from_body.push(entry),
                        b if b == id => local.push(entry),
                        _ => return Err(LinearError::InvalidInput),
                    }
                }
            }
            let columns: BTreeSet<_> = from_body.iter().map(|&(_, j, _)| j).collect();
            let rows: BTreeSet<_> = to_body.iter().map(|&(i, _, _)| i).collect();
            if columns.len() > 12 || rows.len() > 12 {
                return Err(LinearError::StorageLimit);
            }
            let lu = CsrMatrix::from_triplets(n, local)?.factor_lu_ordered(remaining)?;
            remaining -= lu.stored_entries();
            let mut rhs = vec![0.; n];
            for col in columns {
                rhs.fill(0.);
                for &(i, j, value) in &from_body {
                    if j == col {
                        rhs[i] += value;
                    }
                }
                let x = lu.solve(&rhs)?;
                for &(i, j, value) in &to_body {
                    response[i] -= value * x[j];
                }
                for &row in &rows {
                    if response[row] != 0. {
                        outer.push((row, col, response[row]));
                        response[row] = 0.;
                    }
                }
            }
            webs.push(Web {
                indices,
                from_body,
                to_body,
                lu,
            });
        }
        let outer = CsrMatrix::from_triplets(globals.len(), outer)?.factor_lu_ordered(remaining)?;
        Ok(Self {
            size,
            globals,
            outer,
            webs,
        })
    }

    /// Reduce the load, solve for the shared bodies, then reconstruct
    /// both the web velocities and the impulses of their attachment rows.
    pub(crate) fn solve(&self, rhs: &[f64]) -> Result<Vec<f64>, LinearError> {
        if rhs.len() != self.size {
            return Err(LinearError::InvalidInput);
        }
        let mut q: Vec<_> = self.globals.iter().map(|&i| rhs[i]).collect();
        for w in &self.webs {
            let b: Vec<_> = w.indices.iter().map(|&i| rhs[i]).collect();
            let x = w.lu.solve(&b)?;
            for &(i, j, value) in &w.to_body {
                q[i] -= value * x[j];
            }
        }
        let sol = self.outer.solve(&q)?;
        let mut out = vec![0.; self.size];
        for (&i, &x) in self.globals.iter().zip(&sol) {
            out[i] = x;
        }
        for w in &self.webs {
            let mut b: Vec<_> = w.indices.iter().map(|&i| rhs[i]).collect();
            for &(i, j, value) in &w.from_body {
                b[i] -= value * sol[j];
            }
            let x = w.lu.solve(&b)?;
            for (&i, v) in w.indices.iter().zip(x) {
                out[i] = v;
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn independent_webs_share_a_body_and_a_rigid_constraint() {
        // Two rigid variables and two separate meshes. Each attachment
        // couples just one web to the first body. The last row is rigid.
        let a = CsrMatrix::from_triplets(
            8,
            [
                (0, 0, 4.),
                (1, 1, 3.),
                (2, 2, 2.),
                (2, 3, 1.),
                (3, 2, -2.),
                (3, 3, 3.),
                (4, 4, 2.),
                (5, 0, 1.),
                (0, 5, 1.),
                (5, 2, -1.),
                (2, 5, -1.),
                (6, 0, 2.),
                (0, 6, 2.),
                (6, 4, -1.),
                (4, 6, -1.),
                (7, 0, -1.),
                (0, 7, -1.),
                (7, 1, 1.),
                (1, 7, 1.),
            ],
        )
        .unwrap();
        let block = Condensed::build(&a, 2..5, 128).unwrap();
        let direct = a.factor_lu_ordered(128).unwrap();
        assert_eq!(block.webs.len(), 2);
        for i in 0..8 {
            let mut rhs = [0.; 8];
            rhs[i] = 1.;
            for (x, y) in block
                .solve(&rhs)
                .unwrap()
                .iter()
                .zip(direct.solve(&rhs).unwrap())
            {
                assert!((x - y).abs() < 1e-12);
            }
        }
        let entries = block.outer.stored_entries()
            + block
                .webs
                .iter()
                .map(|w| w.lu.stored_entries())
                .sum::<usize>();
        assert!(Condensed::build(&a, 2..5, entries).is_ok());
        assert!(matches!(
            Condensed::build(&a, 2..5, entries - 1),
            Err(LinearError::StorageLimit)
        ));
        assert_eq!(block.solve(&[0.; 7]), Err(LinearError::InvalidInput));
        assert_eq!(block.solve(&[f64::NAN; 8]), Err(LinearError::InvalidInput));
    }
}
