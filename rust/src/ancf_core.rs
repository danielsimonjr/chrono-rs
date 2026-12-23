//! Shared core of the ANCF finite elements (`ChElementShellANCF_*`,
//! `ChElementBeamANCF_*`, `ChElementHexaANCF_*`): Gauss-Legendre quadrature
//! as in `ChQuadrature`, small dense matrix helpers, one error type and a
//! dense mesh that assembles any ANCF element the way Chrono's linearized
//! implicit Euler and `DoStaticLinear` do.
//!
//! Positions are in metres, time in seconds, forces in newtons. A node holds
//! its position (3 values) and its slope vectors (3 values each); the
//! generalised coordinates of an element are the node values in node order.
#![allow(clippy::needless_range_loop)]

use crate::quadrature::GaussLegendre;

pub mod solid;

/// Reasons an ANCF object refuses an input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A density, modulus or Poisson ratio is not finite or not admissible.
    InvalidMaterial,
    /// A layer has a non-positive thickness or a non-finite angle.
    InvalidLayer,
    /// The reference geometry is not finite or has a non-positive Jacobian.
    InvalidGeometry,
    /// A number is not finite, an index is unknown or a size is wrong.
    InvalidInput,
    /// A matrix that must be inverted is singular.
    Degenerate,
    /// The Jacobian was requested before the internal forces.
    NotEvaluated,
    /// A computation produced a value that is not finite.
    NumericalFailure,
    /// The linear system of a mesh is singular.
    SolveFailed,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidMaterial => "invalid material",
            Self::InvalidLayer => "invalid layer",
            Self::InvalidGeometry => "invalid reference geometry",
            Self::InvalidInput => "invalid input",
            Self::Degenerate => "singular matrix",
            Self::NotEvaluated => "internal forces were not evaluated yet",
            Self::NumericalFailure => "non-finite result",
            Self::SolveFailed => "singular linear system",
        })
    }
}

impl std::error::Error for Error {}

/// Integral of `f(x, y, z)` over a box with `order` Gauss points per direction, with the
/// rule of `crate::quadrature::GaussLegendre` (`ChQuadrature::Integrate3D`). `limits` are
/// `[x_min, x_max, y_min, y_max, z_min, z_max]`. The first error of `f` is returned.
pub fn integrate_box<const N: usize>(
    limits: [f64; 6],
    order: usize,
    mut f: impl FnMut(f64, f64, f64) -> Result<[f64; N], Error>,
) -> Result<[f64; N], Error> {
    let rule = GaussLegendre::new(order).ok_or(Error::InvalidInput)?;
    let mut failure = None;
    let sum = rule.integrate_3d(
        [limits[0], limits[1]],
        [limits[2], limits[3]],
        [limits[4], limits[5]],
        |x, y, z| {
            f(x, y, z).unwrap_or_else(|e| {
                failure.get_or_insert(e);
                [0.; N]
            })
        },
    );
    match (failure, sum) {
        (Some(e), _) => Err(e),
        (None, Some(v)) => Ok(v),
        (None, None) => Err(Error::NumericalFailure),
    }
}

/// Product of an `R x K` and a `K x C` matrix.
pub fn mat_mul<const R: usize, const K: usize, const C: usize>(
    a: &[[f64; K]; R],
    b: &[[f64; C]; K],
) -> [[f64; C]; R] {
    let mut out = [[0.; C]; R];
    for i in 0..R {
        for k in 0..K {
            let aik = a[i][k];
            for j in 0..C {
                out[i][j] += aik * b[k][j];
            }
        }
    }
    out
}

/// Transpose of an `R x C` matrix.
pub fn transpose<const R: usize, const C: usize>(a: &[[f64; C]; R]) -> [[f64; R]; C] {
    let mut out = [[0.; R]; C];
    for i in 0..R {
        for j in 0..C {
            out[j][i] = a[i][j];
        }
    }
    out
}

/// Product of an `R x C` matrix and a vector.
pub fn mat_vec<const R: usize, const C: usize>(a: &[[f64; C]; R], x: &[f64; C]) -> [f64; R] {
    std::array::from_fn(|i| (0..C).map(|j| a[i][j] * x[j]).sum())
}

/// Inverse of a small square matrix by Gauss-Jordan elimination with partial
/// pivoting, or `None` when it is singular or not finite.
pub fn invert<const N: usize>(a: &[[f64; N]; N]) -> Option<[[f64; N]; N]> {
    let mut m = *a;
    let mut inv = [[0.; N]; N];
    for (i, row) in inv.iter_mut().enumerate() {
        row[i] = 1.;
    }
    for col in 0..N {
        let pivot = (col..N).max_by(|&p, &q| m[p][col].abs().total_cmp(&m[q][col].abs()))?;
        let p = m[pivot][col];
        if p == 0. || !p.is_finite() {
            return None;
        }
        m.swap(col, pivot);
        inv.swap(col, pivot);
        for k in 0..N {
            m[col][k] /= p;
            inv[col][k] /= p;
        }
        for row in 0..N {
            if row != col {
                let factor = m[row][col];
                if factor != 0. {
                    for k in 0..N {
                        m[row][k] -= factor * m[col][k];
                        inv[row][k] -= factor * inv[col][k];
                    }
                }
            }
        }
    }
    inv.iter().flatten().all(|v| v.is_finite()).then_some(inv)
}

/// Solution of `A x = b` for a dense row-major `n x n` matrix with partial pivoting.
pub fn solve_dense(mut a: Vec<f64>, mut b: Vec<f64>, n: usize) -> Result<Vec<f64>, Error> {
    if a.len() != n * n || b.len() != n {
        return Err(Error::InvalidInput);
    }
    for col in 0..n {
        let mut pivot = col;
        for row in col + 1..n {
            if a[row * n + col].abs() > a[pivot * n + col].abs() {
                pivot = row;
            }
        }
        let p = a[pivot * n + col];
        if p == 0. || !p.is_finite() {
            return Err(Error::SolveFailed);
        }
        if pivot != col {
            for k in 0..n {
                a.swap(col * n + k, pivot * n + k);
            }
            b.swap(col, pivot);
        }
        for row in col + 1..n {
            let factor = a[row * n + col] / p;
            if factor != 0. {
                for k in col..n {
                    a[row * n + k] -= factor * a[col * n + k];
                }
                b[row] -= factor * b[col];
            }
        }
    }
    for row in (0..n).rev() {
        let mut s = b[row];
        for k in row + 1..n {
            s -= a[row * n + k] * b[k];
        }
        b[row] = s / a[row * n + row];
    }
    if b.iter().all(|v| v.is_finite()) {
        Ok(b)
    } else {
        Err(Error::SolveFailed)
    }
}

/// An ANCF element as the mesh needs it.
pub trait Element {
    /// Number of nodes.
    fn node_count(&self) -> usize;
    /// Coordinates per node (position and slopes).
    fn node_dofs(&self) -> usize;
    /// Internal forces `Fi` (the negative of the elastic and damping force) for the
    /// element coordinates `x` and velocities `v`; caches what `krm` needs.
    fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error>;
    /// `Kfactor K + Rfactor R + Mfactor M`, row-major, for the last evaluated state.
    fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error>;
    /// Generalised gravity force for the acceleration `g`.
    fn gravity_forces(&self, g: [f64; 3]) -> Result<Vec<f64>, Error>;
    /// Coordinates of the node in the slot `slot` of the element. Every slot has `node_dofs` coordinates unless
    /// the element overrides this method (an element with a node of another size needs a mesh from
    /// [`Mesh::new_mixed`]).
    fn slot_dofs(&self, _slot: usize) -> usize {
        self.node_dofs()
    }
}

#[derive(Clone, Debug)]
struct MeshNode {
    x: Vec<f64>,
    v: Vec<f64>,
    fixed: bool,
    force: [f64; 3],
}

/// Dense mesh of one kind of ANCF element, advanced like Chrono's `ChMesh`
/// with `DoStaticLinear` or `ChTimestepperEulerImplicitLinearized`. Fixed nodes
/// keep their state; gravity acts through the element gravity forces.
#[derive(Clone, Debug)]
pub struct Mesh<E: Element> {
    node_dofs: usize,
    nodes: Vec<MeshNode>,
    elements: Vec<(Vec<usize>, E)>,
    gravity: [f64; 3],
    time: f64,
}

impl<E: Element> Mesh<E> {
    /// An empty mesh whose nodes have `node_dofs` coordinates each and which feels `gravity`.
    pub fn new(node_dofs: usize, gravity: [f64; 3]) -> Result<Self, Error> {
        if node_dofs < 3 {
            return Err(Error::InvalidInput);
        }
        Self::with_node_dofs(node_dofs, gravity)
    }

    /// An empty mesh whose nodes may have different numbers of coordinates (at least three, the position first):
    /// each node keeps the size of the coordinates it is added with, and the elements say which size each of
    /// their slots needs ([`Element::slot_dofs`]).
    pub fn new_mixed(gravity: [f64; 3]) -> Result<Self, Error> {
        Self::with_node_dofs(0, gravity)
    }

    fn with_node_dofs(node_dofs: usize, gravity: [f64; 3]) -> Result<Self, Error> {
        if !gravity.iter().all(|g| g.is_finite()) {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            node_dofs,
            nodes: Vec::new(),
            elements: Vec::new(),
            gravity,
            time: 0.,
        })
    }

    /// Time reached by `step_chrono_implicit`.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Number of nodes.
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Number of elements.
    pub fn element_count(&self) -> usize {
        self.elements.len()
    }

    /// Coordinates and velocities of a node.
    pub fn node(&self, id: usize) -> Option<(&[f64], &[f64])> {
        self.nodes.get(id).map(|n| (n.x.as_slice(), n.v.as_slice()))
    }

    /// Add a node with coordinates `x` and velocities `v` (`node_dofs` each; any equal number of at least three in
    /// a mixed mesh).
    pub fn add_node(&mut self, x: &[f64], v: &[f64], fixed: bool) -> Result<usize, Error> {
        let finite = x.iter().chain(v).all(|a| a.is_finite());
        let size_ok = if self.node_dofs == 0 {
            x.len() >= 3
        } else {
            x.len() == self.node_dofs
        };
        if !size_ok || v.len() != x.len() || !finite {
            return Err(Error::InvalidInput);
        }
        self.nodes.push(MeshNode {
            x: x.to_vec(),
            v: v.to_vec(),
            fixed,
            force: [0.; 3],
        });
        Ok(self.nodes.len() - 1)
    }

    /// Current coordinates of the nodes `ids`, in order, for building an element.
    pub fn gather(&self, ids: &[usize]) -> Result<Vec<f64>, Error> {
        let mut out = Vec::new();
        for &id in ids {
            out.extend_from_slice(&self.nodes.get(id).ok_or(Error::InvalidInput)?.x);
        }
        Ok(out)
    }

    /// Set the velocities of a node (as many values as the node has coordinates).
    pub fn set_velocity(&mut self, id: usize, v: &[f64]) -> Result<(), Error> {
        let node = self.nodes.get_mut(id).ok_or(Error::InvalidInput)?;
        if v.len() != node.x.len() || !v.iter().all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        node.v.copy_from_slice(v);
        Ok(())
    }

    /// Add an element on the nodes `ids`.
    pub fn add_element(&mut self, ids: &[usize], element: E) -> Result<usize, Error> {
        let known = ids.iter().all(|&i| i < self.nodes.len());
        let uniform = self.node_dofs == 0 || element.node_dofs() == self.node_dofs;
        if ids.len() != element.node_count() || !uniform || !known {
            return Err(Error::InvalidInput);
        }
        let fits = ids
            .iter()
            .enumerate()
            .all(|(slot, &id)| self.nodes[id].x.len() == element.slot_dofs(slot));
        if !fits {
            return Err(Error::InvalidInput);
        }
        self.elements.push((ids.to_vec(), element));
        Ok(self.elements.len() - 1)
    }

    /// Force applied to the position of a node.
    pub fn set_force(&mut self, id: usize, force: [f64; 3]) -> Result<(), Error> {
        let node = self.nodes.get_mut(id).ok_or(Error::InvalidInput)?;
        if !force.iter().all(|f| f.is_finite()) {
            return Err(Error::InvalidInput);
        }
        node.force = force;
        Ok(())
    }

    fn offsets(&self) -> (Vec<Option<usize>>, usize) {
        let mut size = 0;
        let offsets = self
            .nodes
            .iter()
            .map(|n| {
                (!n.fixed).then(|| {
                    size += n.x.len();
                    size - n.x.len()
                })
            })
            .collect();
        (offsets, size)
    }

    fn element_state(&self, ids: &[usize]) -> (Vec<f64>, Vec<f64>) {
        let mut x = Vec::new();
        let mut v = Vec::new();
        for &id in ids {
            x.extend_from_slice(&self.nodes[id].x);
            v.extend_from_slice(&self.nodes[id].v);
        }
        (x, v)
    }

    /// Generalised forces on all free coordinates: element internal forces,
    /// gravity and applied node forces. Caches the element states.
    fn forces(&mut self, offsets: &[Option<usize>], size: usize) -> Result<Vec<f64>, Error> {
        let mut f = vec![0.; size];
        let gravity = self.gravity;
        let states: Vec<_> = self
            .elements
            .iter()
            .map(|(ids, _)| self.element_state(ids))
            .collect();
        for ((ids, element), (x, v)) in self.elements.iter_mut().zip(states) {
            let internal = element.internal_forces(&x, &v)?;
            let weight = element.gravity_forces(gravity)?;
            let mut local = 0;
            for &id in ids.iter() {
                let len = self.nodes[id].x.len();
                if let Some(o) = offsets[id] {
                    for j in 0..len {
                        f[o + j] += internal[local + j] + weight[local + j];
                    }
                }
                local += len;
            }
        }
        for (node, offset) in self.nodes.iter().zip(offsets) {
            if let Some(o) = offset {
                for j in 0..3 {
                    f[o + j] += node.force[j];
                }
            }
        }
        if f.iter().all(|a| a.is_finite()) {
            Ok(f)
        } else {
            Err(Error::NumericalFailure)
        }
    }

    fn assemble(
        &self,
        offsets: &[Option<usize>],
        size: usize,
        factors: [f64; 3],
    ) -> Result<Vec<f64>, Error> {
        let mut h = vec![0.; size * size];
        for (ids, element) in &self.elements {
            let local = element.krm(factors[0], factors[1], factors[2])?;
            let lens: Vec<usize> = ids.iter().map(|&id| self.nodes[id].x.len()).collect();
            let n: usize = lens.iter().sum();
            let mut la = 0;
            for (a, &ia) in ids.iter().enumerate() {
                let mut lb = 0;
                if let Some(oa) = offsets[ia] {
                    for (b, &ib) in ids.iter().enumerate() {
                        if let Some(ob) = offsets[ib] {
                            for i in 0..lens[a] {
                                for j in 0..lens[b] {
                                    h[(oa + i) * size + ob + j] += local[(la + i) * n + lb + j];
                                }
                            }
                        }
                        lb += lens[b];
                    }
                }
                la += lens[a];
            }
        }
        Ok(h)
    }
}

impl<E: Element + Clone> Mesh<E> {
    /// Run `step`, which evaluates the element forces and so stores the internal (plastic) state of each element
    /// before it can still fail; a failure restores the elements as they were, so a failed step leaves the whole
    /// mesh unchanged. `step` changes the nodes and the time only once it can no longer fail.
    fn keep_on_failure(
        &mut self,
        step: impl FnOnce(&mut Self) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let saved: Vec<E> = self.elements.iter().map(|(_, e)| e.clone()).collect();
        let result = step(self);
        if result.is_err() {
            for ((_, element), old) in self.elements.iter_mut().zip(saved) {
                *element = old;
            }
        }
        result
    }

    /// One linear static step `K dx = F` from the current state, as `ChSystem::DoStaticLinear`. A failure leaves
    /// the mesh, the internal state of its elements included, unchanged.
    pub fn solve_static_linear(&mut self) -> Result<(), Error> {
        let (offsets, size) = self.offsets();
        if size == 0 || self.elements.is_empty() {
            return Err(Error::InvalidInput);
        }
        self.keep_on_failure(|m| m.static_step(&offsets, size))
    }

    /// One step of `ChTimestepperEulerImplicitLinearized`:
    /// `(M + dt R + dt^2 K) v1 = M v0 + dt F`, then `x1 = x0 + dt v1`. A failure leaves the mesh, the internal
    /// state of its elements included, unchanged.
    pub fn step_chrono_implicit(&mut self, dt: f64) -> Result<(), Error> {
        if !dt.is_finite() || dt <= 0. {
            return Err(Error::InvalidInput);
        }
        let (offsets, size) = self.offsets();
        if size == 0 || self.elements.is_empty() {
            return Err(Error::InvalidInput);
        }
        self.keep_on_failure(|m| m.implicit_step(&offsets, size, dt))
    }
}

impl<E: Element> Mesh<E> {
    fn static_step(&mut self, offsets: &[Option<usize>], size: usize) -> Result<(), Error> {
        let f = self.forces(offsets, size)?;
        let k = self.assemble(offsets, size, [1., 0., 0.])?;
        let dx = solve_dense(k, f, size)?;
        for (node, offset) in self.nodes.iter_mut().zip(offsets) {
            if let Some(o) = offset {
                for (x, d) in node.x.iter_mut().zip(&dx[*o..]) {
                    *x += d;
                }
            }
        }
        Ok(())
    }

    fn implicit_step(
        &mut self,
        offsets: &[Option<usize>],
        size: usize,
        dt: f64,
    ) -> Result<(), Error> {
        let f = self.forces(offsets, size)?;
        let mass = self.assemble(offsets, size, [0., 0., 1.])?;
        let mut v0 = vec![0.; size];
        for (node, offset) in self.nodes.iter().zip(offsets) {
            if let Some(o) = offset {
                v0[*o..*o + node.v.len()].copy_from_slice(&node.v);
            }
        }
        let rhs: Vec<f64> = (0..size)
            .map(|i| (0..size).map(|j| mass[i * size + j] * v0[j]).sum::<f64>() + dt * f[i])
            .collect();
        let h = self.assemble(offsets, size, [dt * dt, dt, 1.])?;
        let v = solve_dense(h, rhs, size)?;
        for (node, offset) in self.nodes.iter_mut().zip(offsets) {
            if let Some(o) = offset {
                for j in 0..node.x.len() {
                    node.v[j] = v[*o + j];
                    node.x[j] += dt * v[*o + j];
                }
            }
        }
        self.time += dt;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An element whose force evaluation counts its calls, as a plastic element stores its state, and whose matrix
    /// is singular when `singular` is set, so that a step fails after the forces were evaluated.
    #[derive(Clone)]
    struct Counting {
        evaluations: u32,
        singular: bool,
    }

    impl Element for Counting {
        fn node_count(&self) -> usize {
            1
        }
        fn node_dofs(&self) -> usize {
            3
        }
        fn internal_forces(&mut self, _x: &[f64], _v: &[f64]) -> Result<Vec<f64>, Error> {
            self.evaluations += 1;
            Ok(vec![1.; 3])
        }
        fn krm(&self, k: f64, _r: f64, m: f64) -> Result<Vec<f64>, Error> {
            let d = if self.singular { 0. } else { k + m };
            Ok((0..9).map(|i| if i % 4 == 0 { d } else { 0. }).collect())
        }
        fn gravity_forces(&self, _g: [f64; 3]) -> Result<Vec<f64>, Error> {
            Ok(vec![0.; 3])
        }
    }

    fn counting_mesh(singular: bool) -> Mesh<Counting> {
        let mut mesh = Mesh::new(3, [0.; 3]).unwrap();
        let id = mesh.add_node(&[0.; 3], &[0.; 3], false).unwrap();
        mesh.add_element(
            &[id],
            Counting {
                evaluations: 0,
                singular,
            },
        )
        .unwrap();
        mesh
    }

    #[test]
    fn failed_steps_restore_the_element_state() {
        for implicit in [false, true] {
            let mut mesh = counting_mesh(true);
            let result = if implicit {
                mesh.step_chrono_implicit(0.1)
            } else {
                mesh.solve_static_linear()
            };
            assert_eq!(result, Err(Error::SolveFailed));
            assert_eq!(mesh.elements[0].1.evaluations, 0);
            assert_eq!(mesh.node(0).unwrap().0, &[0.; 3]);
            assert_eq!(mesh.time(), 0.);
            // A step that succeeds keeps the stored state.
            let mut mesh = counting_mesh(false);
            if implicit {
                mesh.step_chrono_implicit(0.1).unwrap();
                assert_eq!(mesh.time(), 0.1);
            } else {
                mesh.solve_static_linear().unwrap();
            }
            assert_eq!(mesh.elements[0].1.evaluations, 1);
            // Static: K dx = F with K = 1, F = 1. Implicit: (M + dt^2 K) v = dt F with M = K = 1, x = dt v.
            let expect = if implicit { 0.1 * (0.1 / 1.01) } else { 1. };
            assert!(mesh
                .node(0)
                .unwrap()
                .0
                .iter()
                .all(|x| (x - expect).abs() < 1e-15));
        }
    }

    #[test]
    fn box_integral_of_a_cubic_is_exact() {
        let v = integrate_box([0., 2., -1., 1., 0., 3.], 2, |x, y, z| {
            Ok([x * x * x + y * y + z])
        })
        .unwrap();
        // int x^3 = 4, int y^2 = 2/3, int z = 4.5 over the other extents.
        let expect = 4. * 2. * 3. + (2. / 3.) * 2. * 3. + 4.5 * 2. * 2.;
        assert!((v[0] - expect).abs() < 1e-12);
    }

    #[test]
    fn inverse_and_solve_agree() {
        let a = [[4., 1., 2.], [1., 3., 0.], [2., 0., 5.]];
        let inv = invert(&a).unwrap();
        let id = mat_mul(&a, &inv);
        for i in 0..3 {
            for j in 0..3 {
                assert!((id[i][j] - f64::from(u8::from(i == j))).abs() < 1e-14);
            }
        }
        assert!(invert(&[[1., 2.], [2., 4.]]).is_none());
        let x = solve_dense(vec![2., 1., 1., 3.], vec![3., 5.], 2).unwrap();
        assert!((x[0] - 0.8).abs() < 1e-14 && (x[1] - 1.4).abs() < 1e-14);
        assert_eq!(
            solve_dense(vec![1., 2., 2., 4.], vec![1., 1.], 2),
            Err(Error::SolveFailed)
        );
    }
}
