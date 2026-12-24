// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChElementBase` as the trait [FeaElement] and the algorithms of `ChElementGeneric` as functions over it: the
//! scatter of internal forces, inertial forces, lumped masses and gravity forces into the vectors of the solver at
//! the velocity offsets of the free nodes, and the load of the K, R, M block. The trait methods default to these
//! functions where `ChElementGeneric` overrides `ChElementBase`; an element whose C++ class overrides one again
//! (for instance the lumped mass of ChElementShellBST) overrides the method, and the function stays callable as
//! the qualified `ChElementGeneric::` call is in C++.
//!
//! Elements refer to their nodes by index into the node slice of each call. A call returns `None`, with the
//! element and the vectors unchanged, when a node index or an offset is out of range or an input is not finite.

use super::node::FeaNode;
use crate::math::{Quat, Vec3};

/// The state `ChElementGeneric` adds to an element: whether the internal forces are current, and the K, R, M block
/// (`Kmatr`, row major).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GenericState {
    /// `m_forces_up_to_date`.
    pub forces_up_to_date: bool,
    /// The matrix of `Kmatr`, row major, as the last [load_krm_matrices] left it.
    pub krm: Vec<f64>,
}

/// `ChElementBase`: the interface of a finite element to its mesh and to the solver.
pub trait FeaElement {
    /// `GetNumNodes`.
    fn num_nodes(&self) -> usize;
    /// `GetNumCoordsPosLevel`.
    fn num_coords_pos_level(&self) -> usize;
    /// `GetNumCoordsPosLevelActive`: by default all coordinates.
    fn num_coords_pos_level_active(&self) -> usize {
        self.num_coords_pos_level()
    }
    /// `GetNodeNumCoordsPosLevel`.
    fn node_num_coords_pos_level(&self, n: usize) -> usize;
    /// `GetNodeNumCoordsPosLevelActive`: by default all coordinates of the node.
    fn node_num_coords_pos_level_active(&self, n: usize) -> usize {
        self.node_num_coords_pos_level(n)
    }
    /// `GetNode`: the index of node `n` in the node slice.
    fn node(&self, n: usize) -> Option<usize>;
    /// `GetStateBlock`.
    fn state_block(&self, nodes: &[FeaNode]) -> Option<Vec<f64>>;
    /// `ComputeKRMmatricesGlobal`, row major.
    fn compute_krm_matrices_global(
        &mut self,
        nodes: &[FeaNode],
        kfactor: f64,
        rfactor: f64,
        mfactor: f64,
    ) -> Option<Vec<f64>>;
    /// `ComputeInternalForces`.
    fn compute_internal_forces(&mut self, nodes: &[FeaNode]) -> Option<Vec<f64>>;
    /// `ComputeGravityForces` for the acceleration `g` (m/s²).
    fn compute_gravity_forces(&self, nodes: &[FeaNode], g: Vec3) -> Option<Vec<f64>>;
    /// `ComputeMmatrixGlobal`; `ChElementGeneric` makes it `ComputeKRMmatricesGlobal(M, 0, 0, 1)`.
    fn compute_mmatrix_global(&mut self, nodes: &[FeaNode]) -> Option<Vec<f64>> {
        self.compute_krm_matrices_global(nodes, 0., 0., 1.)
    }
    /// `ComputeNodalMass`: nothing by default.
    fn compute_nodal_mass(&mut self) {}
    /// The [GenericState] of the element.
    fn generic_state(&mut self) -> &mut GenericState;
    /// `Update`; `ChElementGeneric` marks the internal forces as not current.
    fn update(&mut self) {
        self.generic_state().forces_up_to_date = false;
    }
    /// `SupportsCheckpoint`: true for `ChElementGeneric`.
    fn supports_checkpoint(&self) -> bool {
        true
    }
    /// `SaveInternalState`: no values beyond the state vectors by default.
    fn save_internal_state(&self) -> Vec<f64> {
        Vec::new()
    }
    /// `LoadInternalState`: accepts the values of [Self::save_internal_state].
    fn load_internal_state(&mut self, values: &[f64]) -> Option<()> {
        values.is_empty().then_some(())
    }
    /// `EleDoIntegration`: nothing by default.
    fn ele_do_integration(&mut self) {}
    /// `ElementUpdateEndStep`: nothing by default.
    fn element_update_end_step(&mut self, _time: f64) {}
    /// `EleIntLoadResidual_F`: [ele_int_load_residual_f].
    fn ele_int_load_residual_f(&mut self, nodes: &[FeaNode], r: &mut [f64], c: f64) -> Option<()> {
        ele_int_load_residual_f(self, nodes, r, c)
    }
    /// `EleIntLoadResidual_Mv`: [ele_int_load_residual_mv].
    fn ele_int_load_residual_mv(
        &mut self,
        nodes: &[FeaNode],
        r: &mut [f64],
        w: &[f64],
        c: f64,
    ) -> Option<()> {
        ele_int_load_residual_mv(self, nodes, r, w, c)
    }
    /// `EleIntLoadLumpedMass_Md`: [ele_int_load_lumped_mass_md].
    fn ele_int_load_lumped_mass_md(
        &mut self,
        nodes: &[FeaNode],
        md: &mut [f64],
        error: &mut f64,
        c: f64,
    ) -> Option<()> {
        ele_int_load_lumped_mass_md(self, nodes, md, error, c)
    }
    /// `EleIntLoadResidual_F_gravity`: [ele_int_load_residual_f_gravity].
    fn ele_int_load_residual_f_gravity(
        &mut self,
        nodes: &[FeaNode],
        r: &mut [f64],
        g: Vec3,
        c: f64,
    ) -> Option<()> {
        ele_int_load_residual_f_gravity(self, nodes, r, g, c)
    }
    /// `InjectKRMMatrices`: the node indices whose proxies the K, R, M block couples.
    fn inject_krm_matrices(&self) -> Vec<usize> {
        (0..self.num_nodes()).filter_map(|n| self.node(n)).collect()
    }
    /// `LoadKRMMatrices`: [load_krm_matrices].
    fn load_krm_matrices(
        &mut self,
        nodes: &[FeaNode],
        kfactor: f64,
        rfactor: f64,
        mfactor: f64,
    ) -> Option<()> {
        load_krm_matrices(self, nodes, kfactor, rfactor, mfactor)
    }
    /// `VariablesFbLoadInternalForces`: refused, as the deprecated C++ method throws.
    fn variables_fb_load_internal_forces(&mut self, _factor: f64) -> Option<()> {
        None
    }
    /// `VariablesFbIncrementMq`: refused, as the deprecated C++ method throws.
    fn variables_fb_increment_mq(&mut self) -> Option<()> {
        None
    }
}

/// The free nodes of an element: their velocity offset, the active coordinates and the stride in the element
/// vectors. `None` when a node index is out of range.
fn scatter_plan<E: FeaElement + ?Sized>(
    el: &E,
    nodes: &[FeaNode],
) -> Option<Vec<(Option<usize>, usize, usize)>> {
    let mut stride = 0;
    let mut plan = Vec::new();
    for n in 0..el.num_nodes() {
        let node = nodes.get(el.node(n)?)?;
        let dofs = el.node_num_coords_pos_level_active(n);
        plan.push((
            (!node.is_fixed()).then_some(node.offsets().1 as usize),
            dofs,
            stride,
        ));
        stride += el.node_num_coords_pos_level(n);
    }
    Some(plan)
}

fn fits(plan: &[(Option<usize>, usize, usize)], len: usize) -> Option<()> {
    plan.iter()
        .all(|&(o, d, _)| o.is_none_or(|o| o.checked_add(d).is_some_and(|end| end <= len)))
        .then_some(())
}

fn scatter(plan: &[(Option<usize>, usize, usize)], r: &mut [f64], f: &[f64]) {
    for &(o, d, s) in plan {
        if let Some(o) = o {
            for j in 0..d {
                r[o + j] += f[s + j];
            }
        }
    }
}

/// `ChElementGeneric::EleIntLoadResidual_F`: `R += c Fi` at the offsets of the free nodes; the forces become
/// current.
pub fn ele_int_load_residual_f<E: FeaElement + ?Sized>(
    el: &mut E,
    nodes: &[FeaNode],
    r: &mut [f64],
    c: f64,
) -> Option<()> {
    c.is_finite().then_some(())?;
    let plan = scatter_plan(el, nodes)?;
    fits(&plan, r.len())?;
    let fi: Vec<f64> = el
        .compute_internal_forces(nodes)?
        .iter()
        .map(|f| f * c)
        .collect();
    el.generic_state().forces_up_to_date = true;
    scatter(&plan, r, &fi);
    Some(())
}

/// `ChElementGeneric::EleIntLoadResidual_Mv`: `R += c M w` with `w` read at the offsets of the free nodes.
pub fn ele_int_load_residual_mv<E: FeaElement + ?Sized>(
    el: &mut E,
    nodes: &[FeaNode],
    r: &mut [f64],
    w: &[f64],
    c: f64,
) -> Option<()> {
    (c.is_finite() && w.iter().all(|v| v.is_finite())).then_some(())?;
    let plan = scatter_plan(el, nodes)?;
    fits(&plan, r.len())?;
    fits(&plan, w.len())?;
    let n = el.num_coords_pos_level();
    let mi = el.compute_mmatrix_global(nodes)?;
    let mut q = vec![0.; n];
    for &(o, d, s) in &plan {
        if let Some(o) = o {
            q[s..s + d].copy_from_slice(&w[o..o + d]);
        }
    }
    // Eigen evaluates c * Mi * mqi as (c Mi) times mqi.
    let fi: Vec<f64> = (0..n)
        .map(|i| {
            (0..n)
                .map(|j| c * mi[i * n + j] * q[j])
                .fold(0., |a, b| a + b)
        })
        .collect();
    scatter(&plan, r, &fi);
    Some(())
}

/// `ChElementGeneric::EleIntLoadLumpedMass_Md`: the diagonal of `c M` at the offsets of the free nodes; `error`
/// becomes the sum of the off-diagonal entries of `M`.
pub fn ele_int_load_lumped_mass_md<E: FeaElement + ?Sized>(
    el: &mut E,
    nodes: &[FeaNode],
    md: &mut [f64],
    error: &mut f64,
    c: f64,
) -> Option<()> {
    c.is_finite().then_some(())?;
    let plan = scatter_plan(el, nodes)?;
    fits(&plan, md.len())?;
    let n = el.num_coords_pos_level();
    let mi = el.compute_mmatrix_global(nodes)?;
    let diagonal: Vec<f64> = (0..n).map(|i| mi[i * n + i]).collect();
    let total = mi.iter().fold(0., |a, b| a + b);
    *error = total - diagonal.iter().fold(0., |a, b| a + b);
    let d: Vec<f64> = diagonal.iter().map(|m| c * m).collect();
    scatter(&plan, md, &d);
    Some(())
}

/// `ChElementGeneric::EleIntLoadResidual_F_gravity`: `R += c Fg` at the offsets of the free nodes.
pub fn ele_int_load_residual_f_gravity<E: FeaElement + ?Sized>(
    el: &mut E,
    nodes: &[FeaNode],
    r: &mut [f64],
    g: Vec3,
    c: f64,
) -> Option<()> {
    (c.is_finite() && g.is_finite()).then_some(())?;
    let plan = scatter_plan(el, nodes)?;
    fits(&plan, r.len())?;
    let fg: Vec<f64> = el
        .compute_gravity_forces(nodes, g)?
        .iter()
        .map(|f| f * c)
        .collect();
    scatter(&plan, r, &fg);
    Some(())
}

/// `ChElementGeneric::LoadKRMMatrices`: `Mfactor M` when both other factors are zero; otherwise the internal
/// forces are brought up to date first and the block becomes `ComputeKRMmatricesGlobal`.
pub fn load_krm_matrices<E: FeaElement + ?Sized>(
    el: &mut E,
    nodes: &[FeaNode],
    kfactor: f64,
    rfactor: f64,
    mfactor: f64,
) -> Option<()> {
    [kfactor, rfactor, mfactor]
        .iter()
        .all(|v| v.is_finite())
        .then_some(())?;
    let h = if kfactor == 0. && rfactor == 0. {
        el.compute_mmatrix_global(nodes)?
            .iter()
            .map(|m| m * mfactor)
            .collect()
    } else {
        if !el.generic_state().forces_up_to_date {
            el.compute_internal_forces(nodes)?;
            el.generic_state().forces_up_to_date = true;
        }
        el.compute_krm_matrices_global(nodes, kfactor, rfactor, mfactor)?
    };
    el.generic_state().krm = h;
    Some(())
}

/// The `ChElementGeneric::ComputeGravityForces` of a triangle prism loadable: the `ChLoaderGravity` of one point
/// integrated as `ChLoaderUVWdistributed` does, `Q = N(1/3, 1/3)' (rho g) detJ · 1 · 2 / 2`, with `nf` the
/// volume `ComputeNF` of the element (returning `detJ`). Zero for a zero acceleration or density.
pub fn gravity_forces_triangle_prism(
    size: usize,
    density: f64,
    g: Vec3,
    nf: impl Fn(f64, f64, f64, &mut [f64], &[f64]) -> Option<f64>,
) -> Option<Vec<f64>> {
    let mut q = vec![0.; size];
    if g == Vec3::ZERO || density == 0. {
        return Some(q);
    }
    let f = [g.x * density, g.y * density, g.z * density];
    let mut m = vec![0.; size];
    // One triangle point (1/3, 1/3) of weight 1 and one Gauss point of weight 2 through the thickness; the
    // compiled loader passes the V root as W, which no triangle prism element reads.
    let third = 1.0 / 3.0;
    let det = nf(third, third, third, &mut m, &f)?;
    let s = det * 1. * 2. * (1. / 2.);
    for (qi, mi) in q.iter_mut().zip(&m) {
        *qi += mi * s;
    }
    q.iter().all(|v| v.is_finite()).then_some(q)
}

/// `ChElementShell`: the section queries of a shell element at the surface parameters `(u, v)`.
pub trait ShellElement: FeaElement {
    /// `EvaluateSectionDisplacement`: displacement (m) and rotation of the section.
    fn evaluate_section_displacement(
        &self,
        nodes: &[FeaNode],
        u: f64,
        v: f64,
    ) -> Option<(Vec3, Vec3)>;
    /// `EvaluateSectionFrame`: point (m) and rotation of the section.
    fn evaluate_section_frame(&self, nodes: &[FeaNode], u: f64, v: f64) -> Option<(Vec3, Quat)>;
    /// `EvaluateSectionPoint` (m).
    fn evaluate_section_point(&self, nodes: &[FeaNode], u: f64, v: f64) -> Option<Vec3>;
    /// `EvaluateSectionVelNorm` (m/s); `result` is what the C++ call adds the velocity to.
    fn evaluate_section_vel_norm(
        &self,
        nodes: &[FeaNode],
        u: f64,
        v: f64,
        result: Vec3,
    ) -> Option<Vec3>;
    /// `IsTriangleShell`: false by default.
    fn is_triangle_shell(&self) -> bool {
        false
    }
}
