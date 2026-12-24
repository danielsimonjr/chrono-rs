// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChElementShellBST`: the rotation-free Basic Shell Triangle of Oñate and Zárate on [FeaNode] xyz nodes, a
//! main triangle with up to three neighbouring vertices, the far corners of the triangles across its edges, and
//! layers of [KirchhoffMaterial]. Membrane strains come from the constant gradient of the main triangle; the
//! curvatures from the changes of the dihedral angles at its three edges. The stiffness matrix is the forward
//! difference of the internal forces with the step [STIFFNESS_DELTA], as in C++; the material damping is not
//! applied (the C++ code leaves it commented out), so the damping matrix is zero.
//!
//! The arithmetic follows ChElementShellBST.cpp operation by operation, because the forward difference turns each
//! ulp of a force into 1e10 ulps of a stiffness entry. The explicit [crate::shell] meshes keep their own
//! formulation of the same element, which their contact fixtures pin.
//!
//! The element refers to its nodes by their index in the node slice of each call, as the C++ element keeps
//! shared pointers. A call returns `None`, with the element and the vectors unchanged, when a node index is out
//! of range, a node is not an xyz node, a vector is too short or an input is not finite.

use super::generic::{gravity_forces_triangle_prism, FeaElement, GenericState, ShellElement};
use super::node::{FeaNode, NodeKind};
use crate::math::{Quat, Vec3};
use crate::shell_material::KirchhoffMaterial;
use std::rc::Rc;

/// `ShapeVector`: the values of the three shape functions of the main triangle.
pub type ShapeVector = [f64; 3];
/// The step of the forward difference of `ComputeKRMmatricesGlobal`.
pub const STIFFNESS_DELTA: f64 = 1e-10;
/// `CH_1_3`.
const ONE_THIRD: f64 = 1.0 / 3.0;

/// `ChElementShellBST::Layer`: thickness (m), fiber angle (rad) and material of one layer.
#[derive(Clone)]
pub struct BstLayer {
    thickness: f64,
    theta: f64,
    material: Rc<KirchhoffMaterial>,
}

impl BstLayer {
    /// `GetThickness` (m).
    pub fn thickness(&self) -> f64 {
        self.thickness
    }
    /// `GetFiberAngle` (rad).
    pub fn fiber_angle(&self) -> f64 {
        self.theta
    }
    /// `GetMaterial`.
    pub fn material(&self) -> &Rc<KirchhoffMaterial> {
        &self.material
    }
}

fn length(v: Vec3) -> f64 {
    v.dot(v).sqrt()
}

/// `ChVector3::GetNormalized`: +X for a vector shorter than the smallest normal number, else a scale by the
/// reciprocal of the length.
fn unit(v: Vec3) -> Vec3 {
    let l = length(v);
    if l < f64::MIN_POSITIVE {
        Vec3::X
    } else {
        v * (1. / l)
    }
}

fn finite3(v: Vec3) -> Option<Vec3> {
    v.is_finite().then_some(v)
}

/// One `ChElementShellBST`. See the module documentation.
#[derive(Clone)]
pub struct ShellBst {
    nodes: [Option<usize>; 6],
    used: Vec<usize>,
    layers: Vec<BstLayer>,
    layers_z: Vec<f64>,
    tot_thickness: f64,
    jux: [[f64; 2]; 2],
    area: f64,
    l0: Vec3,
    cm: [Vec3; 3],
    ci: [Vec3; 3],
    ri: Vec3,
    phi0: Vec3,
    phi: Vec3,
    k0: Vec3,
    e0: Vec3,
    k: Vec3,
    e: Vec3,
    n: Vec3,
    m: Vec3,
    compiled_quirks: bool,
    generic: GenericState,
}

impl Default for ShellBst {
    fn default() -> Self {
        Self::new()
    }
}

impl ShellBst {
    /// `ChElementShellBST()`: no nodes, no layers, zero thickness.
    pub fn new() -> Self {
        let z = Vec3::ZERO;
        Self {
            nodes: [None; 6],
            used: Vec::new(),
            layers: Vec::new(),
            layers_z: Vec::new(),
            tot_thickness: 0.,
            jux: [[0.; 2]; 2],
            area: 0.,
            l0: z,
            cm: [z; 3],
            ci: [z; 3],
            ri: z,
            phi0: z,
            phi: z,
            k0: z,
            e0: z,
            k: z,
            e: z,
            n: z,
            m: z,
            compiled_quirks: false,
            generic: GenericState::default(),
        }
    }
    /// Reproduce the compiled `EvaluateSectionVelNorm`, which adds the velocity to the vector it is given.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }
    /// Whether [Self::set_compiled_quirks] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `SetNodes`: the main triangle `main` (counterclockwise) and the far vertices across the edges 1-2, 2-0 and
    /// 0-1, each optional. Refused for repeated nodes.
    pub fn set_nodes(&mut self, main: [usize; 3], neighbours: [Option<usize>; 3]) -> Option<()> {
        let all: Vec<usize> = main
            .iter()
            .copied()
            .chain(neighbours.iter().flatten().copied())
            .collect();
        (all.iter().enumerate().all(|(i, a)| !all[..i].contains(a))).then_some(())?;
        self.nodes = [
            Some(main[0]),
            Some(main[1]),
            Some(main[2]),
            neighbours[0],
            neighbours[1],
            neighbours[2],
        ];
        self.used = (0..6).filter(|&i| self.nodes[i].is_some()).collect();
        Some(())
    }
    /// `GetNumNodes`: the main nodes and the neighbours present.
    pub fn num_nodes(&self) -> usize {
        self.used.len()
    }
    /// `GetNumCoordsPosLevel`.
    pub fn num_coords_pos_level(&self) -> usize {
        3 * self.used.len()
    }
    /// `GetNodeNumCoordsPosLevel`: 3.
    pub fn node_num_coords_pos_level(&self, _index: usize) -> usize {
        3
    }
    /// `GetNode`: the node index of used node `index` (main nodes, then the neighbours present).
    pub fn node(&self, index: usize) -> Option<usize> {
        self.nodes[*self.used.get(index)?]
    }
    /// `GetNodeMainTriangle`.
    pub fn node_main_triangle(&self, index: usize) -> Option<usize> {
        (index < 3).then_some(())?;
        self.nodes[index]
    }
    /// `GetNodeNeighbour`: `None` for a missing neighbour.
    pub fn node_neighbour(&self, index: usize) -> Option<usize> {
        (index < 3).then_some(())?;
        self.nodes[3 + index]
    }

    /// `AddLayer`: thickness (m), fiber angle (rad) and material; the layers are then centred
    /// ([Self::set_layer_z_reference_centered]). Refused for a thickness that is not positive and finite.
    pub fn add_layer(
        &mut self,
        thickness: f64,
        theta: f64,
        material: Rc<KirchhoffMaterial>,
    ) -> Option<()> {
        (thickness.is_finite() && thickness > 0. && theta.is_finite()).then_some(())?;
        self.layers.push(BstLayer {
            thickness,
            theta,
            material,
        });
        self.set_layer_z_reference_centered();
        Some(())
    }
    /// `SetLayerZreferenceCentered`: the layers stacked from `-thickness / 2`.
    pub fn set_layer_z_reference_centered(&mut self) {
        self.tot_thickness = self
            .layers
            .iter()
            .map(|l| l.thickness)
            .fold(0., |a, b| a + b);
        self.stack(-0.5 * self.tot_thickness);
    }
    /// `SetLayerZreference`: the layers stacked from `z_from_bottom` (m). Refused when not finite.
    pub fn set_layer_z_reference(&mut self, z_from_bottom: f64) -> Option<()> {
        z_from_bottom.is_finite().then_some(())?;
        self.tot_thickness = self
            .layers
            .iter()
            .map(|l| l.thickness)
            .fold(0., |a, b| a + b);
        self.stack(z_from_bottom);
        Some(())
    }
    fn stack(&mut self, bottom: f64) {
        self.layers_z = vec![bottom];
        for l in &self.layers {
            let z = self.layers_z[self.layers_z.len() - 1] + l.thickness;
            self.layers_z.push(z);
        }
    }
    /// `GetNumLayers`.
    pub fn num_layers(&self) -> usize {
        self.layers.len()
    }
    /// `GetLayer`.
    pub fn layer(&self, i: usize) -> Option<&BstLayer> {
        self.layers.get(i)
    }
    /// `m_layers`.
    pub fn layers(&self) -> &[BstLayer] {
        &self.layers
    }
    /// `m_layers_z`: the layer boundaries (m).
    pub fn layers_z(&self) -> &[f64] {
        &self.layers_z
    }
    /// `GetThickness` (`tot_thickness`, m).
    pub fn thickness(&self) -> f64 {
        self.tot_thickness
    }
    /// `area`: the reference area (m²).
    pub fn area(&self) -> f64 {
        self.area
    }
    /// `l0`: the reference lengths of the edges opposite each main vertex (m).
    pub fn l0(&self) -> Vec3 {
        self.l0
    }
    /// `cM`: the projections of the main edges on edge `i`.
    pub fn cm(&self) -> [Vec3; 3] {
        self.cm
    }
    /// `cI`: the projections of the edges of neighbour `i` on edge `i`.
    pub fn ci(&self) -> [Vec3; 3] {
        self.ci
    }
    /// `rI`: the height ratio of each edge, 0.5 without a neighbour.
    pub fn ri(&self) -> Vec3 {
        self.ri
    }
    /// `phi0`: the reference dihedral angles (rad).
    pub fn phi0(&self) -> Vec3 {
        self.phi0
    }
    /// `phi`: the dihedral angles of the last force evaluation (rad).
    pub fn phi(&self) -> Vec3 {
        self.phi
    }
    /// `k0`: zero, as in C++.
    pub fn k0(&self) -> Vec3 {
        self.k0
    }
    /// `e0`: zero, as in C++.
    pub fn e0(&self) -> Vec3 {
        self.e0
    }
    /// `k`: the curvatures of the last force evaluation (1/m).
    pub fn k(&self) -> Vec3 {
        self.k
    }
    /// `e`: the membrane strains of the last force evaluation.
    pub fn e(&self) -> Vec3 {
        self.e
    }
    /// `n`: the membrane forces of the last force evaluation (N/m).
    pub fn n(&self) -> Vec3 {
        self.n
    }
    /// `m`: the bending moments of the last force evaluation (N m/m).
    pub fn m(&self) -> Vec3 {
        self.m
    }
    /// `Jux`: the inverse of the Jacobian of the in-plane coordinates over the parameters.
    pub fn jux(&self) -> [[f64; 2]; 2] {
        self.jux
    }

    /// `ShapeFunctions`: `(u, v, 1 - u - v)`.
    pub fn shape_functions(u: f64, v: f64) -> ShapeVector {
        [u, v, 1. - u - v]
    }
    /// `ShapeFunctionsDerivativeU`.
    pub fn shape_functions_derivative_u(_u: f64, _v: f64) -> ShapeVector {
        [1., 0., -1.]
    }
    /// `ShapeFunctionsDerivativeV`.
    pub fn shape_functions_derivative_v(_u: f64, _v: f64) -> ShapeVector {
        [0., 1., -1.]
    }
    /// `ShapeFunctionsDerivativeX` with the Jacobian `jac_ux` ([Self::jux]).
    pub fn shape_functions_derivative_x(jac_ux: &[[f64; 2]; 2], _u: f64, _v: f64) -> ShapeVector {
        [jac_ux[0][0], jac_ux[1][0], -jac_ux[0][0] - jac_ux[1][0]]
    }
    /// `ShapeFunctionsDerivativeY`.
    pub fn shape_functions_derivative_y(jac_ux: &[[f64; 2]; 2], _u: f64, _v: f64) -> ShapeVector {
        [jac_ux[0][1], jac_ux[1][1], -jac_ux[0][1] - jac_ux[1][1]]
    }

    fn get<'a>(&self, nodes: &'a [FeaNode], i: usize) -> Option<&'a FeaNode> {
        let n = nodes.get(self.nodes[i]?)?;
        (n.kind() == NodeKind::Xyz).then_some(n)
    }
    fn check_nodes(&self, nodes: &[FeaNode]) -> Option<()> {
        (!self.used.is_empty()).then_some(())?;
        self.used
            .iter()
            .try_for_each(|&i| self.get(nodes, i).map(|_| ()))
    }
    fn pos(&self, nodes: &[FeaNode], i: usize) -> Option<Vec3> {
        self.get(nodes, i)?.value(0)
    }

    /// `SetAsNeutral`: the current positions become the reference positions of the nodes.
    pub fn set_as_neutral(&self, nodes: &mut [FeaNode]) -> Option<()> {
        self.check_nodes(nodes)?;
        for &i in &self.used {
            let n = &mut nodes[self.nodes[i]?];
            let p = n.value(0)?;
            n.set_x0(p)?;
        }
        Some(())
    }

    /// `SetupInitial`: [Self::set_as_neutral], then the reference geometry. Refused, with the element and the
    /// nodes unchanged, for a degenerate main triangle (C++ prints a warning and keeps an unset Jacobian).
    pub fn setup_initial(&mut self, nodes: &mut [FeaNode]) -> Option<()> {
        self.check_nodes(nodes)?;
        let x: Vec<Option<Vec3>> = (0..6).map(|i| self.pos(nodes, i)).collect();
        let x0 = |i: usize| x[i];
        let mut t = self.clone();
        let (a, b, c) = (x0(0)?, x0(1)?, x0(2)?);
        t.area = 0.5 * length((b - a).cross(c - a));
        let li = [c - b, a - c, b - a];
        for i in 0..3 {
            let u = unit(li[i]);
            t.cm[i] = Vec3::new(li[0].dot(u), li[1].dot(u), li[2].dot(u));
        }
        let main = [a, b, c];
        for i in 0..3 {
            t.ci[i] = match x0(i + 3) {
                Some(p) => {
                    let lii = [
                        main[(i + 1) % 3] - main[(i + 2) % 3],
                        p - main[(i + 1) % 3],
                        main[(i + 2) % 3] - p,
                    ];
                    let u = unit(li[i]);
                    Vec3::new(-lii[0].dot(u), -lii[1].dot(u), -lii[2].dot(u))
                }
                None => Vec3::ZERO,
            };
        }
        t.l0 = Vec3::new(length(li[0]), length(li[1]), length(li[2]));
        let mut t01 = b - a;
        let t02 = c - a;
        let t03 = unit(t01.cross(t02));
        let t02 = unit(t03.cross(t01));
        t01 = unit(t01);
        let nu = Self::shape_functions_derivative_u(ONE_THIRD, ONE_THIRD);
        let nv = Self::shape_functions_derivative_v(ONE_THIRD, ONE_THIRD);
        let p0u = a * nu[0] + b * nu[1] + c * nu[2];
        let p0v = a * nv[0] + b * nv[1] + c * nv[2];
        let jxu = [[p0u.dot(t01), p0v.dot(t01)], [p0u.dot(t02), p0v.dot(t02)]];
        let det = jxu[0][0] * jxu[1][1] - jxu[1][0] * jxu[0][1];
        (det.abs() > 1e-10).then_some(())?;
        let inv = 1. / det;
        t.jux = [
            [jxu[1][1] * inv, -jxu[0][1] * inv],
            [-jxu[1][0] * inv, jxu[0][0] * inv],
        ];
        t.e0 = Vec3::ZERO;
        t.k0 = Vec3::ZERO;
        let (mut phi0, mut ri) = ([0.; 3], [0.; 3]);
        for i in 0..3 {
            if let Some(p) = x0(i + 3) {
                let (p1, p2) = (main[(i + 1) % 3], main[(i + 2) % 3]);
                let t0i3 = unit((p - p1).cross(p2 - p1));
                let ni = unit((p1 - p2).cross(t03));
                phi0[i] = ni.dot(t0i3).atan2(t03.dot(t0i3));
                let l0i = [t.l0.x, t.l0.y, t.l0.z][i];
                let h_i = length((p - p1).cross(p2 - p1)) / l0i;
                let h_m = 2.0 * t.area / l0i;
                ri[i] = (1.0 / h_i) / ((1.0 / h_m) + (1.0 / h_i));
            } else {
                phi0[i] = 0.;
                ri[i] = 0.5;
            }
        }
        t.phi0 = Vec3::new(phi0[0], phi0[1], phi0[2]);
        t.ri = Vec3::new(ri[0], ri[1], ri[2]);
        t.k0 *= t.area * 4.0;
        let numbers = [
            t.area, t.l0.x, t.l0.y, t.l0.z, t.ri.x, t.ri.y, t.ri.z, t.phi0.x, t.phi0.y, t.phi0.z,
        ];
        (numbers.iter().all(|v| v.is_finite()) && t.jux.iter().flatten().all(|v| v.is_finite()))
            .then_some(())?;
        self.set_as_neutral(nodes)?;
        *self = t;
        Some(())
    }

    /// `Update`: as `ChElementGeneric::Update`, the internal forces are no longer current.
    pub fn update(&mut self) {
        self.generic.forces_up_to_date = false;
    }
    /// `ChElementGeneric::Kstiffness`: the state of the generic element, with the last loaded K, R, M block.
    pub fn generic(&self) -> &GenericState {
        &self.generic
    }

    /// `GetDensity`: the thickness-weighted mean density of the layers (kg/m³); NaN without layers, as in C++.
    pub fn density(&self) -> f64 {
        let total = self
            .layers
            .iter()
            .fold(0., |s, l| s + l.material.density() * l.thickness);
        total / self.tot_thickness
    }

    fn node_mass(&self) -> f64 {
        let mass_per_area = self.density() * self.tot_thickness;
        ONE_THIRD * (self.area * mass_per_area)
    }

    /// `EleIntLoadLumpedMass_Md`: a third of the mass on each main node, at the node offsets (`c` scales it); the
    /// error is unchanged.
    pub fn ele_int_load_lumped_mass_md(
        &self,
        nodes: &[FeaNode],
        md: &mut [f64],
        error: &mut f64,
        c: f64,
    ) -> Option<()> {
        self.check_nodes(nodes)?;
        c.is_finite().then_some(())?;
        let mass = self.node_mass();
        let offsets: Vec<usize> = (0..3)
            .map(|i| Some(self.get(nodes, i)?.offsets().1 as usize))
            .collect::<Option<_>>()?;
        offsets
            .iter()
            .all(|&o| o.checked_add(3).is_some_and(|end| end <= md.len()))
            .then_some(())?;
        for o in offsets {
            for d in 0..3 {
                md[o + d] += mass * c;
            }
        }
        let _ = error;
        Some(())
    }

    /// `GetStateBlock`: the positions of the used nodes.
    pub fn state_block(&self, nodes: &[FeaNode]) -> Option<Vec<f64>> {
        let mut d = vec![0.; self.num_coords_pos_level()];
        self.loadable_get_state_block_pos_level(nodes, 0, &mut d)?;
        Some(d)
    }

    /// `ComputeInternalForces`: the internal forces at the node positions; updates `e`, `k`, `n`, `m` and `phi`.
    pub fn compute_internal_forces(&mut self, nodes: &[FeaNode]) -> Option<Vec<f64>> {
        let n = self.num_coords_pos_level();
        let (mut x, mut w) = (vec![0.; n], vec![0.; n]);
        self.loadable_get_state_block_pos_level(nodes, 0, &mut x)?;
        self.loadable_get_state_block_vel_level(nodes, 0, &mut w)?;
        self.compute_internal_forces_impl(&x, &w)
    }

    /// `ComputeInternalForces_impl`: the internal forces at the positions `state_x` of the used nodes (the speeds
    /// `state_w` do not enter). Updates `e`, `k`, `n`, `m` and `phi`; refused, with them unchanged, for vectors of
    /// the wrong size, inputs that are not finite or a missing set-up.
    pub fn compute_internal_forces_impl(
        &mut self,
        state_x: &[f64],
        state_w: &[f64],
    ) -> Option<Vec<f64>> {
        let size = self.num_coords_pos_level();
        (size > 0 && state_x.len() == size && state_w.len() == size).then_some(())?;
        state_x
            .iter()
            .chain(state_w)
            .all(|v| v.is_finite())
            .then_some(())?;
        (self.area > 0.).then_some(())?;
        let mut np = [Vec3::ZERO; 6];
        let mut stride = 0;
        for (i, p) in np.iter_mut().enumerate() {
            if self.nodes[i].is_some() {
                *p = Vec3::new(
                    state_x[3 * stride],
                    state_x[3 * stride + 1],
                    state_x[3 * stride + 2],
                );
                stride += 1;
            }
        }
        let t1 = np[1] - np[0];
        let t2 = np[2] - np[0];
        let t3 = unit(t1.cross(t2));
        let nx = Self::shape_functions_derivative_x(&self.jux, ONE_THIRD, ONE_THIRD);
        let ny = Self::shape_functions_derivative_y(&self.jux, ONE_THIRD, ONE_THIRD);
        let p1 = np[0] * nx[0] + np[1] * nx[1] + np[2] * nx[2];
        let p2 = np[0] * ny[0] + np[1] * ny[1] + np[2] * ny[2];
        let e = Vec3::new(
            0.5 * (p1.dot(p1) - 1.0),
            0.5 * (p2.dot(p2) - 1.0),
            p1.dot(p2),
        );
        let mut k = Vec3::ZERO;
        let mut phi = [0.; 3];
        let mut ti3 = [Vec3::ZERO; 3];
        let (l0, ri, phi0) = (
            [self.l0.x, self.l0.y, self.l0.z],
            [self.ri.x, self.ri.y, self.ri.z],
            [self.phi0.x, self.phi0.y, self.phi0.z],
        );
        let ll = |i: usize| Vec3::new(nx[i] * nx[i], ny[i] * ny[i], -2.0 * nx[i] * ny[i]);
        for i in 0..3 {
            if self.nodes[i + 3].is_some() {
                let (q1, q2) = (np[(i + 1) % 3], np[(i + 2) % 3]);
                ti3[i] = unit((np[i + 3] - q1).cross(q2 - q1));
                let ni = unit((q1 - q2).cross(t3));
                phi[i] = ni.dot(ti3[i]).atan2(t3.dot(ti3[i]));
                let dphi = phi[i] - phi0[i];
                let lambda = 1.0;
                k += ll(i) * ((lambda * ri[i] * dphi) / l0[i]);
            }
        }
        k *= self.area * 4.0;
        let (mut n, mut m) = (Vec3::ZERO, Vec3::ZERO);
        for (il, layer) in self.layers.iter().enumerate() {
            let (ln, lm, _) = layer.material.compute_stress(
                e,
                k,
                self.layers_z[il],
                self.layers_z[il + 1],
                layer.theta,
                None,
            )?;
            n += ln;
            m += lm;
        }
        let mut fi = vec![0.; size];
        let add = |f: &mut Vec<f64>, at: usize, v: Vec3| {
            f[3 * at] += v.x;
            f[3 * at + 1] += v.y;
            f[3 * at + 2] += v.z;
        };
        for iv in 0..3 {
            let s = -self.area * 1.0;
            let v = p1 * (n.x * nx[iv]) + p2 * (n.y * ny[iv]) + (p2 * nx[iv] + p1 * ny[iv]) * n.z;
            add(&mut fi, iv, v * s);
        }
        let mut used_tri = 0;
        let cm = self.cm.map(|c| [c.x, c.y, c.z]);
        let ci = self.ci.map(|c| [c.x, c.y, c.z]);
        for it in 0..3 {
            if self.nodes[it + 3].is_some() {
                let coeff = self.area * 1.0 * 2.0 * ri[it] * (1.0 / l0[it]) * m.dot(ll(it));
                let ii = [used_tri + 3, (it + 2) % 3, (it + 1) % 3];
                for iv in 0..3 {
                    add(&mut fi, iv, t3 * (-coeff * cm[it][iv]));
                    add(&mut fi, ii[iv], ti3[it] * (-coeff * ci[it][iv]));
                }
                used_tri += 1;
            }
        }
        fi.iter().all(|v| v.is_finite()).then_some(())?;
        (self.e, self.k, self.n, self.m) = (e, k, n, m);
        self.phi = Vec3::new(phi[0], phi[1], phi[2]);
        Some(fi)
    }

    /// `ComputeKRMmatricesGlobal`: `Kfactor K + Rfactor R + Mfactor M`, row major, with `K = -dQ/dx` and `R =
    /// -dQ/dv` forward differences of step [STIFFNESS_DELTA] and the lumped mass on the main nodes. The last force
    /// evaluation leaves `e`, `k`, `n`, `m` and `phi`, as in C++.
    pub fn compute_krm_matrices_global(
        &mut self,
        nodes: &[FeaNode],
        kfactor: f64,
        rfactor: f64,
        mfactor: f64,
    ) -> Option<Vec<f64>> {
        [kfactor, rfactor, mfactor]
            .iter()
            .all(|v| v.is_finite())
            .then_some(())?;
        let rows = self.num_coords_pos_level();
        let (mut x, mut w) = (vec![0.; rows], vec![0.; rows]);
        self.loadable_get_state_block_pos_level(nodes, 0, &mut x)?;
        self.loadable_get_state_block_vel_level(nodes, 0, &mut w)?;
        let mut t = self.clone();
        let q0 = t.compute_internal_forces_impl(&x, &w)?;
        let mut h = vec![0.; rows * rows];
        let scale = -1.0 / STIFFNESS_DELTA;
        if kfactor != 0. {
            let mut delta = vec![0.; rows];
            let mut x_inc = vec![0.; rows];
            for i in 0..rows {
                delta[i] += STIFFNESS_DELTA;
                t.loadable_state_increment(nodes, 0, &mut x_inc, &x, 0, &delta)?;
                let q1 = t.compute_internal_forces_impl(&x_inc, &w)?;
                delta[i] -= STIFFNESS_DELTA;
                for r in 0..rows {
                    h[r * rows + i] = kfactor * ((q1[r] - q0[r]) * scale);
                }
            }
        }
        if rfactor != 0. {
            let mut w_inc = w.clone();
            for i in 0..rows {
                w_inc[i] += STIFFNESS_DELTA;
                let q1 = t.compute_internal_forces_impl(&x, &w_inc)?;
                w_inc[i] -= STIFFNESS_DELTA;
                for r in 0..rows {
                    h[r * rows + i] += rfactor * ((q1[r] - q0[r]) * scale);
                }
            }
        }
        if mfactor != 0. {
            let mass = t.node_mass();
            for i in 0..9 {
                h[i * rows + i] += mfactor * mass;
            }
        }
        h.iter().all(|v| v.is_finite()).then_some(())?;
        *self = t;
        Some(h)
    }

    /// `EvaluateSectionPoint`: the point at the parameters `(u, v)` of the current main triangle.
    pub fn evaluate_section_point(&self, nodes: &[FeaNode], u: f64, v: f64) -> Option<Vec3> {
        self.check_nodes(nodes)?;
        let n = Self::shape_functions(u, v);
        let (a, b, c) = (
            self.pos(nodes, 0)?,
            self.pos(nodes, 1)?,
            self.pos(nodes, 2)?,
        );
        finite3(a * n[0] + b * n[1] + c * n[2])
    }
    /// `EvaluateSectionDisplacement`: the point and a zero rotation.
    pub fn evaluate_section_displacement(
        &self,
        nodes: &[FeaNode],
        u: f64,
        v: f64,
    ) -> Option<(Vec3, Vec3)> {
        Some((self.evaluate_section_point(nodes, u, v)?, Vec3::ZERO))
    }
    /// `EvaluateSectionFrame`: the point and the unit quaternion.
    pub fn evaluate_section_frame(
        &self,
        nodes: &[FeaNode],
        u: f64,
        v: f64,
    ) -> Option<(Vec3, Quat)> {
        Some((self.evaluate_section_point(nodes, u, v)?, Quat::IDENTITY))
    }
    /// `EvaluateSectionVelNorm`: the velocity at `(u, v)` (m/s). The compiled class adds it to `result`; with
    /// [Self::set_compiled_quirks] the sum is returned, otherwise `result` is ignored.
    pub fn evaluate_section_vel_norm(
        &self,
        nodes: &[FeaNode],
        u: f64,
        v: f64,
        result: Vec3,
    ) -> Option<Vec3> {
        self.check_nodes(nodes)?;
        finite3(result)?;
        let n = Self::shape_functions(u, v);
        let mut r = if self.compiled_quirks {
            result
        } else {
            Vec3::ZERO
        };
        for (i, w) in n.iter().enumerate() {
            r += self.get(nodes, i)?.rate(0)? * *w;
        }
        finite3(r)
    }
    /// `IsTriangleShell`: true.
    pub fn is_triangle_shell(&self) -> bool {
        true
    }
    /// `IsTriangleIntegrationNeeded`: true.
    pub fn is_triangle_integration_needed(&self) -> bool {
        true
    }
    /// `IsTrianglePrismIntegrationNeeded`: true.
    pub fn is_triangle_prism_integration_needed(&self) -> bool {
        true
    }

    /// `GetLoadableNumCoordsPosLevel`.
    pub fn loadable_num_coords_pos_level(&self) -> usize {
        3 * self.used.len()
    }
    /// `GetLoadableNumCoordsVelLevel`.
    pub fn loadable_num_coords_vel_level(&self) -> usize {
        3 * self.used.len()
    }
    fn block(&self, nodes: &[FeaNode], offset: usize, out: &mut [f64], rate: bool) -> Option<()> {
        self.check_nodes(nodes)?;
        (offset.checked_add(3 * self.used.len())? <= out.len()).then_some(())?;
        for (j, &i) in self.used.iter().enumerate() {
            let n = self.get(nodes, i)?;
            let v = if rate { n.rate(0)? } else { n.value(0)? };
            out[offset + 3 * j..offset + 3 * j + 3].copy_from_slice(&[v.x, v.y, v.z]);
        }
        Some(())
    }
    /// `LoadableGetStateBlockPosLevel`: the positions of the used nodes from `offset`.
    pub fn loadable_get_state_block_pos_level(
        &self,
        nodes: &[FeaNode],
        offset: usize,
        out: &mut [f64],
    ) -> Option<()> {
        self.block(nodes, offset, out, false)
    }
    /// `LoadableGetStateBlockVelLevel`: the velocities of the used nodes from `offset`.
    pub fn loadable_get_state_block_vel_level(
        &self,
        nodes: &[FeaNode],
        offset: usize,
        out: &mut [f64],
    ) -> Option<()> {
        self.block(nodes, offset, out, true)
    }
    /// `LoadableStateIncrement`: `NodeIntStateIncrement` of each used node.
    pub fn loadable_state_increment(
        &self,
        nodes: &[FeaNode],
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Option<()> {
        self.check_nodes(nodes)?;
        let mut trial = x_new.to_vec();
        for (j, &i) in self.used.iter().enumerate() {
            self.get(nodes, i)?.node_int_state_increment(
                off_x + 3 * j,
                &mut trial,
                x,
                off_v + 3 * j,
                dv,
            )?;
        }
        x_new.copy_from_slice(&trial);
        Some(())
    }
    /// `GetNumFieldCoords`: 3.
    pub fn num_field_coords(&self) -> usize {
        3
    }
    /// `GetNumSubBlocks`: one per used node.
    pub fn num_sub_blocks(&self) -> usize {
        self.used.len()
    }
    /// `GetSubBlockOffset`: the velocity offset of used node `block`.
    pub fn sub_block_offset(&self, nodes: &[FeaNode], block: usize) -> Option<u32> {
        Some(self.get(nodes, *self.used.get(block)?)?.offsets().1)
    }
    /// `GetSubBlockSize`: 3.
    pub fn sub_block_size(&self, _block: usize) -> usize {
        3
    }
    /// `IsSubBlockActive`: whether used node `block` is free.
    pub fn is_sub_block_active(&self, nodes: &[FeaNode], block: usize) -> Option<bool> {
        Some(!self.get(nodes, *self.used.get(block)?)?.is_fixed())
    }
    /// `LoadableGetVariables`: the node indices whose proxies the element uses.
    pub fn loadable_get_variables(&self) -> Vec<usize> {
        self.used.iter().filter_map(|&i| self.nodes[i]).collect()
    }

    fn nf(&self, u: f64, v: f64, f: &[f64], qi: &mut [f64]) -> Option<()> {
        (f.len() >= 3 && qi.len() >= 9 && u.is_finite() && v.is_finite()).then_some(())?;
        f[..3].iter().all(|x| x.is_finite()).then_some(())?;
        let n = Self::shape_functions(u, v);
        qi.fill(0.);
        for (i, w) in n.iter().enumerate() {
            for d in 0..3 {
                qi[3 * i + d] = w * f[d];
            }
        }
        Some(())
    }
    /// `ComputeNF` on the surface: `Q = N' F` on the main nodes (zero on the neighbours); returns `detJ`, twice
    /// the area.
    pub fn compute_nf(&self, u: f64, v: f64, qi: &mut [f64], f: &[f64]) -> Option<f64> {
        self.nf(u, v, f, qi)?;
        Some(self.area * 2.0)
    }
    /// `ComputeNF` in the volume (`w` unused): returns `detJ`, the thickness times the area.
    pub fn compute_nf_volume(
        &self,
        u: f64,
        v: f64,
        w: f64,
        qi: &mut [f64],
        f: &[f64],
    ) -> Option<f64> {
        w.is_finite().then_some(())?;
        self.nf(u, v, f, qi)?;
        Some(self.tot_thickness * self.area)
    }
    /// `ComputeNormal`: the unit normal of the current main triangle.
    pub fn compute_normal(&self, nodes: &[FeaNode], _u: f64, _v: f64) -> Option<Vec3> {
        self.check_nodes(nodes)?;
        let (a, b, c) = (
            self.pos(nodes, 0)?,
            self.pos(nodes, 1)?,
            self.pos(nodes, 2)?,
        );
        Some(unit((b - a).cross(c - a)))
    }
}

impl FeaElement for ShellBst {
    fn num_nodes(&self) -> usize {
        ShellBst::num_nodes(self)
    }
    fn num_coords_pos_level(&self) -> usize {
        ShellBst::num_coords_pos_level(self)
    }
    fn node_num_coords_pos_level(&self, n: usize) -> usize {
        ShellBst::node_num_coords_pos_level(self, n)
    }
    fn node(&self, n: usize) -> Option<usize> {
        ShellBst::node(self, n)
    }
    fn state_block(&self, nodes: &[FeaNode]) -> Option<Vec<f64>> {
        ShellBst::state_block(self, nodes)
    }
    fn compute_krm_matrices_global(
        &mut self,
        nodes: &[FeaNode],
        kfactor: f64,
        rfactor: f64,
        mfactor: f64,
    ) -> Option<Vec<f64>> {
        ShellBst::compute_krm_matrices_global(self, nodes, kfactor, rfactor, mfactor)
    }
    fn compute_internal_forces(&mut self, nodes: &[FeaNode]) -> Option<Vec<f64>> {
        ShellBst::compute_internal_forces(self, nodes)
    }
    /// The gravity of `ChElementGeneric` through the volume `ComputeNF` of the element and its mean density.
    fn compute_gravity_forces(&self, nodes: &[FeaNode], g: Vec3) -> Option<Vec<f64>> {
        self.check_nodes(nodes)?;
        g.is_finite().then_some(())?;
        let nf = |u: f64, v: f64, w: f64, q: &mut [f64], f: &[f64]| {
            self.compute_nf_volume(u, v, w, q, f)
        };
        gravity_forces_triangle_prism(self.loadable_num_coords_vel_level(), self.density(), g, nf)
    }
    fn generic_state(&mut self) -> &mut GenericState {
        &mut self.generic
    }
    fn update(&mut self) {
        ShellBst::update(self)
    }
    /// The override of ChElementShellBST: a third of the mass on each main node.
    fn ele_int_load_lumped_mass_md(
        &mut self,
        nodes: &[FeaNode],
        md: &mut [f64],
        error: &mut f64,
        c: f64,
    ) -> Option<()> {
        ShellBst::ele_int_load_lumped_mass_md(self, nodes, md, error, c)
    }
    fn inject_krm_matrices(&self) -> Vec<usize> {
        self.loadable_get_variables()
    }
}

impl ShellElement for ShellBst {
    fn evaluate_section_displacement(
        &self,
        nodes: &[FeaNode],
        u: f64,
        v: f64,
    ) -> Option<(Vec3, Vec3)> {
        ShellBst::evaluate_section_displacement(self, nodes, u, v)
    }
    fn evaluate_section_frame(&self, nodes: &[FeaNode], u: f64, v: f64) -> Option<(Vec3, Quat)> {
        ShellBst::evaluate_section_frame(self, nodes, u, v)
    }
    fn evaluate_section_point(&self, nodes: &[FeaNode], u: f64, v: f64) -> Option<Vec3> {
        ShellBst::evaluate_section_point(self, nodes, u, v)
    }
    fn evaluate_section_vel_norm(
        &self,
        nodes: &[FeaNode],
        u: f64,
        v: f64,
        result: Vec3,
    ) -> Option<Vec3> {
        ShellBst::evaluate_section_vel_norm(self, nodes, u, v, result)
    }
    fn is_triangle_shell(&self) -> bool {
        true
    }
}
