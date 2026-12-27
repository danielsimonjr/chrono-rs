//! `ChMaterialBeamANCF` and the assembly shared by the ANCF beam elements
//! [`crate::beam_ancf_3243`] and [`crate::beam_ancf_3333`].
//!
//! The material splits its 6 x 6 matrix of elastic coefficients into a diagonal part `D0` without the
//! Poisson effect and a 3 x 3 block `Dv` for the normal strains with it, in the strain order
//! `(xx, yy, zz, yz, xz, xy)`. The beams integrate `D0` on a full rule (3 points along the axis and 2 in each
//! cross-section direction) and `Dv` on a reduced rule (3 points on the axis), which avoids Poisson
//! locking. Both parts live in one [`Solid`] as two integration groups.
//!
//! Chrono behaviour that differs from its documentation, and what this port does:
//! - `ChMaterialBeamANCF.cpp` (`Calc_D0_Dv`, `D0(4) = G.y * k1` and `D0(5) = G.x * k2`) pairs the
//!   shear correction factor `k1` (documented along the beam local y axis) with the shear modulus of
//!   the xz plane and `k2` (local z axis) with the shear modulus of the xy plane. `Calc_E_eps` of the same
//!   class pairs `k1` with `G_xy` and `k2` with `G_xz`, as the documentation says. By default this port uses
//!   the documented pairing everywhere: `D0 = (E_x, E_y, E_z, G_yz, k2 G_xz, k1 G_xy)`. The results are
//!   the same as Chrono's for `k1 == k2`; for `k1 != k2` the entries `D0(4)` and `D0(5)` differ.
//!   [`MaterialBeamAncf::with_shear_pairing`] with [`ShearPairing::Chrono`] gives `D0` as the compiled class
//!   computes it, `(E_x, E_y, E_z, G_yz, k1 G_xz, k2 G_xy)`; the element fixtures of the beams use it.
//! - Chrono divides by `k = 1 - nu_23 nu_32 - nu_12 nu_21 - nu_13 nu_31 - nu_12 nu_23 nu_31 -
//!   nu_21 nu_32 nu_13` and by `delta` of `Calc_E_eps_Nu` without a check. A material with `k <= 0` or
//!   `delta <= 0` (for example an isotropic one with `nu = 0.5`, where `k = 0`) gives infinite entries
//!   in Chrono; this port rejects it with [`Error::InvalidMaterial`].
//! - The pre-integration Jacobian keeps the damping coefficient below the threshold `1e-10`, where
//!   the forces and the continuous-integration Jacobian switch the damping off (`:2887` against `:1697` in
//!   `ChElementBeamANCF_3243.cpp`, `:2897` against `:1707` in `ChElementBeamANCF_3333.cpp`).
#![allow(clippy::needless_range_loop)]

pub use crate::ancf_core::solid::Method;
use crate::ancf_core::solid::{
    accumulate_mass, columns, reference_determinant, tensor_rule, Engine, Group, Kit, Section,
    Slab, Solid, Voigt,
};
pub use crate::ancf_core::Error;
use crate::math::Vec3;
use std::sync::Arc;

/// Which shear correction factor scales which shear modulus in `D0(4)` and `D0(5)`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ShearPairing {
    /// As documented: `k1` acts along the local y axis and scales `G_xy`, `k2` acts along z and scales `G_xz`.
    #[default]
    Documented,
    /// As `Calc_D0_Dv` of the compiled class: `D0(4) = G_xz k1` and `D0(5) = G_xy k2`.
    Chrono,
}

/// Beam material `ChMaterialBeamANCF`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MaterialBeamAncf {
    density: f64,
    shear_moduli: [f64; 3],
    shear_factors: [f64; 2],
    pairing: ShearPairing,
    d0: [f64; 6],
    dv: [[f64; 3]; 3],
    e_eps: [[f64; 6]; 6],
    e_eps_nu: [[f64; 6]; 6],
}

impl MaterialBeamAncf {
    /// Isotropic material (`E`, `nu`, `G = E / (2 (1 + nu))`) with the shear correction factors `k1` (local y)
    /// and `k2` (local z).
    pub fn isotropic(density: f64, e: f64, nu: f64, k1: f64, k2: f64) -> Result<Self, Error> {
        if !(nu.is_finite() && nu > -1.) {
            return Err(Error::InvalidMaterial);
        }
        let g = 0.5 * e / (1. + nu);
        Self::orthotropic(density, [e; 3], [nu; 3], [g; 3], k1, k2)
    }

    /// Orthotropic material: moduli `(E_x, E_y, E_z)`, Poisson ratios `(nu_xy, nu_xz, nu_yz)` and shear moduli
    /// `(G_xy, G_xz, G_yz)`.
    pub fn orthotropic(
        density: f64,
        e: [f64; 3],
        nu: [f64; 3],
        g: [f64; 3],
        k1: f64,
        k2: f64,
    ) -> Result<Self, Error> {
        let positive = |v: &f64| v.is_finite() && *v > 0.;
        if !positive(&density)
            || !e.iter().all(positive)
            || !g.iter().all(positive)
            || !positive(&k1)
            || !positive(&k2)
            || !nu.iter().all(|v| v.is_finite())
        {
            return Err(Error::InvalidMaterial);
        }
        let (nu12, nu13, nu23) = (nu[0], nu[1], nu[2]);
        let nu21 = nu12 * e[1] / e[0];
        let nu31 = nu13 * e[2] / e[0];
        let nu32 = nu23 * e[2] / e[1];
        let k =
            1. - nu23 * nu32 - nu12 * nu21 - nu13 * nu31 - nu12 * nu23 * nu31 - nu21 * nu32 * nu13;
        let delta = 1.
            - (nu[0] * nu[0]) * e[1] / e[0]
            - (nu[1] * nu[1]) * e[2] / e[0]
            - (nu[2] * nu[2]) * e[2] / e[1]
            - 2. * nu[0] * nu[1] * nu[2] * e[2] / e[0];
        if !(k.is_finite() && k > 0. && delta.is_finite() && delta > 0.) {
            return Err(Error::InvalidMaterial);
        }
        let d0 = [e[0], e[1], e[2], g[2], g[1] * k2, g[0] * k1];
        let dv = [
            [
                e[0] * (1. - nu23 * nu32) / k - d0[0],
                e[0] * (nu23 * nu31 + nu21) / k,
                e[0] * (nu21 * nu32 + nu31) / k,
            ],
            [
                e[1] * (nu13 * nu32 + nu12) / k,
                e[1] * (1. - nu13 * nu31) / k - d0[1],
                e[1] * (nu12 * nu31 + nu32) / k,
            ],
            [
                e[2] * (nu12 * nu23 + nu13) / k,
                e[2] * (nu13 * nu21 + nu23) / k,
                e[2] * (1. - nu12 * nu21) / k - d0[2],
            ],
        ];
        let mut e_eps = [[0.; 6]; 6];
        e_eps[0][0] = e[0];
        e_eps[1][1] = e[1];
        e_eps[3][3] = e[2];
        e_eps[2][2] = g[0] * k1;
        e_eps[4][4] = g[1] * k2;
        e_eps[5][5] = g[2];
        let mut e_eps_nu = [[0.; 6]; 6];
        e_eps_nu[0][0] = e[0] * ((1. - (nu[2] * nu[2]) * e[2] / e[1]) / delta - 1.);
        e_eps_nu[1][1] = e[1] * ((1. - (nu[1] * nu[1]) * e[2] / e[0]) / delta - 1.);
        e_eps_nu[3][3] = e[2] * ((1. - (nu[0] * nu[0]) * e[1] / e[0]) / delta - 1.);
        e_eps_nu[0][1] = e[1] * (nu[0] + nu[1] * nu[2] * e[2] / e[1]) / delta;
        e_eps_nu[0][3] = e[2] * (nu[1] + nu[2] * nu[0]) / delta;
        e_eps_nu[1][0] = e_eps_nu[0][1];
        e_eps_nu[1][3] = e[2] * (nu[2] + nu[1] * nu[0] * e[1] / e[0]) / delta;
        e_eps_nu[3][0] = e_eps_nu[0][3];
        e_eps_nu[3][1] = e[2] * (nu[2] + nu[1] * nu[0] * e[1] / e[0]) / delta;
        Ok(Self {
            density,
            shear_moduli: g,
            shear_factors: [k1, k2],
            pairing: ShearPairing::Documented,
            d0,
            dv,
            e_eps,
            e_eps_nu,
        })
    }

    /// The material with `D0(4)` and `D0(5)` paired as selected. `Dv` and `E_eps` do not depend on the pairing.
    pub fn with_shear_pairing(mut self, pairing: ShearPairing) -> Self {
        let (g, [k1, k2]) = (self.shear_moduli, self.shear_factors);
        let (xz, xy) = match pairing {
            ShearPairing::Documented => (g[1] * k2, g[0] * k1),
            ShearPairing::Chrono => (g[1] * k1, g[0] * k2),
        };
        self.d0[4] = xz;
        self.d0[5] = xy;
        self.pairing = pairing;
        self
    }

    /// The pairing of the shear factors in `D0`.
    pub fn shear_pairing(&self) -> ShearPairing {
        self.pairing
    }

    /// Density.
    pub fn density(&self) -> f64 {
        self.density
    }

    /// Diagonal of the coefficients without the Poisson effect, order `(xx, yy, zz, yz, xz, xy)`.
    pub fn d0(&self) -> &[f64; 6] {
        &self.d0
    }

    /// Block of the coefficients with the Poisson effect for the normal strains (`Get_Dv`).
    pub fn dv(&self) -> &[[f64; 3]; 3] {
        &self.dv
    }

    /// The full matrix `diag(D0)` plus `Dv` in its upper block (`Get_D`).
    pub fn d(&self) -> Voigt {
        let mut d = [[0.; 6]; 6];
        for i in 0..6 {
            d[i][i] = self.d0[i];
        }
        for i in 0..3 {
            for j in 0..3 {
                d[i][j] += self.dv[i][j];
            }
        }
        d
    }

    /// The matrix of elastic coefficients of `ChElementBeam` (`Get_E_eps`).
    pub fn e_eps(&self) -> &[[f64; 6]; 6] {
        &self.e_eps
    }

    /// The matrix of elastic coefficients with the Poisson effect of `ChElementBeam` (`Get_E_eps_Nu`).
    pub fn e_eps_nu(&self) -> &[[f64; 6]; 6] {
        &self.e_eps_nu
    }
}

/// The straight segment of a beam builder (`ChBuilderBeamANCF_3243` and `ChBuilderBeamANCF_3333`): `n` elements from
/// `a` to `b` (m); `fix_first` fixes the node at `a` (`GetLastBeamNodes().front()->SetFixed(true)`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment {
    pub n: usize,
    pub a: Vec3,
    pub b: Vec3,
    pub fix_first: bool,
}

/// The nodes and elements of a built beam (`GetLastBeamNodes`, `GetLastBeamElements`), in the builder's order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BuiltBeam {
    pub nodes: Vec<usize>,
    pub elements: Vec<usize>,
}

/// The most elements of one built beam.
pub const MAX_BUILT_ELEMENTS: usize = 4096;

/// The node layout of both ANCF beam builders: the nodes carry the position and the `directions`, each normalized as
/// `ChVector3::Normalize`; with `middle` each element also gets a middle node, added before its end node, and its node
/// list is (start, end, middle). `make` builds an element from its reference coordinates and the length
/// `|b - a| / n`. The mesh is changed only when every node and element is accepted.
pub(crate) fn build_segment(
    mesh: &mut crate::fea::step::Mesh,
    Segment { n, a, b, fix_first }: Segment,
    directions: &[Vec3],
    middle: bool,
    make: impl Fn(&[f64], f64) -> Result<Solid, Error> + Clone + Send + Sync + 'static,
) -> Result<BuiltBeam, Error> {
    use crate::{ancf_core::chrono_normalized, fea::step::Element};
    let finite = a.is_finite() && b.is_finite() && directions.iter().all(|d| d.is_finite());
    if n == 0 || n > MAX_BUILT_ELEMENTS || !finite {
        return Err(Error::InvalidInput);
    }
    let directions: Vec<Vec3> = directions.iter().map(|&d| chrono_normalized(d)).collect();
    let length = (b - a).norm_squared().sqrt() / n as f64;
    let mut next = mesh.clone();
    let mut built = BuiltBeam {
        nodes: Vec::new(),
        elements: Vec::with_capacity(n),
    };
    let add = |next: &mut crate::fea::step::Mesh, p: Vec3, fixed: bool| {
        let x: Vec<f64> = std::iter::once(p)
            .chain(directions.iter().copied())
            .flat_map(|q| [q.x, q.y, q.z])
            .collect();
        next.add_node(&x, &vec![0.; x.len()], fixed)
    };
    let mut start = add(&mut next, a, fix_first)?;
    built.nodes.push(start);
    for i in 1..=n {
        let end_point = a + (b - a) * (i as f64 / n as f64);
        let mut ids = vec![start];
        let centre = if middle {
            // ChVector3::operator/ scales by the reciprocal.
            let c = add(
                &mut next,
                end_point - (b - a) * (1. / (2. * n as f64)),
                false,
            )?;
            built.nodes.push(c);
            Some(c)
        } else {
            None
        };
        let end = add(&mut next, end_point, false)?;
        built.nodes.push(end);
        ids.push(end);
        ids.extend(centre);
        let make = make.clone();
        let id = next.add_built_element(&ids, move |x| {
            Ok(Element::Solid(Box::new(make(x, length)?)))
        })?;
        built.elements.push(id);
        start = end;
    }
    *mesh = next;
    Ok(built)
}

/// Assemble a beam element from its shape functions. `mass_points` is the number of Gauss points along the
/// axis for the mass matrix (two in each cross-section direction).
pub(crate) fn assemble(
    kit: Arc<dyn Kit>,
    reference: &[f64],
    material: &MaterialBeamAncf,
    alpha: f64,
    method: Method,
    mass_points: usize,
) -> Result<Solid, Error> {
    let n = kit.shape_count();
    if reference.len() != 3 * n || !reference.iter().all(|v| v.is_finite()) {
        return Err(Error::InvalidGeometry);
    }
    if !alpha.is_finite() || alpha < 0. {
        return Err(Error::InvalidMaterial);
    }
    let ebar0 = columns(reference);
    let slab = Slab {
        thickness: 0.,
        zoffset: 0.,
    };
    let shape = |xi: f64, eta: f64, zeta: f64| kit.shape(xi, eta, zeta, slab);
    let mut diag = [[0.; 6]; 6];
    let mut block = [[0.; 6]; 6];
    for i in 0..6 {
        diag[i][i] = material.d0[i];
    }
    for i in 0..3 {
        for j in 0..3 {
            block[i][j] = material.dv[i][j];
        }
    }
    let groups = vec![
        Group::new(diag, &ebar0, &tensor_rule([3, 2, 2])?, shape)?,
        Group::new(block, &ebar0, &tensor_rule([3, 1, 1])?, shape)?,
    ];
    let (mut mass, mut gravity) = (vec![0.; n * n], vec![0.; n]);
    for r in &tensor_rule([mass_points, 2, 2])? {
        let sh = shape(r[0], r[1], r[2]);
        let det = reference_determinant(&ebar0, &sh.d);
        if !det.is_finite() || det <= 0. {
            return Err(Error::InvalidGeometry);
        }
        accumulate_mass(
            &mut mass,
            &mut gravity,
            r[3] * material.density * det,
            &sh.s,
        );
    }
    Solid::new(
        kit,
        Engine::new(n, alpha, groups)?,
        method,
        slab,
        vec![Section {
            slab,
            d: material.d(),
        }],
        ebar0,
        (mass, gravity),
        material.density,
    )
}
