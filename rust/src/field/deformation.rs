//! Element residual and Jacobian of ChFEModelDeformation on the field
//! elements ChFieldElementTetrahedron4 and ChFieldElementHexahedron8, with
//! any [StressMaterial].
//!
//! Positions x are current node positions in m, velocities in m/s, the
//! internal loads −Σ Bᵀ S w |J| in N. The Jacobian H = k K + r R + m M
//! holds the material tangent Bᵀ C B (without geometric stiffness, as in
//! the class), the damping tangent Bᵀ D B and the consistent mass
//! ρ Nᵢ Nⱼ I, all integrated with the default quadrature of the element.

use super::stress::{determinant, inverse, mul, Error, StressMaterial, Voigt};
use crate::hexa::Matrix3;
use crate::math::Vec3;
use crate::quadrature::{tetrahedron_rule, GaussLegendre};

/// Highest Gauss–Legendre order per axis accepted for hexahedra.
pub const MAX_HEXAHEDRON_ORDER: usize = 10;

/// Field element with its reference node positions X in m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FieldElement {
    /// ChFieldElementTetrahedron4: N = (ξ₀, ξ₁, ξ₂, 1 − ξ₀ − ξ₁ − ξ₂),
    /// default quadrature order 1.
    Tetrahedron4([Vec3; 4]),
    /// ChFieldElementHexahedron8 on [−1, 1]³, default order 2 (2 × 2 × 2).
    Hexahedron8([Vec3; 8]),
}

pub(super) struct Point {
    pub(super) n: Vec<f64>,
    dnde: Vec<[f64; 3]>,
    pub(super) dndx: Vec<[f64; 3]>,
    jinv: Matrix3,
    /// Quadrature weight times det J.
    pub(super) s: f64,
}

/// The isotropic thermal stretch of ChFEModelThermoDeformation: at a point
/// with temperature T = Σ Nᵢ Tᵢ, αₜ = 1 + α (T − T₀) and the mechanical
/// deformation is F_m = F / αₜ.
#[derive(Clone, Copy, Debug)]
pub struct Expansion<'a> {
    /// Nodal temperatures of the element in K.
    pub temperatures: &'a [f64],
    /// Linear expansion coefficient α in 1/K.
    pub coefficient: f64,
    /// Rest temperature T₀ in K.
    pub rest: f64,
}

impl FieldElement {
    pub fn nodes(&self) -> &[Vec3] {
        match self {
            Self::Tetrahedron4(x) => x,
            Self::Hexahedron8(x) => x,
        }
    }

    /// GetNode, GetTetrahedronNode or GetHexahedronNode: the reference
    /// position of node `n`, in m.
    pub fn node(&self, n: usize) -> Option<Vec3> {
        self.nodes().get(n).copied()
    }

    /// GetSpatialDimensions: 3.
    pub fn spatial_dimensions(&self) -> usize {
        3
    }

    /// GetManifoldDimensions of ChFieldElementVolume: 3.
    pub fn manifold_dimensions(&self) -> usize {
        3
    }

    /// GetNumFaces: 4 for the tetrahedron, 6 for the hexahedron.
    pub fn num_faces(&self) -> usize {
        match self {
            Self::Tetrahedron4(_) => 4,
            Self::Hexahedron8(_) => 6,
        }
    }

    /// BuildFace: face `face` as a ChFieldTetrahedron4Face or a
    /// ChFieldHexahedron8Face.
    pub fn face(&self, face: usize) -> Option<super::face::FieldFace> {
        super::face::FieldFace::new(*self, face)
    }

    /// IsTetrahedronIntegrationCompatible: true for the tetrahedron.
    pub fn is_tetrahedron_integration_compatible(&self) -> bool {
        matches!(self, Self::Tetrahedron4(_))
    }

    /// IsTrianglePrismIntegrationCompatible: false for both elements.
    pub fn is_triangle_prism_integration_compatible(&self) -> bool {
        false
    }

    /// Update: nothing to do, as in both classes.
    pub fn update(&mut self) {}

    /// SetupInitial: nothing to do, as in both classes.
    pub fn setup_initial(&mut self) {}

    /// GetQuadratureOrder of a new element.
    pub fn default_order(&self) -> usize {
        match self {
            Self::Tetrahedron4(_) => 1,
            Self::Hexahedron8(_) => 2,
        }
    }

    /// ComputeN.
    pub fn shape(&self, eta: [f64; 3]) -> Vec<f64> {
        let [a, b, c] = eta;
        match self {
            Self::Tetrahedron4(_) => vec![a, b, c, 1.0 - a - b - c],
            Self::Hexahedron8(_) => HEX_SIGNS
                .iter()
                .map(|s| 0.125 * (1. + s[0] * a) * (1. + s[1] * b) * (1. + s[2] * c))
                .collect(),
        }
    }

    /// ComputedNde: per node, the derivatives with respect to ξ₀, ξ₁, ξ₂.
    pub fn shape_derivatives(&self, eta: [f64; 3]) -> Vec<[f64; 3]> {
        let [a, b, c] = eta;
        match self {
            Self::Tetrahedron4(_) => {
                vec![[1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [-1., -1., -1.]]
            }
            Self::Hexahedron8(_) => HEX_SIGNS
                .iter()
                .map(|s| {
                    let (u, v, w) = (1. + s[0] * a, 1. + s[1] * b, 1. + s[2] * c);
                    [
                        s[0] * (v * w) * 0.125,
                        s[1] * (u * w) * 0.125,
                        s[2] * (u * v) * 0.125,
                    ]
                })
                .collect(),
        }
    }

    /// ComputeJ: J = X dNdeᵀ and its determinant (signed).
    pub fn jacobian(&self, eta: [f64; 3]) -> (Matrix3, f64) {
        let x = self.nodes();
        let d = self.shape_derivatives(eta);
        let j: Matrix3 = std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                x.iter()
                    .zip(&d)
                    .map(|(p, g)| [p.x, p.y, p.z][r] * g[c])
                    .sum()
            })
        });
        let det = match self {
            Self::Tetrahedron4(n) => (n[0] - n[3]).dot((n[1] - n[3]).cross(n[2] - n[3])),
            Self::Hexahedron8(_) => super::stress::determinant(&j),
        };
        (j, det)
    }

    fn jacobian_inverse(&self, j: &Matrix3) -> Option<Matrix3> {
        match self {
            Self::Tetrahedron4(n) => {
                let (a, b, c) = (n[0] - n[3], n[1] - n[3], n[2] - n[3]);
                let inv = 1.0 / a.dot(b.cross(c));
                let rows =
                    [b.cross(c), c.cross(a), a.cross(b)].map(|r| [inv * r.x, inv * r.y, inv * r.z]);
                rows.iter().flatten().all(|v| v.is_finite()).then_some(rows)
            }
            Self::Hexahedron8(_) => inverse(j),
        }
    }

    /// GetMaterialPointWeight for every point of the given order:
    /// (weight, ξ).
    pub fn quadrature(&self, order: usize) -> Option<Vec<(f64, [f64; 3])>> {
        match self {
            Self::Tetrahedron4(_) if order == 1 => Some(vec![(1.0 / 6.0, [0.25; 3])]),
            Self::Tetrahedron4(_) => Some(
                tetrahedron_rule(order)?
                    .iter()
                    .map(|p| (p[3] * (1.0 / 6.0), [p[0], p[1], p[2]]))
                    .collect(),
            ),
            Self::Hexahedron8(_) => {
                if order > MAX_HEXAHEDRON_ORDER {
                    return None;
                }
                let rule = GaussLegendre::new(order)?;
                let p = rule.points();
                let mut out = Vec::with_capacity(p.len().pow(3));
                for a in p {
                    for b in p {
                        for c in p {
                            out.push((a[1] * b[1] * c[1], [a[0], b[0], c[0]]));
                        }
                    }
                }
                Some(out)
            }
        }
    }

    /// GetNumMaterialPoints at a quadrature order.
    pub fn point_count(&self, order: usize) -> Result<usize, Error> {
        self.quadrature(order)
            .map(|rule| rule.len())
            .ok_or(Error::InvalidParameter)
    }

    pub(super) fn points(&self, order: usize) -> Result<Vec<Point>, Error> {
        if self.nodes().iter().any(|p| !p.is_finite()) {
            return Err(Error::InvalidDeformation);
        }
        let rule = self.quadrature(order).ok_or(Error::InvalidParameter)?;
        rule.into_iter()
            .map(|(weight, eta)| {
                let (j, det) = self.jacobian(eta);
                if !(det.is_finite() && det > 0.) {
                    return Err(Error::InvalidDeformation);
                }
                let jinv = self.jacobian_inverse(&j).ok_or(Error::InvalidDeformation)?;
                let dnde = self.shape_derivatives(eta);
                let dndx = dnde
                    .iter()
                    .map(|g| {
                        std::array::from_fn(|a| {
                            jinv[0][a] * g[0] + jinv[1][a] * g[1] + jinv[2][a] * g[2]
                        })
                    })
                    .collect();
                Ok(Point {
                    n: self.shape(eta),
                    dnde,
                    dndx,
                    jinv,
                    s: weight * det,
                })
            })
            .collect()
    }
}

// Corner signs of ChFieldElementHexahedron8, in node order.
const HEX_SIGNS: [[f64; 3]; 8] = [
    [-1., -1., -1.],
    [1., -1., -1.],
    [1., 1., -1.],
    [-1., 1., -1.],
    [-1., -1., 1.],
    [1., -1., 1.],
    [1., 1., 1.],
    [-1., 1., 1.],
];

// Σᵢ xᵢ dNdeᵢᵀ: a 3 × 3 matrix from a nodal vector field.
fn gradient(values: &[Vec3], dnde: &[[f64; 3]]) -> Matrix3 {
    std::array::from_fn(|r| {
        std::array::from_fn(|c| {
            values
                .iter()
                .zip(dnde)
                .map(|(p, g)| [p.x, p.y, p.z][r] * g[c])
                .sum()
        })
    })
}

// ChFEModelDeformation::ComputeB: 6 × 3n, row-major.
fn strain_matrix(dndx: &[[f64; 3]], f: &Matrix3) -> Vec<[f64; 6]> {
    // One entry per column: the six rows of B for that column.
    let col = |k: usize| [f[0][k], f[1][k], f[2][k]];
    let mut b = Vec::with_capacity(3 * dndx.len());
    for g in dndx {
        for d in 0..3 {
            let (f0, f1, f2) = (col(0)[d], col(1)[d], col(2)[d]);
            b.push([
                g[0] * f0,
                g[1] * f1,
                g[2] * f2,
                g[1] * f2 + g[2] * f1,
                g[0] * f2 + g[2] * f0,
                g[0] * f1 + g[1] * f0,
            ]);
        }
    }
    b
}

/// ChFEModelThermoDeformation::ComputeB: the 9 × 4n matrix that maps the
/// variations of [x, y, z, T] of n nodes to those of the Green-Lagrange
/// strain (xx, yy, zz, yz, xz, xy, engineering shear) and of ∇T, from the
/// shape gradients dN/dX (1/m) and the deformation gradient F. One entry per
/// column, node by node; None for nonfinite input.
pub fn thermo_strain_matrix(dndx: &[[f64; 3]], f: &Matrix3) -> Option<Vec<[f64; 9]>> {
    let finite = dndx.iter().chain(f).flatten().all(|v| v.is_finite());
    let strain = strain_matrix(dndx, f);
    let b: Vec<[f64; 9]> = strain
        .as_chunks::<3>()
        .0
        .iter()
        .zip(dndx)
        .flat_map(|(columns, g)| {
            std::array::from_fn::<_, 4, _>(|c| {
                std::array::from_fn(|r| match (c, r) {
                    (0..3, 0..6) => columns[c][r],
                    (3, 6..) => g[r - 6],
                    _ => 0.,
                })
            })
        })
        .collect();
    (finite && b.iter().flatten().all(|v| v.is_finite())).then_some(b)
}

struct State<'a> {
    element: &'a FieldElement,
    material: &'a StressMaterial,
    positions: &'a [Vec3],
    velocities: &'a [Vec3],
    expansion: Option<Expansion<'a>>,
}

impl State<'_> {
    fn check(&self) -> Result<(), Error> {
        let n = self.element.nodes().len();
        if self.positions.len() != n || self.velocities.len() != n {
            return Err(Error::InvalidParameter);
        }
        if self
            .positions
            .iter()
            .chain(self.velocities)
            .any(|p| !p.is_finite())
        {
            return Err(Error::InvalidDeformation);
        }
        if let Some(e) = self.expansion {
            if e.temperatures.len() != n || !(e.coefficient.is_finite() && e.rest.is_finite()) {
                return Err(Error::InvalidParameter);
            }
            if e.temperatures.iter().any(|t| !t.is_finite()) {
                return Err(Error::InvalidDeformation);
            }
        }
        Ok(())
    }

    // F_m = F F_t⁻¹ with F_t⁻¹ = I / αₜ, as the diagonal product of the
    // class: each entry times 1 / αₜ.
    fn mechanical(&self, p: &Point, f: Matrix3) -> Result<Matrix3, Error> {
        let Some(e) = self.expansion else {
            return Ok(f);
        };
        let t: f64 = p.n.iter().zip(e.temperatures).map(|(n, t)| t * n).sum();
        let stretch = 1. + e.coefficient * (t - e.rest);
        let inv = 1.0 / stretch;
        if !(inv.is_finite() && stretch > 0.) {
            return Err(Error::InvalidDeformation);
        }
        Ok(f.map(|row| row.map(|x| x * inv)))
    }

    // F and, when the material needs it, l = V dNdeᵀ J_x⁻¹.
    fn kinematics(&self, p: &Point) -> Result<(Matrix3, Option<Matrix3>), Error> {
        let jx = gradient(self.positions, &p.dnde);
        let f = mul(&jx, &p.jinv);
        let l = if self.material.needs_velocity_gradient() {
            let jx_inv = inverse(&jx).ok_or(Error::InvalidDeformation)?;
            Some(mul(&gradient(self.velocities, &p.dnde), &jx_inv))
        } else {
            None
        };
        Ok((f, l))
    }
}

/// ElementComputeInternalLoads: −Σ Bᵀ S w |J| per node coordinate (3n
/// values, node-major), in N. `order` None uses the default order.
pub fn internal_loads(
    element: &FieldElement,
    material: &StressMaterial,
    positions: &[Vec3],
    velocities: &[Vec3],
    order: Option<usize>,
) -> Result<Vec<f64>, Error> {
    internal_loads_expanded(element, material, positions, velocities, None, order)
}

/// [internal_loads] with the thermal stretch of ChFEModelThermoDeformation
/// (PointComputeInternalLoads, deformation part): S and B at F_m.
pub fn internal_loads_expanded(
    element: &FieldElement,
    material: &StressMaterial,
    positions: &[Vec3],
    velocities: &[Vec3],
    expansion: Option<Expansion>,
    order: Option<usize>,
) -> Result<Vec<f64>, Error> {
    let state = State {
        element,
        material,
        positions,
        velocities,
        expansion,
    };
    state.check()?;
    let order = order.unwrap_or(element.default_order());
    let width = material.point_width() * element.point_count(order)?;
    point_loads(&state, order, &vec![0.; width], &mut vec![0.; width])
}

/// [internal_loads_expanded] with the point data of the element:
/// `committed` holds [StressMaterial::point_width] values per integration
/// point, in the order of the quadrature, and `trial` receives the data
/// that the end of the step commits. On error `trial` is unspecified.
#[allow(clippy::too_many_arguments)]
pub fn internal_loads_with_data(
    element: &FieldElement,
    material: &StressMaterial,
    positions: &[Vec3],
    velocities: &[Vec3],
    expansion: Option<Expansion>,
    order: Option<usize>,
    committed: &[f64],
    trial: &mut [f64],
) -> Result<Vec<f64>, Error> {
    let state = State {
        element,
        material,
        positions,
        velocities,
        expansion,
    };
    state.check()?;
    point_loads(
        &state,
        order.unwrap_or(element.default_order()),
        committed,
        trial,
    )
}

fn point_loads(
    state: &State,
    order: usize,
    committed: &[f64],
    trial: &mut [f64],
) -> Result<Vec<f64>, Error> {
    let points = state.element.points(order)?;
    let width = state.material.point_width();
    if committed.len() != width * points.len() || trial.len() != committed.len() {
        return Err(Error::InvalidParameter);
    }
    let mut fi = vec![0.; 3 * state.positions.len()];
    for_each_point(state, &points, width, committed, trial, |p, _, f, s| {
        for (value, row) in fi.iter_mut().zip(strain_matrix(&p.dndx, &f)) {
            *value += -(row.iter().zip(&s).map(|(b, s)| b * s).sum::<f64>()) * p.s;
        }
    })?;
    Ok(fi)
}

// The pass of PointComputeInternalLoads over the points: for each point the
// total deformation gradient F, the mechanical one F_m and the second
// Piola–Kirchhoff stress of the material at F_m.
fn for_each_point(
    state: &State,
    points: &[Point],
    width: usize,
    committed: &[f64],
    trial: &mut [f64],
    mut visit: impl FnMut(&Point, Matrix3, Matrix3, Voigt),
) -> Result<(), Error> {
    for (i, p) in points.iter().enumerate() {
        let (f, l) = state.kinematics(p)?;
        let f_m = state.mechanical(p, f)?;
        let range = i * width..(i + 1) * width;
        let s = state.material.stress_at(
            &f_m,
            l.as_ref(),
            &committed[range.clone()],
            &mut trial[range],
        )?;
        visit(p, f, f_m, s);
    }
    Ok(())
}

/// The auxiliary data of one material point that the internal-load pass of
/// ChFEModelDeformation (ChFieldDataAuxiliaryDeformation) and
/// ChFEModelThermoDeformation (ChFieldDataAuxiliaryThermoDeformation)
/// stores: the total deformation gradient F, the mechanical one F_m
/// (F without the thermal stretch; F itself without expansion) and the
/// second Piola–Kirchhoff stress S in Pa, in the Voigt order xx, yy, zz,
/// yz, xz, xy of ChStressTensor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointTensors {
    pub f: Matrix3,
    pub f_m: Matrix3,
    pub s: Voigt,
}

/// The material-point data of one element at the given state, point by
/// point in quadrature order, as get_data_per_matpoint_aux reads it after
/// the internal loads. `committed` holds the point data of the material
/// ([StressMaterial::point_width] values per point).
pub fn point_tensors(
    element: &FieldElement,
    material: &StressMaterial,
    positions: &[Vec3],
    velocities: &[Vec3],
    expansion: Option<Expansion>,
    order: Option<usize>,
    committed: &[f64],
) -> Result<Vec<PointTensors>, Error> {
    let state = State {
        element,
        material,
        positions,
        velocities,
        expansion,
    };
    state.check()?;
    let points = element.points(order.unwrap_or(element.default_order()))?;
    let width = material.point_width();
    if committed.len() != width * points.len() {
        return Err(Error::InvalidParameter);
    }
    let mut trial = committed.to_vec();
    let mut out = Vec::with_capacity(points.len());
    for_each_point(
        &state,
        &points,
        width,
        committed,
        &mut trial,
        |_, f, f_m, s| {
            out.push(PointTensors { f, f_m, s });
        },
    )?;
    Ok(out)
}

/// The tensor extractors of ChFEModelDeformation and
/// ChFEModelThermoDeformation (ChVisualDataExtractorMatrix33 on the
/// auxiliary data of a material point).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointTensor {
    /// ExtractDeformationGradientF: F.
    DeformationGradientF,
    /// ExtractRightCauchyGreenC: C = Fᵀ F.
    RightCauchyGreenC,
    /// ExtractLeftCauchyGreenB: B = F Fᵀ.
    LeftCauchyGreenB,
    /// ExtractGreenLagrangeStrain: E = (Fᵀ F − I) / 2.
    GreenLagrangeStrain,
    /// ExtractEulerAlmansiStrain: e = (I − (F Fᵀ)⁻¹) / 2.
    EulerAlmansiStrain,
    /// ExtractStress2ndPiolaKirchhoff: S as a symmetric matrix, in Pa.
    Stress2ndPiolaKirchhoff,
    /// ExtractStressCauchy: σ = F S Fᵀ / det F, in Pa.
    StressCauchy,
}

impl PointTensor {
    /// All extractors, in the order of the class declarations.
    pub const ALL: [PointTensor; 7] = [
        Self::DeformationGradientF,
        Self::RightCauchyGreenC,
        Self::LeftCauchyGreenB,
        Self::GreenLagrangeStrain,
        Self::EulerAlmansiStrain,
        Self::Stress2ndPiolaKirchhoff,
        Self::StressCauchy,
    ];

    /// Extract: the tensor from the data of one point, all from the total
    /// F as in the class. On ChFEModelThermoDeformation
    /// (`thermo_deformation`) the compiled stress extractors return nothing,
    /// as they read the data type of ChFEModelDeformation
    /// (ChFEModelThermoDeformation.h:505 and :515); `compiled_quirks` gives
    /// that None, the default gives the stress. None also for a singular
    /// F F ᵀ or det F.
    pub fn extract(
        self,
        t: &PointTensors,
        thermo_deformation: bool,
        compiled_quirks: bool,
    ) -> Option<Matrix3> {
        let f = &t.f;
        let ft: Matrix3 = std::array::from_fn(|r| std::array::from_fn(|c| f[c][r]));
        let identity = |r: usize, c: usize| if r == c { 1. } else { 0. };
        let stress = || -> Matrix3 {
            let [xx, yy, zz, yz, xz, xy] = t.s;
            [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
        };
        if thermo_deformation
            && compiled_quirks
            && matches!(self, Self::Stress2ndPiolaKirchhoff | Self::StressCauchy)
        {
            return None;
        }
        Some(match self {
            Self::DeformationGradientF => *f,
            Self::RightCauchyGreenC => mul(&ft, f),
            Self::LeftCauchyGreenB => mul(f, &ft),
            Self::GreenLagrangeStrain => {
                let c = mul(&ft, f);
                std::array::from_fn(|r| std::array::from_fn(|k| 0.5 * (c[r][k] - identity(r, k))))
            }
            Self::EulerAlmansiStrain => {
                let b_inv = inverse(&mul(f, &ft))?;
                std::array::from_fn(|r| {
                    std::array::from_fn(|k| 0.5 * (identity(r, k) - b_inv[r][k]))
                })
            }
            Self::Stress2ndPiolaKirchhoff => stress(),
            Self::StressCauchy => {
                let det = determinant(f);
                if det == 0. || !det.is_finite() {
                    return None;
                }
                // ((1 / det F) F) S Fᵀ, in the order of the class.
                let scale = 1.0 / det;
                let scaled = f.map(|row| row.map(|v| scale * v));
                mul(&mul(&scaled, &stress()), &ft)
            }
        })
    }
}

/// ElementComputeKRMmatrices: k K + r R + m M, (3n)² values row-major.
/// The damping tangent is used only when `r` ≠ 0. `order` None uses the
/// default order.
#[allow(clippy::too_many_arguments)]
pub fn krm(
    element: &FieldElement,
    material: &StressMaterial,
    positions: &[Vec3],
    velocities: &[Vec3],
    k: f64,
    r: f64,
    m: f64,
    order: Option<usize>,
) -> Result<Vec<f64>, Error> {
    krm_expanded(
        element,
        material,
        positions,
        velocities,
        None,
        [k, r, m],
        order,
    )
}

/// [krm] with the thermal stretch of ChFEModelThermoDeformation
/// (PointComputeKRMmatrices, deformation block): C, D and B at F_m;
/// `factors` are k, r and m.
pub fn krm_expanded(
    element: &FieldElement,
    material: &StressMaterial,
    positions: &[Vec3],
    velocities: &[Vec3],
    expansion: Option<Expansion>,
    factors: [f64; 3],
    order: Option<usize>,
) -> Result<Vec<f64>, Error> {
    let points = element.point_count(order.unwrap_or(element.default_order()))?;
    krm_with_data(
        element,
        material,
        positions,
        velocities,
        expansion,
        factors,
        order,
        &vec![0.; material.point_width() * points],
    )
}

/// [krm_expanded] with the committed point data of the element, laid out as
/// in [internal_loads_with_data]: the tangent of a material with history
/// belongs to the same return map as its stress.
#[allow(clippy::too_many_arguments)]
pub fn krm_with_data(
    element: &FieldElement,
    material: &StressMaterial,
    positions: &[Vec3],
    velocities: &[Vec3],
    expansion: Option<Expansion>,
    factors: [f64; 3],
    order: Option<usize>,
    committed: &[f64],
) -> Result<Vec<f64>, Error> {
    let [k, r, m] = factors;
    let state = State {
        element,
        material,
        positions,
        velocities,
        expansion,
    };
    state.check()?;
    if !(k.is_finite() && r.is_finite() && m.is_finite()) {
        return Err(Error::InvalidParameter);
    }
    let points = element.points(order.unwrap_or(element.default_order()))?;
    let width = material.point_width();
    if committed.len() != width * points.len() {
        return Err(Error::InvalidParameter);
    }
    let size = 3 * positions.len();
    let mut h = vec![0.; size * size];
    for (point, p) in points.iter().enumerate() {
        let (kp, rp, mp) = (k * p.s, r * p.s, m * p.s);
        if kp != 0. || rp != 0. {
            let (f, l) = state.kinematics(p)?;
            let f = state.mechanical(p, f)?;
            let (c, d) =
                material.tangent_at(&f, l.as_ref(), &committed[point * width..][..width])?;
            let b = strain_matrix(&p.dndx, &f);
            let product = |t: &[[f64; 6]; 6], factor: f64, h: &mut [f64]| {
                let bt: Vec<[f64; 6]> = b
                    .iter()
                    .map(|row| std::array::from_fn(|j| (0..6).map(|i| row[i] * t[i][j]).sum()))
                    .collect();
                for (a, left) in bt.iter().enumerate() {
                    for (e, right) in b.iter().enumerate() {
                        h[a * size + e] +=
                            factor * left.iter().zip(right).map(|(x, y)| x * y).sum::<f64>();
                    }
                }
            };
            product(&c, kp, &mut h);
            if rp != 0. {
                product(&d, rp, &mut h);
            }
        }
        if mp != 0. {
            let scalar = mp * material.density();
            for (i, ni) in p.n.iter().enumerate() {
                for (j, nj) in p.n.iter().enumerate() {
                    let entry = scalar * ni * nj;
                    for axis in 0..3 {
                        h[(3 * i + axis) * size + 3 * j + axis] += entry;
                    }
                }
            }
        }
    }
    Ok(h)
}

#[cfg(test)]
mod tests;
