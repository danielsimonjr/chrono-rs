//! Four-node shell with geometrically exact kinematics, following Chrono's
//! `ChElementShellReissner4` (Reissner-Mindlin theory, assumed natural strain
//! for the transverse shear, stiffness-proportional damping, geometric stiffness).
//! Positions are in metres, rotations are unit quaternions, forces in newtons,
//! torques in newton-metres, density in kg/m^3 and time in seconds.
//!
//! A node carries a position and a rotation. Its six velocity-level
//! coordinates are the velocity and the angular velocity in the node frame.
//! The corner nodes are A, B, C, D at natural coordinates (1, 1), (-1, 1),
//! (-1, -1), (1, -1). A layer stack has centred z levels unless a bottom
//! level is given.
//!
//! The mass matrix is the heuristic lumped one of Chrono: one quarter tile of
//! mass and box inertia per node, taken at the nearest Gauss point. Like
//! Chrono, [`Element::matrices`] reads the orientations that the last call of
//! [`Element::internal_forces`] left, so call the forces first for each state.
//! The enhanced-assumed-strain modes of the C++ class are compiled out there
//! and are not ported.
#![allow(clippy::needless_range_loop)] // Tensor indices are shared by several arrays.

use crate::fea::rotutils;
use crate::math::{Quat, Vec3};
use linalg::{
    add, apply, apply_t, column, diagonal, from_quat, mul, outer, put, quat_from_rotation_vector,
    scale, star, sub, transpose, Matrix3, EYE3, ZERO3,
};

pub(crate) mod linalg;
mod material;
mod mesh;
mod plasticity;
mod section;
pub use section::Section;

pub use material::{Elasticity, Material, Matrix12, Strain12};
pub use mesh::Mesh;
pub use plasticity::{
    finite_difference_tangent, InternalData, Plasticity, StressCap, RETURN_ITERATIONS,
    RETURN_TOLERANCE, TANGENT_STEP,
};

/// A matrix of 24 rows and columns: the degrees of freedom of the nodes A, B, C, D in turn,
/// each as a position and a rotation about the node axes.
pub type Matrix24 = [[f64; 24]; 24];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A density, modulus, factor or damping coefficient is not valid.
    InvalidMaterial,
    /// The thickness or angle of a layer is not valid, or there is no layer.
    InvalidLayer,
    /// A coordinate or quaternion is not finite, or a quaternion is not of unit length.
    InvalidGeometry,
    /// A load, factor or index is not valid, or the state was not evaluated first.
    InvalidInput,
    /// The element has no area at a Gauss point.
    Degenerate,
    /// A result is not finite.
    NumericalFailure,
    /// The linear system is singular.
    SolveFailed,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidMaterial => "invalid density, modulus or damping coefficient",
            Self::InvalidLayer => "invalid or missing layer",
            Self::InvalidGeometry => "a coordinate or quaternion is not valid",
            Self::InvalidInput => "invalid load, factor, index or evaluation order",
            Self::Degenerate => "the element has no area at a Gauss point",
            Self::NumericalFailure => "a result is not finite",
            Self::SolveFailed => "the linear system is singular",
        })
    }
}

impl std::error::Error for Error {}

/// State of one node.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Node {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    /// Angular velocity in the node frame.
    pub angular_velocity: Vec3,
}

impl Node {
    pub fn new(position: Vec3, rotation: Quat) -> Self {
        Self {
            position,
            rotation,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
        }
    }

    fn is_valid(&self) -> bool {
        let q = self.rotation;
        let norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        self.position.is_finite()
            && self.velocity.is_finite()
            && self.angular_velocity.is_finite()
            && q.is_finite()
            && (norm - 1.).abs() < 1e-6
    }

    fn matrix(&self) -> Matrix3 {
        from_quat(self.rotation)
    }
}

/// One layer of the shell, from the bottom up.
#[derive(Clone, Debug)]
pub struct Layer {
    pub thickness: f64,
    /// Fibre angle in radians.
    pub angle: f64,
    pub material: Material,
}

fn gauss() -> f64 {
    1. / 3f64.sqrt()
}

fn xi_ip() -> [[f64; 2]; 4] {
    let g = gauss();
    [[-g, -g], [g, -g], [g, g], [-g, g]]
}

const XI_A: [[f64; 2]; 4] = [[0., 1.], [-1., 0.], [0., -1.], [1., 0.]];
const XI_NODE: [[f64; 2]; 4] = [[1., 1.], [-1., 1.], [-1., -1.], [1., -1.]];

/// Bilinear shape functions of the nodes A, B, C, D.
pub fn shape_functions(xi: [f64; 2]) -> [f64; 4] {
    [
        0.25 * (1. + xi[0]) * (1. + xi[1]),
        0.25 * (1. - xi[0]) * (1. + xi[1]),
        0.25 * (1. - xi[0]) * (1. - xi[1]),
        0.25 * (1. + xi[0]) * (1. - xi[1]),
    ]
}

/// Derivatives of the shape functions: `[node][direction]`.
pub fn shape_derivatives(xi: [f64; 2]) -> [[f64; 2]; 4] {
    [
        [0.25 * (1. + xi[1]), 0.25 * (1. + xi[0])],
        [-0.25 * (1. + xi[1]), 0.25 * (1. - xi[0])],
        [-0.25 * (1. - xi[1]), -0.25 * (1. - xi[0])],
        [0.25 * (1. - xi[1]), -0.25 * (1. + xi[0])],
    ]
}

fn interp(v: &[Vec3; 4], xi: [f64; 2]) -> Vec3 {
    let l = shape_functions(xi);
    v[0] * l[0] + v[1] * l[1] + v[2] * l[2] + v[3] * l[3]
}

fn interp_derivatives(v: &[Vec3; 4], d: &[[f64; 2]; 4]) -> [Vec3; 2] {
    [
        v[0] * d[0][0] + v[1] * d[1][0] + v[2] * d[2][0] + v[3] * d[3][0],
        v[0] * d[0][1] + v[1] * d[1][1] + v[2] * d[2][1] + v[3] * d[3][1],
    ]
}

fn components(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn strain_vector(parts: [Vec3; 4]) -> Strain12 {
    let mut out = [0.; 12];
    for (chunk, v) in out.chunks_mut(3).zip(parts) {
        chunk.copy_from_slice(&components(v));
    }
    out
}

fn split(v: &Strain12) -> [Vec3; 4] {
    [
        Vec3::new(v[0], v[1], v[2]),
        Vec3::new(v[3], v[4], v[5]),
        Vec3::new(v[6], v[7], v[8]),
        Vec3::new(v[9], v[10], v[11]),
    ]
}

/// Local frame of the surface at `xi`: tangents normalised, Gram-Schmidt completed.
fn tangent_frame(xa: &[Vec3; 4], xi: [f64; 2]) -> Matrix3 {
    let d = shape_derivatives(xi);
    let [x1, x2] = interp_derivatives(xa, &d);
    let t1 = x1 / x1.norm();
    let t2 = x2 / x2.norm();
    let t3 = t1.cross(t2);
    let t3 = t3 / t3.norm();
    let t2 = t3.cross(t1);
    [[t1.x, t2.x, t3.x], [t1.y, t2.y, t3.y], [t1.z, t2.z, t3.z]]
}

/// Orientation fields interpolated from the nodal rotations.
struct Orientation {
    xa: [Vec3; 4],
    t_overline: Matrix3,
    phi_n: [Vec3; 4],
    phi_ip: [Vec3; 4],
    t_ip: [Matrix3; 4],
    phi_delta_ip: [[Matrix3; 4]; 4],
    t_a: [Matrix3; 4],
    phi_delta_a: [[Matrix3; 4]; 4],
    gamma_n: [Matrix3; 4],
}

fn orientation(
    nodes: &[Node; 4],
    i_ta: &[Matrix3; 4],
    i_ta_ip: &[Matrix3; 4],
    i_ta_a: &[Matrix3; 4],
) -> Orientation {
    let xa = [
        nodes[0].position,
        nodes[1].position,
        nodes[2].position,
        nodes[3].position,
    ];
    let tn: [Matrix3; 4] = std::array::from_fn(|i| mul(&nodes[i].matrix(), &i_ta[i]));
    let mut t_avg = ZERO3;
    for t in &tn {
        t_avg = add(&t_avg, t);
    }
    let t_avg = scale(&t_avg, 0.25);
    let t_overline = rotutils::rot(rotutils::vec_rot(&t_avg));
    let t_overline_t = transpose(&t_overline);
    let phi_n: [Vec3; 4] = std::array::from_fn(|i| rotutils::vec_rot(&mul(&t_overline_t, &tn[i])));
    let gamma_n: [Matrix3; 4] =
        std::array::from_fn(|n| mul(&rotutils::drot_inverse(phi_n[n]), &t_overline_t));
    let xi_ip = xi_ip();
    let mut phi_ip = [Vec3::ZERO; 4];
    let mut t_ip = [ZERO3; 4];
    let mut phi_delta_ip = [[ZERO3; 4]; 4];
    for i in 0..4 {
        phi_ip[i] = interp(&phi_n, xi_ip[i]);
        let (ri, gi) = rotutils::rot_and_drot(phi_ip[i]);
        t_ip[i] = mul(&mul(&t_overline, &ri), &i_ta_ip[i]);
        let tg = mul(&t_overline, &gi);
        for n in 0..4 {
            phi_delta_ip[i][n] = mul(&tg, &gamma_n[n]);
        }
    }
    let mut t_a = [ZERO3; 4];
    let mut phi_delta_a = [[ZERO3; 4]; 4];
    for i in 0..4 {
        let phi = interp(&phi_n, XI_A[i]);
        let (ri, gi) = rotutils::rot_and_drot(phi);
        t_a[i] = mul(&mul(&t_overline, &ri), &i_ta_a[i]);
        let tg = mul(&t_overline, &gi);
        for n in 0..4 {
            phi_delta_a[i][n] = mul(&tg, &gamma_n[n]);
        }
    }
    Orientation {
        xa,
        t_overline,
        phi_n,
        phi_ip,
        t_ip,
        phi_delta_ip,
        t_a,
        phi_delta_a,
        gamma_n,
    }
}

/// Curvature axial vectors at the Gauss points and their variations.
struct Curvature {
    k: [[Vec3; 2]; 4],
    kappa: [[[Matrix3; 4]; 2]; 4],
}

fn curvature(o: &Orientation, l_ip: &[[[f64; 2]; 4]; 4]) -> Curvature {
    let xi_ip = xi_ip();
    let mut k = [[Vec3::ZERO; 2]; 4];
    let mut kappa = [[[ZERO3; 4]; 2]; 4];
    for i in 0..4 {
        let [phi1, phi2] = interp_derivatives(&o.phi_n, &l_ip[i]);
        let gamma = rotutils::drot(o.phi_ip[i]);
        let tg = mul(&o.t_overline, &gamma);
        k[i] = [apply(&tg, phi1), apply(&tg, phi2)];
        let tmp = [
            mul(&o.t_overline, &rotutils::elle(o.phi_ip[i], phi1)),
            mul(&o.t_overline, &rotutils::elle(o.phi_ip[i], phi2)),
        ];
        let l = shape_functions(xi_ip[i]);
        for n in 0..4 {
            for a in 0..2 {
                kappa[i][a][n] = add(
                    &scale(&mul(&tmp[a], &o.gamma_n[n]), l[n]),
                    &scale(&o.phi_delta_ip[i][n], l_ip[i][n][a]),
                );
            }
        }
    }
    Curvature { k, kappa }
}

/// Everything the Jacobian needs from the last force evaluation.
#[derive(Clone, Debug)]
struct Cache {
    t_ip: [Matrix3; 4],
    b: [[[f64; 24]; 12]; 4],
    d: [[[f64; 24]; 15]; 4],
    g: [[[f64; 15]; 15]; 4],
    strain: [Strain12; 4],
}

/// The tangent and mass matrices of one state.
#[derive(Clone, Debug)]
pub struct Matrices {
    /// Stiffness `K`, from the material and the geometric part.
    pub stiffness: Matrix24,
    /// Damping `R`.
    pub damping: Matrix24,
    /// Mass `M`.
    pub mass: Matrix24,
}

/// The internal parameters of the enhanced assumed strain that the class counts (`iGetNumDof`). Chrono allocates them
/// but its forces do not use them (ChElementShellReissner4.cpp:696), nor do those of [`Element`].
pub const EAS_DOFS: usize = 7;

/// A layered shell element.
#[derive(Clone, Debug)]
pub struct Element {
    reference: [Node; 4],
    layers: Vec<Layer>,
    z: Vec<f64>,
    thickness: f64,
    len_x: f64,
    len_y: f64,
    i_ta: [Matrix3; 4],
    i_ta_ip: [Matrix3; 4],
    i_ta_a: [Matrix3; 4],
    l_ip: [[[f64; 2]; 4]; 4],
    l_a: [[[f64; 2]; 4]; 4],
    alpha: [f64; 4],
    eps0_ip: [[Vec3; 2]; 4],
    k0_ip: [[Vec3; 2]; 4],
    eps0_a: [[Vec3; 2]; 4],
    cache: Option<Box<Cache>>,
}

impl Element {
    /// Set up the element in its reference state, as `SetupInitial` does: the
    /// positions and rotations of `reference` define the zero-strain state.
    /// `z_bottom` is the level of the bottom of the first layer; `None` centres the stack.
    pub fn new(
        reference: &[Node; 4],
        layers: Vec<Layer>,
        z_bottom: Option<f64>,
    ) -> Result<Self, Error> {
        if layers.is_empty()
            || layers
                .iter()
                .any(|l| !l.thickness.is_finite() || l.thickness <= 0. || !l.angle.is_finite())
        {
            return Err(Error::InvalidLayer);
        }
        if z_bottom.is_some_and(|z| !z.is_finite()) || !reference.iter().all(Node::is_valid) {
            return Err(Error::InvalidGeometry);
        }
        let mut thickness = 0.;
        for l in &layers {
            thickness += l.thickness;
        }
        let mut z = vec![z_bottom.unwrap_or(-0.5 * thickness)];
        for (k, l) in layers.iter().enumerate() {
            z.push(z[k] + l.thickness);
        }
        let xa: [Vec3; 4] = std::array::from_fn(|i| reference[i].position);
        let xi_ip = xi_ip();

        // Initial orientation of the node, Gauss point and ANS-point frames.
        let i_ta: [Matrix3; 4] = std::array::from_fn(|i| {
            mul(
                &transpose(&reference[i].matrix()),
                &tangent_frame(&xa, XI_NODE[i]),
            )
        });
        let o1 = orientation(reference, &i_ta, &[EYE3; 4], &[EYE3; 4]);
        let i_ta_ip: [Matrix3; 4] =
            std::array::from_fn(|i| mul(&transpose(&o1.t_ip[i]), &tangent_frame(&xa, xi_ip[i])));
        let i_ta_a: [Matrix3; 4] =
            std::array::from_fn(|i| mul(&transpose(&o1.t_a[i]), &tangent_frame(&xa, XI_A[i])));
        let o = orientation(reference, &i_ta, &i_ta_ip, &i_ta_a);

        let surface = |t: &Matrix3, xi: [f64; 2]| {
            let [x1, x2] = interp_derivatives(&xa, &shape_derivatives(xi));
            let (c0, c1) = (column(t, 0), column(t, 1));
            [[c0.dot(x1), c0.dot(x2)], [c1.dot(x1), c1.dot(x2)]]
        };
        let inverse = |s: [[f64; 2]; 2]| {
            let det = s[0][0] * s[1][1] - s[0][1] * s[1][0];
            let inv = 1. / det;
            (
                det,
                [
                    [s[1][1] * inv, -s[0][1] * inv],
                    [-s[1][0] * inv, s[0][0] * inv],
                ],
            )
        };
        let times = |d: &[[f64; 2]; 4], s: &[[f64; 2]; 2]| -> [[f64; 2]; 4] {
            std::array::from_fn(|n| {
                [
                    d[n][0] * s[0][0] + d[n][1] * s[1][0],
                    d[n][0] * s[0][1] + d[n][1] * s[1][1],
                ]
            })
        };
        let mut alpha = [0.; 4];
        let mut l_ip = [[[0.; 2]; 4]; 4];
        for i in 0..4 {
            let s = surface(&o.t_ip[i], xi_ip[i]);
            let (det, inv) = inverse(s);
            if !det.is_finite() || det == 0. {
                return Err(Error::Degenerate);
            }
            alpha[i] = det;
            l_ip[i] = times(&shape_derivatives(xi_ip[i]), &inv);
        }
        let mut l_a = [[[0.; 2]; 4]; 4];
        for i in 0..4 {
            let s = surface(&o.t_a[i], XI_A[i]);
            let (det, inv) = inverse(s);
            if !det.is_finite() || det == 0. {
                return Err(Error::Degenerate);
            }
            l_a[i] = times(&shape_derivatives(XI_A[i]), &inv);
        }

        let curv = curvature(&o, &l_ip);
        let mut eps0_ip = [[Vec3::ZERO; 2]; 4];
        let mut k0_ip = [[Vec3::ZERO; 2]; 4];
        for i in 0..4 {
            let y = interp_derivatives(&xa, &l_ip[i]);
            for a in 0..2 {
                eps0_ip[i][a] = apply_t(&o.t_ip[i], y[a]);
                k0_ip[i][a] = apply_t(&o.t_ip[i], curv.k[i][a]);
            }
        }
        let mut eps0_a = [[Vec3::ZERO; 2]; 4];
        for i in 0..4 {
            let y = interp_derivatives(&xa, &l_a[i]);
            for a in 0..2 {
                eps0_a[i][a] = apply_t(&o.t_a[i], y[a]);
            }
        }
        let len_x = (0.5 * (xa[0] + xa[3]) - 0.5 * (xa[1] + xa[2])).norm();
        let len_y = (0.5 * (xa[0] + xa[1]) - 0.5 * (xa[3] + xa[2])).norm();
        let element = Self {
            reference: *reference,
            layers,
            z,
            thickness,
            len_x,
            len_y,
            i_ta,
            i_ta_ip,
            i_ta_a,
            l_ip,
            l_a,
            alpha,
            eps0_ip,
            k0_ip,
            eps0_a,
            cache: None,
        };
        if !element.alpha.iter().all(|a| a.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        Ok(element)
    }

    pub fn layers(&self) -> &[Layer] {
        &self.layers
    }

    /// Total thickness in metres.
    pub fn thickness(&self) -> f64 {
        self.thickness
    }

    /// Generalized gravity force (N, six values per node: force, then a zero torque) of the automatic gravity of
    /// `ChMesh` for the acceleration `g` (m/s²): `ChElementGeneric::ComputeGravityForces` with a one-point
    /// `ChLoaderGravity` on the volume `ComputeNF` of the element, which gives each node the shape function value
    /// 1/4 of the weight at the centre.
    ///
    /// `ChElementShellReissner4.cpp:1228-1229` takes `detJ = lx ly / 4 * thickness` for the volume coordinates
    /// U, V, W in [-1, 1], so the one-point rule of weight 8 integrates twice the volume: each node gets
    /// `rho t lx ly g / 2` and the element weighs twice its mass (a 0.3 x 0.3 x 0.01 shell of 500 kg/m³, 0.45 kg,
    /// feels 8.829 N under 9.81 m/s²). The weight `m g` is the default; `compiled_quirks` gives the compiled force.
    pub fn gravity_forces(&self, g: Vec3, compiled_quirks: bool) -> [f64; 24] {
        let volume_scale = if compiled_quirks { 0.5 } else { 0.25 };
        let w = g * (self.density() * self.thickness * self.len_x * self.len_y * volume_scale);
        let mut out = [0.; 24];
        for node in 0..4 {
            out[6 * node..6 * node + 3].copy_from_slice(&[w.x, w.y, w.z]);
        }
        out
    }

    /// Average density, weighted by layer thickness.
    pub fn density(&self) -> f64 {
        let mut total = 0.;
        for l in &self.layers {
            total += l.material.density() * l.thickness;
        }
        total / self.thickness
    }

    /// Mean side lengths in the reference state, along the first and second direction.
    pub fn length_x(&self) -> f64 {
        self.len_x
    }

    pub fn length_y(&self) -> f64 {
        self.len_y
    }

    /// Unit normal of the surface at `(u, v)` for the node positions.
    pub fn normal(&self, nodes: &[Node; 4], u: f64, v: f64) -> Vec3 {
        let pos: [Vec3; 4] = std::array::from_fn(|i| nodes[i].position);
        let [gx, gy] = interp_derivatives(&pos, &shape_derivatives([u, v]));
        gx.cross(gy).normalized()
    }

    /// Nodal generalised forces `N^T F` of a force and torque `f` (six values)
    /// applied at `(u, v)`, with the approximate Jacobian `lenX lenY / 4`,
    /// times the thickness for a volume load.
    pub fn nodal_load(&self, u: f64, v: f64, f: &[f64; 6], volume: bool) -> ([f64; 24], f64) {
        let n = shape_functions([u, v]);
        let mut q = [0.; 24];
        for (k, nk) in n.iter().enumerate() {
            for c in 0..6 {
                q[6 * k + c] = nk * f[c];
            }
        }
        let mut det = self.len_x * self.len_y / 4.;
        if volume {
            det *= self.thickness;
        }
        (q, det)
    }

    fn check(nodes: &[Node; 4]) -> Result<(), Error> {
        nodes
            .iter()
            .all(Node::is_valid)
            .then_some(())
            .ok_or(Error::InvalidGeometry)
    }

    /// Internal forces of the nodes in the given state, elastic plus damping:
    /// `ComputeInternalForces`. Keeps the state for [`Element::matrices`].
    /// On error the stored state is unchanged.
    pub fn internal_forces(&mut self, nodes: &[Node; 4]) -> Result<[f64; 24], Error> {
        Self::check(nodes)?;
        let o = orientation(nodes, &self.i_ta, &self.i_ta_ip, &self.i_ta_a);
        let curv = curvature(&o, &self.l_ip);
        let xi_ip = xi_ip();
        let a_n: [Matrix3; 4] = std::array::from_fn(|i| nodes[i].matrix());
        let mut b = [[[0.; 24]; 12]; 4];
        let mut d = [[[0.; 24]; 15]; 4];
        let mut g = [[[0.; 15]; 15]; 4];
        let mut strain = [[0.; 12]; 4];
        let mut y_ip = [[Vec3::ZERO; 2]; 4];
        let mut eps_tilde = [[Vec3::ZERO; 2]; 4];

        for i in 0..4 {
            y_ip[i] = interp_derivatives(&o.xa, &self.l_ip[i]);
            let t = &o.t_ip[i];
            let k_tilde: [Vec3; 2] =
                std::array::from_fn(|a| apply_t(t, curv.k[i][a]) - self.k0_ip[i][a]);
            for a in 0..2 {
                eps_tilde[i][a] = apply_t(t, y_ip[i][a]) - self.eps0_ip[i][a];
            }
            let l = shape_functions(xi_ip[i]);
            let t_t = transpose(t);
            let y_star = [star(y_ip[i][0]), star(y_ip[i][1])];
            let k_star = [star(curv.k[i][0]), star(curv.k[i][1])];
            for n in 0..4 {
                let pdl = scale(&o.phi_delta_ip[i][n], l[n]);
                for a in 0..2 {
                    put(&mut b[i], 3 * a, 6 * n, &scale(&t_t, self.l_ip[i][n][a]));
                    let m = mul(&mul(&mul(&t_t, &y_star[a]), &pdl), &a_n[n]);
                    put(&mut b[i], 3 * a, 3 + 6 * n, &m);
                    let m = add(
                        &mul(&mul(&t_t, &k_star[a]), &pdl),
                        &mul(&t_t, &curv.kappa[i][a][n]),
                    );
                    put(&mut b[i], 6 + 3 * a, 3 + 6 * n, &mul(&m, &a_n[n]));
                    put(&mut d[i], 3 * a, 6 * n, &scale(&EYE3, self.l_ip[i][n][a]));
                    put(
                        &mut d[i],
                        6 + 3 * a,
                        3 + 6 * n,
                        &mul(&curv.kappa[i][a][n], &a_n[n]),
                    );
                }
                put(&mut d[i], 12, 3 + 6 * n, &mul(&pdl, &a_n[n]));
            }
            strain[i] = strain_vector([eps_tilde[i][0], eps_tilde[i][1], k_tilde[0], k_tilde[1]]);
        }

        // Assumed natural strain of the transverse shear.
        let mut b3 = [[0.; 24]; 4];
        let mut b6 = [[0.; 24]; 4];
        let mut eps_a = [[Vec3::ZERO; 2]; 4];
        for i in 0..4 {
            let y = interp_derivatives(&o.xa, &self.l_a[i]);
            let t = &o.t_a[i];
            for a in 0..2 {
                eps_a[i][a] = apply_t(t, y[a]) - self.eps0_a[i][a];
            }
            let l = shape_functions(XI_A[i]);
            let t_t = transpose(t);
            let mut ba = [[0.; 24]; 6];
            for n in 0..4 {
                let pdl = scale(&o.phi_delta_a[i][n], l[n]);
                for a in 0..2 {
                    put(&mut ba, 3 * a, 6 * n, &scale(&t_t, self.l_a[i][n][a]));
                    let m = mul(&mul(&mul(&t_t, &star(y[a])), &pdl), &a_n[n]);
                    put(&mut ba, 3 * a, 3 + 6 * n, &m);
                }
            }
            b3[i] = ba[2];
            b6[i] = ba[5];
        }
        for i in 0..4 {
            let sh1 = [(1. + xi_ip[i][1]) * 0.5, 0., (1. - xi_ip[i][1]) * 0.5, 0.];
            let sh2 = [0., (1. - xi_ip[i][0]) * 0.5, 0., (1. + xi_ip[i][0]) * 0.5];
            strain[i][2] = sh1[0] * eps_a[0][0].z + sh1[2] * eps_a[2][0].z;
            strain[i][5] = sh2[1] * eps_a[1][1].z + sh2[3] * eps_a[3][1].z;
            for c in 0..24 {
                b[i][2][c] =
                    sh1[0] * b3[0][c] + sh1[1] * b3[1][c] + sh1[2] * b3[2][c] + sh1[3] * b3[3][c];
                b[i][5][c] =
                    sh2[0] * b6[0][c] + sh2[1] * b6[1][c] + sh2[2] * b6[2][c] + sh2[3] * b6[3][c];
            }
        }

        // Internal actions and the geometric-stiffness tensor.
        let mut fi = [0.; 24];
        let mut stress = [[0.; 12]; 4];
        for i in 0..4 {
            let mut s = [0.; 12];
            for (il, layer) in self.layers.iter().enumerate() {
                let ls = layer
                    .material
                    .stress(&strain[i], self.z[il], self.z[il + 1], layer.angle);
                for (a, v) in s.iter_mut().zip(ls) {
                    *a += v;
                }
            }
            stress[i] = s;
            let [n1, n2, m1, m2] = split(&s);
            let t = &o.t_ip[i];
            let (tn1, tn2, tm1, tm2) = (apply(t, n1), apply(t, n2), apply(t, m1), apply(t, m2));
            let (y1, y2) = (y_ip[i][0], y_ip[i][1]);
            let (k1, k2) = (curv.k[i][0], curv.k[i][1]);
            let term = |tv: Vec3, v: Vec3| sub(&outer(tv, v), &diagonal(tv.dot(v)));
            let hh = add(
                &add(&add(&term(tn1, y1), &term(tn2, y2)), &term(tm1, k1)),
                &term(tm2, k2),
            );
            put(&mut g[i], 12, 0, &star(tn1));
            put(&mut g[i], 12, 3, &star(tn2));
            put(&mut g[i], 12, 6, &star(tm1));
            put(&mut g[i], 12, 9, &star(tm2));
            put(&mut g[i], 0, 12, &transpose(&star(tn1)));
            put(&mut g[i], 3, 12, &transpose(&star(tn2)));
            put(&mut g[i], 12, 12, &hh);
            let weight = -self.alpha[i];
            for c in 0..24 {
                for r in 0..12 {
                    fi[c] += weight * b[i][r][c] * s[r];
                }
            }
        }

        // Stiffness-proportional damping.
        let mut velocity = [0.; 24];
        for (n, node) in nodes.iter().enumerate() {
            velocity[6 * n..6 * n + 3].copy_from_slice(&components(node.velocity));
            velocity[6 * n + 3..6 * n + 6].copy_from_slice(&components(node.angular_velocity));
        }
        for i in 0..4 {
            let mut rate = [0.; 12];
            for (r, v) in rate.iter_mut().enumerate() {
                *v = b[i][r].iter().zip(&velocity).map(|(x, y)| x * y).sum();
            }
            let mut s = [0.; 12];
            for il in 0..self.layers.len() {
                let (z0, z1, angle) = (self.z[il], self.z[il + 1], self.layers[il].angle);
                let ls = self.layers[il]
                    .material
                    .damping_stress(&rate, z0, z1, angle);
                for (a, v) in s.iter_mut().zip(ls) {
                    *a += v;
                }
            }
            let weight = -self.alpha[i];
            for c in 0..24 {
                for r in 0..12 {
                    fi[c] += weight * b[i][r][c] * s[r];
                }
            }
        }
        if !fi.iter().all(|v| v.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        self.cache = Some(Box::new(Cache {
            t_ip: o.t_ip,
            b,
            d,
            g,
            strain,
        }));
        Ok(fi)
    }

    /// Mass matrix, with the orientations of the last [`Element::internal_forces`] call and the rotations in `nodes`.
    pub fn mass_matrix(&self, nodes: &[Node; 4]) -> Result<Matrix24, Error> {
        let cache = self.cache.as_ref().ok_or(Error::InvalidInput)?;
        let mut m = [[0.; 24]; 24];
        let mass_per_area = self.density() * self.thickness;
        let t2 = self.thickness * self.thickness;
        let (lx2, ly2) = (self.len_x * self.len_x, self.len_y * self.len_y);
        for (n, node) in nodes.iter().enumerate() {
            let igp = (n + 2) % 4;
            let node_mass = self.alpha[igp] * mass_per_area;
            let ixx = (ly2 + t2) * (1. / 12.) * (1. / 4.) * node_mass;
            let iyy = (lx2 + t2) * (1. / 12.) * (1. / 4.) * node_mass;
            let izz = (lx2 + ly2) * (1. / 12.) * (1. / 4.) * node_mass;
            let rot = mul(&transpose(&node.matrix()), &cache.t_ip[igp]);
            let box_inertia = [[ixx, 0., 0.], [0., iyy, 0.], [0., 0., izz]];
            let inertia = mul(&mul(&rot, &box_inertia), &transpose(&rot));
            let off = 6 * n;
            for k in 0..3 {
                m[off + k][off + k] = node_mass;
            }
            put(&mut m, off + 3, off + 3, &inertia);
        }
        Ok(m)
    }

    /// Stiffness, damping and mass matrices of the state of the last [`Element::internal_forces`] call.
    pub fn matrices(&mut self, nodes: &[Node; 4]) -> Result<Matrices, Error> {
        let mass = self.mass_matrix(nodes)?;
        let cache = self.cache.as_ref().ok_or(Error::InvalidInput)?;
        let mut k = [[0.; 24]; 24];
        let mut r = [[0.; 24]; 24];
        for i in 0..4 {
            let mut c = [[0.; 12]; 12];
            let mut cd = [[0.; 12]; 12];
            for il in 0..self.layers.len() {
                let (z0, z1, angle) = (self.z[il], self.z[il + 1], self.layers[il].angle);
                let lc = self.layers[il].material.stiffness(z0, z1, angle);
                for (row, lrow) in c.iter_mut().zip(&lc) {
                    for (v, lv) in row.iter_mut().zip(lrow) {
                        *v += lv;
                    }
                }
                if self.layers[il].material.damping().is_some() {
                    let ld = self.layers[il].material.damping_matrix(z0, z1, angle);
                    for (row, lrow) in cd.iter_mut().zip(&ld) {
                        for (v, lv) in row.iter_mut().zip(lrow) {
                            *v += lv;
                        }
                    }
                }
            }
            let b = &cache.b[i];
            let km = linalg::transposed_product(b, &linalg::product(&c, b));
            let gd = linalg::product(&cache.g[i], &cache.d[i]);
            let kg = linalg::transposed_product(&cache.d[i], &gd);
            let rm = linalg::transposed_product(b, &linalg::product(&cd, b));
            let w = self.alpha[i];
            for row in 0..24 {
                for col in 0..24 {
                    k[row][col] += km[row][col] * w + kg[row][col] * w;
                    r[row][col] += rm[row][col] * w;
                }
            }
        }
        if !k.iter().chain(&r).flatten().all(|v| v.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        Ok(Matrices {
            stiffness: k,
            damping: r,
            mass,
        })
    }

    /// `H = Kfactor K + Rfactor R + Mfactor M` for the last evaluated state: `ComputeKRMmatricesGlobal`.
    pub fn krm(
        &mut self,
        nodes: &[Node; 4],
        k_factor: f64,
        r_factor: f64,
        m_factor: f64,
    ) -> Result<Matrix24, Error> {
        if ![k_factor, r_factor, m_factor].iter().all(|f| f.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let m = self.matrices(nodes)?;
        let mut h = [[0.; 24]; 24];
        for (i, row) in h.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = k_factor * m.stiffness[i][j]
                    + r_factor * m.damping[i][j]
                    + m_factor * m.mass[i][j];
            }
        }
        Ok(h)
    }

    /// Layer strain `{eps_u, eps_v, kur_u, kur_v}` at a Gauss point (0 to 3) in the last evaluated state, with the assumed natural strain applied.
    pub fn strain(&self, point: usize) -> Option<Strain12> {
        self.cache.as_ref()?.strain.get(point).copied()
    }
}

/// Advance a node rotation by a rotation vector in the node frame, as `ChNodeFEAxyzrot::NodeIntStateIncrement`.
pub(crate) fn advance_rotation(q: Quat, local: Vec3) -> Quat {
    q * quat_from_rotation_vector(local)
}
