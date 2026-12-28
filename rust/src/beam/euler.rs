// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Corotating Euler–Bernoulli chains and frames assembled like
//! `ChBuilderBeamEuler`. Each element measures small local
//! strains in its moving frame. Rotations of the frame can be large.
//! By default the tangent includes axial-force geometric stiffness.

use super::{
    chain::{self, Equation},
    Basis, Beam, InertiaOptions, Matrix12, Section as Placement, SectionMass,
};
use crate::{
    fea::node_load::{NodeBushing, NodeBushingEvaluation, NodeBushingLaw, Partner},
    math::{Frame, Quat, Vec3},
};
use std::array::from_fn;

mod hinge;
pub use hinge::{
    Hinge, HingeEnd, HingeSpring, HingeSpringJacobians, HingeSpringState, HingeState, OffsetHinge,
};
mod mesh_beam;
pub use mesh_beam::EulerBeam;
mod member;
mod recovery;
mod simple;
pub use recovery::Station;
pub use simple::SimpleSection;

const AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];

#[derive(Clone, Copy, Debug)]
pub enum Shape {
    Circular { diameter: f64 },
    Rectangular { width_y: f64, width_z: f64 },
}

/// Centered, uniform `ChBeamSectionEulerSimple`. Rayleigh coefficients
/// alpha and beta multiply the mass and elastic stiffness respectively.
#[derive(Clone, Copy, Debug)]
pub struct Section {
    pub shape: Shape,
    pub density: f64,
    pub young: f64,
    pub shear: f64,
    pub alpha: f64,
    pub beta: f64,
}

/// Direct rigidities and inertia for `ChBeamSectionEulerAdvancedGeneric`.
/// The polar moment in `mass` is per unit length about the mass center.
/// For Rayleigh beams provide the transverse inertias in mass-centered
/// axes with `Jyy + Jzz = Jxx`. These correspond to
/// `ChBeamSectionRayleighAdvancedGeneric`.
#[derive(Clone, Copy, Debug)]
pub struct GenericSection {
    pub ea: f64,
    pub gj: f64,
    pub eiy: f64,
    pub eiz: f64,
    pub placement: Placement,
    pub mass: SectionMass,
    pub alpha: f64,
    pub beta: f64,
}

impl Default for GenericSection {
    /// `ChBeamSectionEulerAdvancedGeneric()`: unit rigidities, the mass of [`SectionMass::default`] and the stiffness
    /// damping 0.01.
    fn default() -> Self {
        Self {
            ea: 1.,
            gj: 1.,
            eiy: 1.,
            eiz: 1.,
            placement: Placement::default(),
            mass: SectionMass::default(),
            alpha: 0.,
            beta: 0.01,
        }
    }
}

impl GenericSection {
    /// `ChBeamSectionRayleighAdvancedGeneric()`: [`Self::default`] with Jyy = Jzz = 0.5 kg m.
    pub fn rayleigh() -> Self {
        Self {
            mass: SectionMass {
                transverse_inertia_per_length: Some([0.5, 0.5, 0.]),
                ..SectionMass::default()
            },
            ..Self::default()
        }
    }
}

/// World force and node-local torque, as in `ChNodeFEAxyzrot`.
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Load {
    pub force: Vec3,
    pub torque: Vec3,
}

impl Load {
    fn finite(&self) -> bool {
        self.force.is_finite() && self.torque.is_finite()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    pub position: Vec3,
    /// Local material frame relative to world.
    pub rotation: Quat,
    pub velocity: Vec3,
    /// Local angular velocity.
    pub spin: Vec3,
    /// Clamp load from the last implicit step. Zero at free nodes.
    /// The torque uses the incoming local axes of the step.
    pub reaction: Load,
}

/// Prescribed end-step velocity of a clamped node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Support {
    pub node: usize,
    /// World linear velocity.
    pub velocity: Vec3,
    /// Angular velocity in the incoming node frame.
    pub spin: Vec3,
}

impl State {
    /// Rate of work done by the moving clamp on this node, using the
    /// reaction and velocities from the most recent velocity solve.
    pub fn support_power(&self) -> f64 {
        self.reaction.force.dot(self.velocity) + self.reaction.torque.dot(self.spin)
    }
}

/// One member with an independent section, sharing all six velocity
/// components at each indexed joint.
#[derive(Clone, Copy, Debug)]
pub struct Member {
    pub nodes: [usize; 2],
    /// Defines the element reference Y axis projected normal to its chord.
    pub up: Vec3,
    pub section: MemberSection,
}

#[derive(Clone, Copy, Debug)]
pub enum MemberSection {
    Homogeneous(Section, Placement),
    /// `ChBeamSectionEulerSimple` or `ChBeamSectionRayleighSimple` with its own area and moments.
    Simple(SimpleSection, Placement),
    Generic(GenericSection),
}

/// End rotations relative to the builder frame, setup axes from the
/// original nodal Y directions, and the element axes computed from the nodes
/// (`GetAbsoluteRotation`), also under an imposed rotation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MemberFrames {
    pub ends: [Quat; 2],
    pub reference: Quat,
    pub current: Quat,
}

/// The matrices of one member in world axes, as [`Motion::member_operators`] gives them.
#[derive(Clone, Copy, Debug)]
pub struct MemberOperators {
    /// Tangent stiffness, end a then end b, each translation then rotation.
    pub stiffness: Matrix12,
    /// Lumped mass in the same order.
    pub mass: Matrix12,
    /// Internal loads on the ends; forces in world axes, torques in node axes.
    pub internal: [Load; 2],
    /// `GetRefRotation`: the element axes at the assembly.
    pub reference: Quat,
}

/// Per-member controls from `ChElementBeamEuler`. The default follows
/// the rotating element frame and uses the analytical tangent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MemberOptions {
    /// Set false to measure displacement in the initial element axes.
    pub corotate: bool,
    /// Include the axial-force correction in the analytical tangent.
    pub geometric_stiffness: bool,
    /// Copy the analytical elastic block's lower triangle to the upper
    /// before adding inertial terms, which may still be nonsymmetric.
    pub symmetric_stiffness: bool,
    /// Forward difference of internal forces. Overrides both analytical
    /// stiffness switches. More expensive than the default.
    pub numerical_tangent: bool,
    /// The switches of the inertial tangents, which C++ keeps in the section.
    /// [`Self::numerical_tangent`] uses none of them.
    pub inertia: InertiaOptions,
}

impl Default for MemberOptions {
    fn default() -> Self {
        Self {
            corotate: true,
            geometric_stiffness: true,
            symmetric_stiffness: false,
            numerical_tangent: false,
            inertia: InertiaOptions::default(),
        }
    }
}

/// Factors of the stiffness, damping and mass matrices in the sum that `ComputeKRMmatricesGlobal` returns.
#[derive(Clone, Copy)]
struct Factors {
    k: f64,
    r: f64,
    m: f64,
    /// The step of [`Motion`], whose sums keep the order of `dt (R + dt K)`.
    dt: Option<f64>,
}

impl Factors {
    /// `M + dt R + dt² K`.
    fn step(dt: f64) -> Self {
        Self {
            k: dt * dt,
            r: dt,
            m: 1.,
            dt: Some(dt),
        }
    }
}

#[derive(Clone, Debug)]
struct Element {
    options: MemberOptions,
    // The rotation of `Motion::set_imposed_rotation` and the axes it
    // turns: those of the last state before it was imposed.
    imposed: Option<[Quat; 2]>,
    ids: [usize; 2],
    ends: [Quat; 2],
    reference: Quat,
    section: GenericSection,
    rest: [Vec3; 2],
    reference_length: f64,
    preload_extension: f64,
    k: Matrix12,
    geometric: Matrix12,
    length: f64,
    mass: [[f64; 6]; 6],
}
#[derive(Clone, Debug)]
struct Response {
    // Four maps from element-local vectors into the mixed world and
    // material coordinates of the velocity unknowns.
    frames: [Quat; 4],
    displacement: [Vec3; 4],
    internal: [Load; 2],
    tension: f64,
    // Axes computed from the nodes. They differ from `frames[0]` only
    // under an imposed rotation.
    nodal: Quat,
}

fn positive(x: f64) -> bool {
    x > 0. && x.is_normal()
}

impl Shape {
    /// Area, principal second moments and torsion constant.
    pub(super) fn moments(self) -> Option<(f64, f64, f64, f64)> {
        Some(match self {
            Shape::Circular { diameter } if positive(diameter) => {
                let r = diameter / 2.;
                let i = std::f64::consts::FRAC_PI_4 * r.powi(4);
                (std::f64::consts::PI * r * r, i, i, 2. * i)
            }
            Shape::Rectangular {
                width_y: y,
                width_z: z,
            } if positive(y) && positive(z) => {
                let (b, t) = (y.max(z), y.min(z));
                let r = t / b;
                // Roark's rectangular torsion constant.
                let j = b * t.powi(3) * (1. / 3. - 0.210 * r * (1. - r.powi(4) / 12.));
                (y * z, y * z.powi(3) / 12., z * y.powi(3) / 12., j)
            }
            _ => return None,
        })
    }
}

impl Section {
    fn properties(self, placement: Placement) -> Option<GenericSection> {
        SimpleSection::uniform(self)?.generic(placement)
    }
}

pub(super) fn geometric(l: f64, [sy, sz]: [f64; 2]) -> Matrix12 {
    // ChElementBeamEuler::ComputeGeometricStiffnessMatrix per unit
    // tension. The two bending planes use opposite rotation signs.
    let mut k = [[0.; 12]; 12];
    for (indices, s) in [([1, 5, 7, 11], 1.), ([2, 4, 8, 10], -1.)] {
        let (a, b, c, d) = (6. / (5. * l), s / 10., 2. * l / 15., -l / 30.);
        let plane = [[a, b, -a, b], [b, c, -b, d], [-a, -b, a, -b], [b, d, -b, c]];
        for (i, r) in indices.into_iter().enumerate() {
            for (j, col) in indices.into_iter().enumerate() {
                k[r][col] = plane[i][j];
            }
        }
    }
    // The transverse planes have equal coefficients. A section twist
    // leaves Kg unchanged and the axial rows are zero. Apply the shear
    // center transform on both sides, including its torsional diagonal.
    #[allow(clippy::needless_range_loop)] // Column index shared by several rows.
    for j in 0..12 {
        for i in [0, 6] {
            k[i + 3][j] += sy * k[i + 2][j] - sz * k[i + 1][j];
        }
    }
    for row in &mut k {
        for i in [0, 6] {
            row[i + 3] += sy * row[i + 2] - sz * row[i + 1];
        }
    }
    k
}

pub(super) fn frame(x: Vec3, y: Vec3) -> Option<Quat> {
    if !x.norm_squared().is_normal()
        || !y.norm_squared().is_normal()
        || x.normalized().cross(y.normalized()).norm() < 1e-12
    {
        return None;
    }
    let [x, y, z] = x.direction_axes_as_x(Some(y))?;
    Some(Quat::from_axes(x, y, z))
}

fn mul(row: &[f64; 12], x: &[Vec3; 4]) -> f64 {
    row.iter()
        .enumerate()
        .map(|(i, k)| k * x[i / 3][i % 3])
        .sum()
}

// Element matrices that depend on the section and the rest length only.
struct Operators {
    k: Matrix12,
    geometric: Matrix12,
    mass: [[f64; 6]; 6],
}

impl Operators {
    fn new(section: &GenericSection, length: f64) -> Option<Self> {
        let beam = Beam {
            a: 0,
            b: 1,
            up: Vec3::Y,
            ea: section.ea,
            gj: section.gj,
            eiy: section.eiy,
            eiz: section.eiz,
        };
        let k = beam.stiffness(
            Basis {
                length,
                x: Vec3::X,
                y: Vec3::Y,
                z: Vec3::Z,
            },
            section.placement,
        );
        let geometric = geometric(length, section.placement.shear_center);
        let mass = section.mass.sectional_mass(AXES, length / 2.).ok()?;
        // The transverse moments are zero without the artificial inertia.
        ((0..6).all(|i| positive(mass[i][i]) || (i > 3 && mass[i][i] == 0.))
            && (0..12).all(|i| positive(k[i][i]))
            && k.iter().chain(&geometric).flatten().all(|x| x.is_finite()))
        .then_some(Self { k, geometric, mass })
    }
}

impl Element {
    fn new(all: &[State], member: Member, chain: bool) -> Option<Self> {
        let ids = member.nodes;
        let nodes = [*all.get(ids[0])?, *all.get(ids[1])?];
        let section = match member.section {
            MemberSection::Homogeneous(s, p) => s.properties(p)?,
            MemberSection::Simple(s, p) => s.generic(p)?,
            MemberSection::Generic(s) => s,
        };
        let p = section.placement;
        if ![section.ea, section.eiy, section.eiz, section.gj]
            .into_iter()
            .all(positive)
            || ![section.alpha, section.beta]
                .into_iter()
                .all(|x| x >= 0. && x.is_finite())
            || !p.rotation.is_finite()
            || !p
                .centroid
                .into_iter()
                .chain(p.shear_center)
                .all(f64::is_finite)
        {
            return None;
        }
        let length = (nodes[1].position - nodes[0].position).norm();
        if !positive(length) {
            return None;
        }
        // ChBuilderBeamEuler's two-existing-nodes overload defines the
        // end offsets using the supplied up vector. SetupInitial instead
        // averages the original nodal Y axes for the reference translation.
        let (reference, ends) = if chain {
            (nodes[0].rotation, [Quat::IDENTITY; 2])
        } else {
            let chord = nodes[1].position - nodes[0].position;
            let builder = frame(chord, member.up)?;
            let mean = nodes[0].rotation.rotate(Vec3::Y) + nodes[1].rotation.rotate(Vec3::Y);
            if !mean.norm_squared().is_normal() {
                return None;
            }
            // A member along global Y between two identity nodal frames
            // has a valid builder up vector but its setup hint is parallel.
            // Use Chrono's direction-axis fallback for that hint.
            let [x, y, z] = chord.direction_axes_as_x(Some(mean.normalized()))?;
            let reference = Quat::from_axes(x, y, z);
            (
                reference,
                nodes.map(|node| builder.conjugate() * node.rotation),
            )
        };
        let inv = reference.conjugate();
        let rest = from_fn(|i| inv.rotate(nodes[i].position));
        let Operators { k, geometric, mass } = Operators::new(&section, length)?;
        Some(Self {
            options: MemberOptions::default(),
            imposed: None,
            ids,
            ends,
            reference,
            section,
            length,
            rest,
            reference_length: length,
            preload_extension: 0.,
            k,
            geometric,
            mass,
        })
    }

    fn response(&self, all: &[State]) -> Option<Response> {
        let nodes = self.ids.map(|id| all[id]);
        let y = |i: usize| {
            nodes[i]
                .rotation
                .rotate(self.ends[i].conjugate().rotate(Vec3::Y))
        };
        let chord = nodes[1].position - nodes[0].position;
        let nodal = if self.options.corotate {
            frame(chord, y(0) + y(1))?
        } else {
            if !chord.norm_squared().is_normal() {
                return None;
            }
            self.reference
        };
        let q = self.imposed.map_or(nodal, |[turn, free]| turn * free);
        Some(Response {
            nodal,
            ..self.response_in_frame(nodes, q)?
        })
    }

    fn response_in_frame(&self, nodes: [State; 2], q: Quat) -> Option<Response> {
        let section = &self.section;
        let mut frames = [q; 4];
        let mut displacement = [Vec3::ZERO; 4];
        let mut speed = [Vec3::ZERO; 4];
        for (i, n) in nodes.iter().enumerate() {
            let delta = q.conjugate() * n.rotation;
            // Remove the end offset only for the elastic rotation. The
            // solver spin and torque remain in the actual node frame.
            let (angle, axis) = (delta * self.ends[i].conjugate()).angle_axis()?;
            frames[2 * i + 1] = delta.conjugate();
            displacement[2 * i] = q.conjugate().rotate(n.position) - self.rest[i];
            displacement[2 * i + 1] = axis * angle;
            speed[2 * i] = q.conjugate().rotate(n.velocity);
            speed[2 * i + 1] = delta.rotate(n.spin);
        }
        displacement[2].x += self.preload_extension;
        let tension = -mul(&self.k[0], &displacement);
        let component = |i: usize| {
            -mul(&self.k[i], &displacement)
                - section.beta * mul(&self.k[i], &speed)
                - section.alpha
                    * self.mass[i % 6]
                        .iter()
                        .enumerate()
                        .map(|(j, m)| m * speed[2 * (i / 6) + j / 3][j % 3])
                        .sum::<f64>()
        };
        let field = |i: usize| {
            frames[i].rotate(Vec3::new(
                component(3 * i),
                component(3 * i + 1),
                component(3 * i + 2),
            ))
        };
        let mut internal = from_fn(|i| Load {
            force: field(i * 2),
            torque: field(i * 2 + 1),
        });
        for (load, n) in internal.iter_mut().zip(nodes) {
            let q = section
                .mass
                .inertia(n.spin, Vec3::ZERO, Vec3::ZERO)
                .ok()?
                .quadratic;
            load.force -= n.rotation.rotate(q.force) * (0.5 * self.length);
            load.torque -= q.torque * (0.5 * self.length);
        }
        if !tension.is_finite() || !internal.iter().all(Load::finite) {
            return None;
        }
        Some(Response {
            frames,
            displacement,
            internal,
            tension,
            nodal: q,
        })
    }

    /// `C (elastic K + geometric P Kg) C^T` with the rotations `frames` of the four vectors of the ends.
    fn rotated_stiffness(
        &self,
        frames: &[Quat; 4],
        tension: f64,
        elastic: f64,
        geometric: f64,
        preload: Option<&Matrix12>,
    ) -> Matrix12 {
        let mut out = [[0.; 12]; 12];
        // C H C^T with three by three rotation blocks. Apply C^T to
        // each column, then rotate the four resulting vectors with C.
        for j in 0..12 {
            let col = frames[j / 3].conjugate().rotate(AXES[j % 3]);
            let component = |i: usize| {
                (0..3)
                    .map(|a| {
                        let b = 3 * (j / 3) + a;
                        let correction = match preload {
                            Some(k) => k[i][b] - self.k[i][b],
                            None => self.geometric[i][b] * tension,
                        };
                        col[a] * (self.k[i][b] * elastic + correction * geometric)
                    })
                    .sum()
            };
            for (k, q) in frames.iter().enumerate() {
                let v = q.rotate(Vec3::new(
                    component(3 * k),
                    component(3 * k + 1),
                    component(3 * k + 2),
                ));
                for a in 0..3 {
                    out[3 * k + a][j] = v[a];
                }
            }
        }
        out
    }

    /// Derivative of the elastic end loads under an explicit rest-length override.
    /// Apply frame and moment-arm changes before rotating the local tangent back to the nodes.
    fn preloaded_tangent(&self, r: &Response) -> Option<Matrix12> {
        if self.preload_extension == 0. || !self.options.geometric_stiffness {
            return None;
        }
        let d = &r.displacement;
        let chord = self.rest[1] - self.rest[0] + d[2] - d[0] - self.preload_extension * Vec3::X;
        let y = [0, 1].map(|i| {
            let local_y = self.ends[i].conjugate().rotate(Vec3::Y);
            r.frames[2 * i + 1].conjugate().rotate(local_y)
        });
        let sum = y[0] + y[1];
        let loads: [Vec3; 4] = from_fn(|i| {
            let component = |j| mul(&self.k[3 * i + j], d);
            Vec3::new(component(0), component(1), component(2))
        });
        let mut k = [[0.; 12]; 12];
        for j in 0..12 {
            let axis = AXES[j % 3];
            let mut spin = [Vec3::ZERO; 2];
            let mut translation = Vec3::ZERO;
            if j % 6 < 3 {
                translation = if j < 6 { -axis } else { axis };
            } else {
                spin[j / 6] = axis;
            }
            let mut omega = Vec3::ZERO;
            if self.options.corotate && self.imposed.is_none() {
                // X follows the chord. The projected sum of nodal Y axes has zero local Z.
                let change = spin[0].cross(y[0]) + spin[1].cross(y[1]);
                omega.y = -translation.z / chord.x;
                omega.z = translation.y / chord.x;
                if sum.y.abs() > 1e-12 {
                    omega.x = (change.z + omega.y * sum.x) / sum.y;
                }
            }
            let mut delta = [Vec3::ZERO; 4];
            delta[2] = translation - omega.cross(chord);
            for (i, rate) in spin.iter().enumerate() {
                // Inverse left Jacobian of SO(3).
                let theta = d[2 * i + 1];
                let angle = theta.norm();
                let a = if angle < 1e-4 {
                    1. / 12. + angle * angle / 720.
                } else {
                    (1. - 0.5 * angle / (0.5 * angle).tan()) / (angle * angle)
                };
                let relative = *rate - omega;
                let cross = theta.cross(relative);
                delta[2 * i + 1] = relative - 0.5 * cross + a * theta.cross(cross);
            }
            for (i, row) in k.iter_mut().enumerate() {
                let turn = if i % 6 < 3 {
                    omega
                } else {
                    omega - spin[i / 6]
                };
                row[j] = mul(&self.k[i], &delta) + turn.cross(loads[i / 3])[i % 3];
            }
        }
        Some(k)
    }

    fn analytic_tangent(&self, r: &Response, f: Factors) -> Matrix12 {
        let tension = if self.options.geometric_stiffness {
            r.tension
        } else {
            0.
        };
        let mut tangent = self.rotated_stiffness(
            &r.frames,
            tension,
            f.k + f.r * self.section.beta,
            f.k,
            self.preloaded_tangent(r).as_ref(),
        );
        if self.options.symmetric_stiffness {
            #[allow(clippy::needless_range_loop)] // Column index shared by several rows.
            for i in 0..12 {
                for j in i + 1..12 {
                    tangent[i][j] = tangent[j][i];
                }
            }
        }
        tangent
    }

    fn numerical_tangent(&self, nodes: &[State], r: &Response, f: Factors) -> Option<Matrix12> {
        // ComputeKRMmatricesGlobal perturbs the nodal state without
        // calling UpdateRotation. Keep the incoming element axes fixed
        // for all 24 probes, including rotational perturbations.
        let ends = self.ids.map(|id| nodes[id]);
        let mut tangent = [[0.; 12]; 12];
        for j in 0..12 {
            let angular = j % 6 >= 3;
            let h = if angular { 1e-3 } else { 1e-5 };
            let delta = AXES[j % 3] * h;
            for (velocity, factor) in [(false, f.k), (true, f.r)] {
                let mut probe = ends;
                let node = &mut probe[j / 6];
                match (velocity, angular) {
                    (false, false) => node.position += delta,
                    (false, true) => {
                        // SetRot leaves q_dt unchanged. GetAngVelLocal
                        // then returns 2*vec((q*dq)^* q_dt).
                        let dq = Quat::from_rotation_vector(delta)?;
                        node.rotation = node.rotation * dq;
                        node.spin = dq.w * node.spin - dq.vector().cross(node.spin);
                    }
                    (true, false) => node.velocity += delta,
                    (true, true) => node.spin += delta,
                }
                let sample = self.response_in_frame(probe, r.frames[0])?;
                for (i, end) in sample.internal.iter().enumerate() {
                    let df = r.internal[i].force - end.force;
                    let dm = r.internal[i].torque - end.torque;
                    for axis in 0..3 {
                        tangent[i * 6 + axis][j] += df[axis] / h * factor;
                        tangent[i * 6 + 3 + axis][j] += dm[axis] / h * factor;
                    }
                }
            }
        }
        Some(tangent)
    }

    /// The sum `f.k K + f.r R + f.m M` of `ComputeKRMmatricesGlobal`, and the mass matrix of each end in the mixed
    /// coordinates of the velocities. `accel` holds the world acceleration and the local angular acceleration of the
    /// nodes.
    fn matrices(
        &self,
        nodes: &[State],
        r: &Response,
        accel: &[(Vec3, Vec3)],
        f: Factors,
    ) -> Option<(Matrix12, [[[f64; 6]; 6]; 2])> {
        let s = &self.section;
        let mut tangent = if self.options.numerical_tangent {
            self.numerical_tangent(nodes, r, f)?
        } else {
            self.analytic_tangent(r, f)
        };
        let mut masses = [self.mass; 2];
        // Chrono accumulates the inertial tangents over both ends, so
        // the second diagonal block includes the first node's terms.
        let mut kr = [[0.; 3]; 6];
        for (i, (id, mass)) in self.ids.into_iter().zip(&mut masses).enumerate() {
            let n = &nodes[id];
            let k = 6 * i;
            // Numerical differentiation already includes the velocity
            // dependence of the quadratic forces.
            if !self.options.numerical_tangent {
                let (linear, angular) = accel[id];
                let inertia = s
                    .mass
                    .inertia_with(
                        n.spin,
                        angular,
                        n.rotation.conjugate().rotate(linear),
                        self.options.inertia,
                    )
                    .ok()?;
                for (a, row) in kr.iter_mut().enumerate() {
                    for (b, entry) in row.iter_mut().enumerate() {
                        let (d, k) = (inertia.damping[a][3 + b], inertia.stiffness[a][3 + b]);
                        *entry += match f.dt {
                            Some(dt) => 0.5 * self.length * dt * (d + dt * k),
                            None => 0.5 * self.length * (f.r * d + f.k * k),
                        };
                    }
                }
            }
            // Only translations are world vectors. Rotate the mass coupling
            // into the mixed frame and retain the transpose in the lower block.
            for b in 0..3 {
                let rotate =
                    |m: &[[f64; 3]; 6]| n.rotation.rotate(Vec3::new(m[0][b], m[1][b], m[2][b]));
                let translation = rotate(&kr);
                let m =
                    n.rotation
                        .rotate(Vec3::new(mass[0][b + 3], mass[1][b + 3], mass[2][b + 3]));
                for a in 0..3 {
                    mass[a][3 + b] = m[a];
                    mass[3 + b][a] = m[a];
                    tangent[k + a][k + 3 + b] += translation[a];
                    tangent[k + 3 + a][k + 3 + b] += kr[a + 3][b];
                }
            }
            for (a, row) in mass.iter().enumerate() {
                for (b, m) in row.iter().enumerate() {
                    // Chrono adds the alpha mass term in both modes,
                    // even though the numerical probe sees it in Fi.
                    tangent[k + a][k + b] += m * (f.m + f.r * s.alpha);
                }
            }
        }
        Some((tangent, masses))
    }

    fn equation(
        &self,
        nodes: &[State],
        r: &Response,
        accel: &[(Vec3, Vec3)],
        dt: f64,
        g: Vec3,
    ) -> Option<Equation> {
        let (tangent, masses) = self.matrices(nodes, r, accel, Factors::step(dt))?;
        let mut rhs = [Vec3::ZERO; 4];
        for (i, (id, mass)) in self.ids.into_iter().zip(&masses).enumerate() {
            let n = &nodes[id];
            let velocity = [n.velocity + dt * g, n.spin];
            let loads = [r.internal[i].force, r.internal[i].torque];
            for (a, row) in mass.iter().enumerate() {
                let mut momentum = 0.;
                for (b, m) in row.iter().enumerate() {
                    momentum += m * velocity[b / 3][b % 3];
                }
                rhs[2 * i + a / 3][a % 3] = momentum + dt * loads[a / 3][a % 3];
            }
        }
        Some(Equation { tangent, rhs })
    }
}

/// Beam assembly with independently clamped or free nodes.
pub struct Motion {
    nodes: Vec<State>,
    elements: Vec<Element>,
    responses: Vec<Response>,
    accel: Vec<(Vec3, Vec3)>,
    active: Vec<Option<usize>>,
    dofs: usize,
    hinges: Vec<hinge::Joint>,
    bushings: Vec<NodeBushingEntry>,
    time: f64,
}

/// A bushing of ChLoadsNodeXYZRot.h between two nodes of a [`Motion`], in the role of a `ChLoadContainer`.
#[derive(Clone, Debug)]
struct NodeBushingEntry {
    nodes: [usize; 2],
    bushing: NodeBushing,
}

impl Motion {
    /// Add a bushing of ChLoadsNodeXYZRot.h (`ChLoadNodeXYZRotNodeXYZRot*`) between nodes `a` and `b`, as a stiff
    /// load in a `ChLoadContainer`: each step adds its generalized force and its finite-difference stiffness and
    /// damping (see [`NodeBushing`]). `frame` is the world application frame, stored in the axes of both nodes at
    /// their current poses. Returns the index of the bushing, or `None` for unknown or equal nodes, more than
    /// [`Self::MAX_MEMBERS`] bushings or a law that [`NodeBushing::new`] rejects; the motion is then unchanged.
    /// A plastic history moves once per step, at the state at the start of the step; the compiled class moves it in
    /// each of the 24 perturbed `ComputeQ` calls of its Jacobian too.
    pub fn add_node_bushing(
        &mut self,
        a: usize,
        b: usize,
        law: NodeBushingLaw,
        frame: Frame,
    ) -> Option<usize> {
        if a == b || self.bushings.len() >= Self::MAX_MEMBERS {
            return None;
        }
        let (na, nb) = (self.nodes.get(a)?, self.nodes.get(b)?);
        let bushing = NodeBushing::new(law, frame, na, Partner::Node(nb))?;
        self.bushings.push(NodeBushingEntry {
            nodes: [a, b],
            bushing,
        });
        Some(self.bushings.len() - 1)
    }

    /// The bushing `index` with its plastic history.
    pub fn node_bushing(&self, index: usize) -> Option<&NodeBushing> {
        Some(&self.bushings.get(index)?.bushing)
    }

    /// `GetForce`, `GetTorque`, `Q` and the absolute frames of bushing `index` at the current node states.
    pub fn node_bushing_response(&self, index: usize) -> Option<NodeBushingEvaluation> {
        let e = self.bushings.get(index)?;
        let [a, b] = e.nodes;
        e.bushing
            .response(&self.nodes[a], Partner::Node(&self.nodes[b]))
    }

    pub const MAX_NODES: usize = 512;
    pub const MAX_MEMBERS: usize = 2048;

    /// Build one element per member with the two-existing-nodes overload
    /// of `ChBuilderBeamEuler`. Every node must belong to at least one
    /// member. Supply an up direction independent of the chord. Opposing
    /// initial nodal Y directions are rejected because they have no mean.
    pub fn assemble(nodes: &[Frame], members: &[Member], fixed: &[usize]) -> Option<Self> {
        if !(2..=Self::MAX_NODES).contains(&nodes.len())
            || !(1..=Self::MAX_MEMBERS).contains(&members.len())
            || fixed.len() > nodes.len()
        {
            return None;
        }
        let states = nodes
            .iter()
            .map(|n| {
                if !n.position.is_finite()
                    || !n.rotation.is_finite()
                    || (n.rotation.norm() - 1.).abs() > 1e-10
                {
                    return None;
                }
                Some(State {
                    position: n.position,
                    rotation: n.rotation.normalized(),
                    velocity: Vec3::ZERO,
                    spin: Vec3::ZERO,
                    reaction: Load::default(),
                })
            })
            .collect::<Option<Vec<_>>>()?;
        Self::from_members(states, members.iter().copied(), fixed, false)
    }

    pub fn member_frames(&self, element: usize) -> Option<MemberFrames> {
        let e = self.elements.get(element)?;
        Some(MemberFrames {
            ends: e.ends,
            reference: e.reference,
            current: self.responses[element].nodal,
        })
    }

    pub fn member_options(&self, element: usize) -> Option<MemberOptions> {
        Some(self.elements.get(element)?.options)
    }

    /// Replace one member's controls and refresh its frame and internal
    /// loads at the current state. Leaves the most recent clamp reactions
    /// unchanged. A failed frame update preserves the previous settings.
    pub fn set_member_options(&mut self, element: usize, options: MemberOptions) -> bool {
        let Some(e) = self.elements.get_mut(element) else {
            return false;
        };
        let old = std::mem::replace(&mut e.options, options);
        let Some(response) = e.response(&self.nodes) else {
            e.options = old;
            return false;
        };
        self.responses[element] = response;
        true
    }

    /// Effective `M + dt R + dt² K` of one member for the next implicit
    /// step. Each node contributes world translation and local rotation,
    /// in member endpoint order, before support or hinge constraints.
    pub fn member_tangent(&self, element: usize, dt: f64) -> Option<Matrix12> {
        if !positive(dt) {
            return None;
        }
        let e = self.elements.get(element)?;
        let eq = e.equation(
            &self.nodes,
            &self.responses[element],
            &self.accel,
            dt,
            Vec3::ZERO,
        )?;
        eq.tangent
            .as_flattened()
            .iter()
            .all(|x| x.is_finite())
            .then_some(eq.tangent)
    }

    /// Stiffness, mass, internal loads and reference axes of one member at the present pose of the nodes, with the
    /// translations and the rotations of both ends in world axes (`ComputeKRMmatricesGlobal` and `GetRefRotation`,
    /// whose rotations are in node axes).
    pub fn member_operators(&self, element: usize) -> Option<MemberOperators> {
        let e = self.elements.get(element)?;
        let r = &self.responses[element];
        let mut mass = [[0.; 12]; 12];
        for (end, id) in e.ids.into_iter().enumerate() {
            let q = self.nodes[id].rotation;
            for j in 0..6 {
                let column = q.conjugate().rotate(AXES[j % 3]);
                for block in 0..2 {
                    let m = |i: usize| {
                        let row = &e.mass[3 * block + i][3 * (j / 3)..][..3];
                        Vec3::new(row[0], row[1], row[2]).dot(column)
                    };
                    let v = q.rotate(Vec3::new(m(0), m(1), m(2)));
                    for i in 0..3 {
                        mass[6 * end + 3 * block + i][6 * end + j] = v[i];
                    }
                }
            }
        }
        let axes = [r.frames[0]; 4];
        let tension = if e.options.geometric_stiffness {
            r.tension
        } else {
            0.
        };
        Some(MemberOperators {
            stiffness: e.rotated_stiffness(&axes, tension, 1., 1., e.preloaded_tangent(r).as_ref()),
            mass,
            internal: r.internal,
            reference: e.reference,
        })
    }

    pub fn member_nodes(&self, element: usize) -> Option<[usize; 2]> {
        Some(self.elements.get(element)?.ids)
    }

    pub fn member_count(&self) -> usize {
        self.elements.len()
    }

    /// Build equally spaced nodes at rest. The projection of up onto
    /// the normal plane defines local Y. Clamps use zero-based node IDs.
    pub fn new(
        start: Vec3,
        end: Vec3,
        up: Vec3,
        elements: usize,
        section: Section,
        fixed: &[usize],
    ) -> Option<Self> {
        Self::with_placement(
            start,
            end,
            up,
            elements,
            section,
            Placement::default(),
            fixed,
        )
    }

    /// `ChBeamSectionEulerAdvanced` with independent elastic and shear
    /// centers. The line of mass is still centered on the nodal line.
    pub fn with_placement(
        start: Vec3,
        end: Vec3,
        up: Vec3,
        elements: usize,
        section: Section,
        placement: Placement,
        fixed: &[usize],
    ) -> Option<Self> {
        Self::build(
            start,
            end,
            up,
            elements,
            MemberSection::Homogeneous(section, placement),
            fixed,
        )
    }

    /// Build with independent mass distribution and sectional rigidities.
    pub fn new_generic(
        start: Vec3,
        end: Vec3,
        up: Vec3,
        elements: usize,
        section: GenericSection,
        fixed: &[usize],
    ) -> Option<Self> {
        Self::build(
            start,
            end,
            up,
            elements,
            MemberSection::Generic(section),
            fixed,
        )
    }

    /// [`Self::new`] with any kind of section.
    pub fn build(
        start: Vec3,
        end: Vec3,
        up: Vec3,
        elements: usize,
        section: MemberSection,
        fixed: &[usize],
    ) -> Option<Self> {
        if !(1..Self::MAX_NODES).contains(&elements) || fixed.len() > elements + 1 {
            return None;
        }
        let rotation = frame(end - start, up)?;
        let nodes: Vec<_> = (0..=elements)
            .map(|i| State {
                position: start + (end - start) * (i as f64 / elements as f64),
                rotation,
                velocity: Vec3::ZERO,
                spin: Vec3::ZERO,
                reaction: Load::default(),
            })
            .collect();
        let members = (0..elements).map(|i| Member {
            nodes: [i, i + 1],
            up,
            section,
        });
        Self::from_members(nodes, members, fixed, true)
    }

    fn from_members(
        nodes: Vec<State>,
        members: impl Iterator<Item = Member>,
        fixed: &[usize],
        chain: bool,
    ) -> Option<Self> {
        let mut clamps = vec![false; nodes.len()];
        for &i in fixed {
            if std::mem::replace(clamps.get_mut(i)?, true) {
                return None;
            }
        }
        let mut dofs = 0;
        let active = clamps
            .into_iter()
            .map(|fixed| {
                if fixed {
                    None
                } else {
                    dofs += 6;
                    Some(dofs - 6)
                }
            })
            .collect();
        let mut used = vec![false; nodes.len()];
        let elements = members
            .map(|member| {
                let e = Element::new(&nodes, member, chain)?;
                for i in e.ids {
                    used[i] = true;
                }
                Some(e)
            })
            .collect::<Option<Vec<_>>>()?;
        if used.contains(&false) {
            return None;
        }
        let responses = elements
            .iter()
            .map(|e| e.response(&nodes))
            .collect::<Option<_>>()?;
        Some(Self {
            accel: vec![(Vec3::ZERO, Vec3::ZERO); nodes.len()],
            nodes,
            responses,
            elements,
            active,
            dofs,
            hinges: Vec::new(),
            bushings: Vec::new(),
            time: 0.,
        })
    }
    pub fn time(&self) -> f64 {
        self.time
    }
    pub fn nodes(&self) -> &[State] {
        &self.nodes
    }
    /// Elastic, damping and quadratic inertial loads on each element's two nodes, in member order.
    pub fn internal_forces(&self) -> impl Iterator<Item = [Load; 2]> + '_ {
        self.responses.iter().map(|r| r.internal)
    }

    /// One linearized implicit Euler step. Provide no loads or one per node.
    /// Reject degenerate frames and failed solves without altering state.
    pub fn step(&mut self, dt: f64, gravity: Vec3, loads: &[Load]) -> Option<()> {
        self.step_with_supports(dt, gravity, loads, &[])
    }

    /// Advance with prescribed motion at any subset of the clamped nodes.
    /// Each command applies for one step. Unlisted clamps, including on a
    /// subsequent ordinary `step`, have zero end velocity at their current
    /// pose. Incoming support momentum and damping remain in the equations.
    pub fn step_with_supports(
        &mut self,
        dt: f64,
        gravity: Vec3,
        loads: &[Load],
        supports: &[Support],
    ) -> Option<()> {
        let time = self.time + dt;
        if !positive(dt)
            || !time.is_finite()
            || time <= self.time
            || !gravity.is_finite()
            || (!loads.is_empty() && loads.len() != self.nodes.len())
            || !loads.iter().all(Load::finite)
        {
            return None;
        }
        if supports.len() > self.nodes.len() {
            return None;
        }
        let mut prescribed = Vec::new();
        if !supports.is_empty() {
            prescribed.resize(self.nodes.len(), [Vec3::ZERO; 2]);
            let mut used = [false; Self::MAX_NODES];
            for cmd in supports {
                if self.active.get(cmd.node)?.is_some()
                    || used[cmd.node]
                    || !cmd.velocity.is_finite()
                    || !cmd.spin.is_finite()
                {
                    return None;
                }
                used[cmd.node] = true;
                prescribed[cmd.node] = [cmd.velocity, cmd.spin];
            }
        }
        let mut rhs = vec![Vec3::ZERO; 2 * self.nodes.len()];
        for (i, load) in loads.iter().enumerate() {
            rhs[2 * i] = load.force * dt;
            rhs[2 * i + 1] = load.torque * dt;
        }
        for hinge in &self.hinges {
            hinge.apply_spring(&self.nodes, &mut rhs, dt)?;
        }
        let equations = self
            .elements
            .iter()
            .zip(&self.responses)
            .map(|(e, r)| (e.ids, e.equation(&self.nodes, r, &self.accel, dt, gravity)))
            .chain(
                self.hinges
                    .iter()
                    .filter_map(|h| h.spring_tangent(&self.nodes, dt)),
            );
        let mut plastic = Vec::with_capacity(self.bushings.len());
        let mut bushing_equations = Vec::with_capacity(self.bushings.len());
        for e in &self.bushings {
            let [a, b] = e.nodes;
            let (q, tangent, next) = e.bushing.step_terms(&self.nodes[a], &self.nodes[b], dt)?;
            let impulse = |k: usize| Vec3::new(q[3 * k], q[3 * k + 1], q[3 * k + 2]) * dt;
            plastic.push(next);
            bushing_equations.push((
                e.nodes,
                Some(Equation {
                    tangent,
                    rhs: from_fn(impulse),
                }),
            ));
        }
        let equations = equations.chain(bushing_equations);
        let rows = self
            .hinges
            .iter()
            .flat_map(|h| h.rows(&self.nodes, dt))
            .collect::<Vec<_>>();
        let v = chain::solve_indexed(
            &self.active,
            self.dofs,
            &mut rhs,
            &prescribed,
            &rows,
            equations,
        )?;
        let mut next = self.nodes.clone();
        for (i, n) in next.iter_mut().enumerate() {
            if let Some(k) = self.active[i] {
                n.velocity = Vec3::new(v[k], v[k + 1], v[k + 2]);
                n.spin = Vec3::new(v[k + 3], v[k + 4], v[k + 5]);
            } else {
                [n.velocity, n.spin] = prescribed.get(i).copied().unwrap_or_default();
                n.reaction = Load {
                    force: -rhs[2 * i] / dt,
                    torque: -rhs[2 * i + 1] / dt,
                };
                if !n.reaction.finite() || !n.support_power().is_finite() {
                    return None;
                }
            }
            n.position += dt * n.velocity;
            if self.active[i].is_some() || n.spin != Vec3::ZERO {
                n.rotation = (n.rotation * Quat::from_rotation_vector(dt * n.spin)?).normalized();
            }
            if !n.position.is_finite() {
                return None;
            }
        }
        let accel = next
            .iter()
            .zip(&self.nodes)
            .map(|(n, old)| ((n.velocity - old.velocity) / dt, (n.spin - old.spin) / dt))
            .collect::<Vec<_>>();
        if !accel.iter().all(|(v, w)| v.is_finite() && w.is_finite()) {
            return None;
        }
        let mut hinges = self.hinges.clone();
        for (joint, impulse) in hinges.iter_mut().zip(v[self.dofs..].as_chunks::<5>().0) {
            joint.update(&next, &accel, *impulse, dt)?;
        }
        self.responses = self
            .elements
            .iter()
            .map(|e| e.response(&next))
            .collect::<Option<_>>()?;
        self.hinges = hinges;
        for (e, p) in self.bushings.iter_mut().zip(plastic) {
            e.bushing.commit_plastic(p);
        }
        self.accel = accel;
        self.nodes = next;
        self.time = time;
        Some(())
    }
}
