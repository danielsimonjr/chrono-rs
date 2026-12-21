// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Corotating Euler–Bernoulli chains built like the straight segment
//! overload of `ChBuilderBeamEuler`. Each element measures small local
//! strains in its moving frame. Rotations of the frame can be large.
//! The tangent includes axial-force geometric stiffness.

use super::{
    chain::{self, Equation},
    Basis, Beam, Matrix12, SectionMass,
};
use crate::math::{Quat, Vec3};
use std::array::from_fn;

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
    pub reaction: Load,
}

struct Element {
    rest: [Vec3; 2],
    k: Matrix12,
    geometric: Matrix12,
    length: f64,
    mass: [f64; 6],
}
struct Response {
    // Four maps from element-local vectors into the mixed world and
    // material coordinates of the velocity unknowns.
    frames: [Quat; 4],
    internal: [Load; 2],
    tension: f64,
}

fn positive(x: f64) -> bool {
    x > 0. && x.is_normal()
}

impl Section {
    fn properties(self) -> Option<(Beam, SectionMass)> {
        if ![self.young, self.shear, self.density]
            .into_iter()
            .all(positive)
            || ![self.alpha, self.beta]
                .into_iter()
                .all(|x| x >= 0. && x.is_finite())
        {
            return None;
        }
        let (area, iy, iz, j) = match self.shape {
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
        };
        let beam = Beam {
            a: 0,
            b: 1,
            up: Vec3::Y,
            ea: area * self.young,
            gj: j * self.shear,
            eiy: iy * self.young,
            eiz: iz * self.young,
        };
        if ![beam.ea, beam.gj, beam.eiy, beam.eiz]
            .into_iter()
            .all(positive)
        {
            return None;
        }
        let mass = SectionMass {
            mass_per_length: area * self.density,
            polar_inertia_per_length: (iy + iz) * self.density,
            mass_center: [0.; 2],
            transverse_inertia_per_length: None,
        };
        Some((beam, mass))
    }
}

fn geometric(l: f64) -> Matrix12 {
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
    k
}

fn frame(x: Vec3, y: Vec3) -> Option<Quat> {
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

impl Element {
    fn new(nodes: &[State], beam: Beam, mass: SectionMass) -> Option<Self> {
        let length = (nodes[1].position - nodes[0].position).norm();
        if !positive(length) {
            return None;
        }
        let inv = nodes[0].rotation.conjugate();
        let rest = from_fn(|i| inv.rotate(nodes[i].position));
        let k = beam.stiffness(
            Basis {
                length,
                x: Vec3::X,
                y: Vec3::Y,
                z: Vec3::Z,
            },
            Default::default(),
        );
        let geometric = geometric(length);
        let m = mass.sectional_mass(AXES, length / 2.).ok()?;
        let mass = from_fn(|i| m[i][i]);
        if !mass.into_iter().all(positive)
            || !k.iter().chain(&geometric).flatten().all(|x| x.is_finite())
        {
            return None;
        }
        Some(Self {
            length,
            rest,
            k,
            geometric,
            mass,
        })
    }

    fn response(&self, nodes: &[State], section: Section) -> Option<Response> {
        let q = frame(
            nodes[1].position - nodes[0].position,
            nodes[0].rotation.rotate(Vec3::Y) + nodes[1].rotation.rotate(Vec3::Y),
        )?;
        let mut frames = [q; 4];
        let mut displacement = [Vec3::ZERO; 4];
        let mut speed = [Vec3::ZERO; 4];
        for (i, n) in nodes.iter().enumerate() {
            let delta = q.conjugate() * n.rotation;
            let (angle, axis) = delta.angle_axis()?;
            frames[2 * i + 1] = delta.conjugate();
            displacement[2 * i] = q.conjugate().rotate(n.position) - self.rest[i];
            displacement[2 * i + 1] = axis * angle;
            speed[2 * i] = q.conjugate().rotate(n.velocity);
            speed[2 * i + 1] = delta.rotate(n.spin);
        }
        let tension = -mul(&self.k[0], &displacement);
        // The simple section has zero quadratic torques, even when its
        // analytic inertial damping matrix contributes to the tangent.
        let component = |i: usize| {
            -mul(&self.k[i], &displacement)
                - section.beta * mul(&self.k[i], &speed)
                - section.alpha * self.mass[i % 6] * speed[i / 3][i % 3]
        };
        let field = |i: usize| {
            frames[i].rotate(Vec3::new(
                component(3 * i),
                component(3 * i + 1),
                component(3 * i + 2),
            ))
        };
        let internal = from_fn(|i| Load {
            force: field(i * 2),
            torque: field(i * 2 + 1),
        });
        if !tension.is_finite() || !internal.iter().all(Load::finite) {
            return None;
        }
        Some(Response {
            frames,
            internal,
            tension,
        })
    }

    fn equation(
        &self,
        nodes: &[State],
        r: &Response,
        motion: &Motion,
        dt: f64,
        g: Vec3,
    ) -> Option<Equation> {
        let s = motion.section;
        let mut tangent = [[0.; 12]; 12];
        // C H C^T with three by three rotation blocks. Apply C^T to
        // each column, then rotate the four resulting vectors with C.
        for j in 0..12 {
            let col = r.frames[j / 3].conjugate().rotate(AXES[j % 3]);
            let component = |i: usize| {
                (0..3)
                    .map(|a| {
                        let b = 3 * (j / 3) + a;
                        col[a]
                            * (self.k[i][b] * (dt * dt + dt * s.beta)
                                + self.geometric[i][b] * r.tension * dt * dt)
                    })
                    .sum()
            };
            for (k, q) in r.frames.iter().enumerate() {
                let v = q.rotate(Vec3::new(
                    component(3 * k),
                    component(3 * k + 1),
                    component(3 * k + 2),
                ));
                for a in 0..3 {
                    tangent[3 * k + a][j] = v[a];
                }
            }
            tangent[j][j] += self.mass[j % 6] * (1. + dt * s.alpha);
        }
        let mut rhs = [Vec3::ZERO; 4];
        // Chrono's KRi_loc is accumulated over both ends: the second
        // diagonal block includes the first node's Ri as well.
        let mut ri = [[0.; 3]; 3];
        for (i, n) in nodes.iter().enumerate() {
            let inertia = motion.mass.inertia(n.spin, Vec3::ZERO, Vec3::ZERO).ok()?;
            for a in 0..3 {
                for b in 0..3 {
                    ri[a][b] += 0.5 * self.length * dt * inertia.damping[a + 3][b + 3];
                    tangent[6 * i + a + 3][6 * i + b + 3] += ri[a][b];
                }
                rhs[i * 2][a] =
                    self.mass[a] * (n.velocity[a] + dt * g[a]) + dt * r.internal[i].force[a];
                rhs[i * 2 + 1][a] = self.mass[a + 3] * n.spin[a] + dt * r.internal[i].torque[a];
            }
        }
        Some(Equation { tangent, rhs })
    }
}

/// Uniform prismatic chain with independently clamped or free nodes.
pub struct Motion {
    nodes: Vec<State>,
    elements: Vec<Element>,
    responses: Vec<Response>,
    section: Section,
    mass: SectionMass,
    active: Vec<Option<usize>>,
    dofs: usize,
    time: f64,
}

impl Motion {
    pub const MAX_NODES: usize = 512;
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
        if !(1..Self::MAX_NODES).contains(&elements) || fixed.len() > elements + 1 {
            return None;
        }
        let rotation = frame(end - start, up)?;
        let (beam, mass) = section.properties()?;
        let nodes: Vec<_> = (0..=elements)
            .map(|i| State {
                position: start + (end - start) * (i as f64 / elements as f64),
                rotation,
                velocity: Vec3::ZERO,
                spin: Vec3::ZERO,
                reaction: Load::default(),
            })
            .collect();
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
        let elements: Vec<_> = nodes
            .windows(2)
            .map(|p| Element::new(p, beam, mass))
            .collect::<Option<_>>()?;
        let responses = elements
            .iter()
            .zip(nodes.windows(2))
            .map(|(e, p)| e.response(p, section))
            .collect::<Option<_>>()?;
        Some(Self {
            nodes,
            elements,
            responses,
            section,
            mass,
            active,
            dofs,
            time: 0.,
        })
    }
    pub fn time(&self) -> f64 {
        self.time
    }
    pub fn nodes(&self) -> &[State] {
        &self.nodes
    }
    /// Elastic plus Rayleigh loads on each element's two nodes, in chain order.
    pub fn internal_forces(&self) -> impl Iterator<Item = [Load; 2]> + '_ {
        self.responses.iter().map(|r| r.internal)
    }

    /// One linearized implicit Euler step. Provide no loads or one per node.
    /// Reject degenerate frames and failed solves without altering state.
    pub fn step(&mut self, dt: f64, gravity: Vec3, loads: &[Load]) -> Option<()> {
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
        let mut rhs = vec![Vec3::ZERO; 2 * self.nodes.len()];
        for (i, load) in loads.iter().enumerate() {
            rhs[2 * i] = load.force * dt;
            rhs[2 * i + 1] = load.torque * dt;
        }
        let equations = self
            .elements
            .iter()
            .zip(&self.responses)
            .zip(self.nodes.windows(2))
            .map(|((e, r), p)| e.equation(p, r, self, dt, gravity));
        let v = chain::solve(&self.active, self.dofs, &mut rhs, equations)?;
        let mut next = self.nodes.clone();
        for (i, n) in next.iter_mut().enumerate() {
            if let Some(k) = self.active[i] {
                n.velocity = Vec3::new(v[k], v[k + 1], v[k + 2]);
                n.spin = Vec3::new(v[k + 3], v[k + 4], v[k + 5]);
                n.position += dt * n.velocity;
                n.rotation = (n.rotation * Quat::from_rotation_vector(dt * n.spin)?).normalized();
                if !n.position.is_finite() {
                    return None;
                }
            } else {
                n.reaction = Load {
                    force: -rhs[2 * i] / dt,
                    torque: -rhs[2 * i + 1] / dt,
                };
                if !n.reaction.finite() {
                    return None;
                }
            }
        }
        self.responses = self
            .elements
            .iter()
            .zip(next.windows(2))
            .map(|(e, p)| e.response(p, self.section))
            .collect::<Option<_>>()?;
        self.nodes = next;
        self.time = time;
        Some(())
    }
}
