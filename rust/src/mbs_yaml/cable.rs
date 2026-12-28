//! Chrono 11 YAML ANCF cables. For cables along +X, [Model::parse] solves
//! the first linearized implicit Euler gravity step in the vertical plane.
//! Translational and slope constraints are eliminated in the consistent
//! mass and tangent matrices. A dense Cholesky solve replaces MINRES.
//! Use [Model] for this initial-response query, or [Motion] to advance
//! nonlinear cable dynamics with linked rigid bodies. For full XYZ use
//! [Motion::parse_spatial], which skips the planar initial-response query.

mod motion;
use super::description::{
    Body, FeaBeamType, FeaConstraint, IntegratorType, MbsDescription, SolverType,
};
use crate::{
    dense::{Cholesky, MAX_DOF},
    math::{Quat, Vec3},
};
pub use motion::{BodyState, Motion, Reaction};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Debug)]
pub struct Cable {
    pub name: String,
    pub first_node: usize,
    pub elements: usize,
    pub diameter: f64,
    pub young: f64,
    pub density: f64,
}

#[derive(Clone, Debug)]
pub struct Node {
    pub position: Vec3,
    /// Zero-based body indices for NODE_FRAME and NODESLOPE_FRAME.
    pub position_body: Option<usize>,
    pub slope_body: Option<usize>,
    /// End-of-step vertical velocity and rate of the Z slope component.
    pub velocity_z: f64,
    pub slope_rate_z: f64,
}

#[derive(Clone, Debug)]
pub struct Support {
    pub name: String,
    pub position: Vec3,
    pub fixed: bool,
    pub mass: f64,
    pub inertia_y: f64,
    pub velocity_z: f64,
    pub omega_y: f64,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub timestep: f64,
    pub gravity_z: f64,
    pub bodies: Vec<Support>,
    pub cables: Vec<Cable>,
    /// Cable order, then local node order. In [Model::parse], initial slopes
    /// are +X and rates times the timestep give first-step displacements.
    /// For spatial profiles, [Motion::nodes] provides the full XYZ state.
    pub nodes: Vec<Node>,
}

// A support body: no rotation, no collision shape, principal moments. The planar
// profile needs the mass center at the reference point; the spatial profile moves
// the reference point to the mass center. Returns the position of the center.
fn support(b: &Body, spatial: bool) -> Option<Vec3> {
    let g = &b.geometry;
    let shapes = g.coll_spheres.len()
        + g.coll_boxes.len()
        + g.coll_cylinders.len()
        + g.coll_meshes.len()
        + g.coll_hulls.len();
    if shapes != 0
        || b.rot != Quat::IDENTITY
        || b.lin_vel != Vec3::ZERO
        || b.ang_vel != Vec3::ZERO
        || (!b.fixed
            && (b.com.rotation != Quat::IDENTITY
                || b.inertia_products != Vec3::ZERO
                || (!spatial && b.com.position != Vec3::ZERO)
                || ![
                    b.mass,
                    b.inertia_moments.x,
                    b.inertia_moments.y,
                    b.inertia_moments.z,
                ]
                .iter()
                .all(|v| *v > 0. && v.recip().is_finite())))
    {
        return None;
    }
    let p = if b.fixed {
        b.pos
    } else {
        b.pos + b.com.position
    };
    p.is_finite().then_some(p)
}

// A linearized implicit Euler step with MINRES and SMC contact.
fn settings(d: &MbsDescription) -> Option<(f64, Vec3)> {
    let (s, i, v) = (&d.sim, &d.sim.integrator, &d.sim.solver);
    let positive = |x: f64| x > 0. && x.is_normal();
    (s.contact_method == "SMC"
        && s.frame_acceleration.is_none()
        && i.kind == IntegratorType::EulerImplicitLinearized
        && v.kind == SolverType::Minres
        && v.max_iterations > 0
        && positive(v.tolerance)
        && positive(i.time_step)
        && positive(s.end_time)
        && s.end_time >= i.time_step
        && s.gravity.is_finite())
    .then_some((i.time_step, s.gravity))
}

pub(crate) struct Geometry {
    pub spatial: bool,
    pub pairs: Vec<[usize; 2]>,
    pub gravity: Vec3,
    pub inertia: Vec<Vec3>,
    pub slopes: Vec<Vec3>,
    pub axes: Vec<[Vec3; 3]>,
}

impl Model {
    /// Parse wrapper and in-memory documents, e.g. data/yaml/fea/mbs.yaml.
    /// Accepts straight, horizontal, undamped cables with centered supports
    /// on their axis. Up to 128 total nodes plus bodies. Rendering and output
    /// metadata do not affect the solve. Each YAML index starts at one.
    pub fn parse(scene: &str, catalog: &BTreeMap<&str, &str>) -> Option<Self> {
        Some(Self::read(scene, catalog, false)?.0)
    }

    pub(crate) fn read(
        scene: &str,
        catalog: &BTreeMap<&str, &str>,
        spatial: bool,
    ) -> Option<(Self, Geometry)> {
        let read = |name: &str| catalog.get(name).map(|text| (*text).to_owned());
        let exists = |name: &str| catalog.contains_key(name);
        let d = MbsDescription::load(scene, &read, ".", &exists).ok()?;
        // The silent fallbacks that the schema forbids, such as a repeated name, are refused.
        if d.notes
            .iter()
            .any(|n| super::FALLBACKS.iter().any(|f| n.contains(f)))
        {
            return None;
        }
        let (timestep, gravity) = settings(&d)?;
        if !spatial && (gravity.x != 0. || gravity.y != 0.) {
            return None;
        }
        let mut geometry = Geometry {
            spatial,
            pairs: vec![],
            gravity,
            inertia: vec![],
            slopes: vec![],
            axes: vec![],
        };
        // Only bodies, ANCF cables and their node constraints are modelled.
        if !(d.joints.is_empty()
            && d.constraints.is_empty()
            && d.tsdas.is_empty()
            && d.rsdas.is_empty()
            && d.body_loads.is_empty()
            && d.load_controllers.is_empty()
            && d.motors.is_empty())
        {
            return None;
        }
        let mut result = Self {
            name: d.name.clone(),
            timestep,
            gravity_z: gravity.z,
            bodies: vec![],
            cables: vec![],
            nodes: vec![],
        };
        let mut ids = BTreeMap::new();
        for (name, b) in &d.bodies {
            if name.is_empty() || ids.len() >= MAX_DOF / 2 {
                return None;
            }
            let position = support(b, spatial)?;
            ids.insert(name.as_str(), result.bodies.len());
            geometry.inertia.push(b.inertia_moments);
            result.bodies.push(Support {
                name: name.clone(),
                position,
                fixed: b.fixed,
                mass: if b.fixed { 1. } else { b.mass },
                inertia_y: b.inertia_moments.y,
                velocity_z: 0.,
                omega_y: 0.,
            });
        }
        let mut meshes = BTreeMap::new();
        for (name, beam) in &d.fea_beams {
            let section = d
                .fea_sections
                .iter()
                .find(|s| Some(&s.name) == beam.section.as_ref())?;
            let start = beam.start;
            let delta = beam.end - start;
            let count = f64::from(beam.num_elements);
            if name.is_empty()
                || beam.kind != FeaBeamType::AncfCable
                || section.rayleigh_damping != 0.
                || ![section.diameter, section.young_modulus, section.density]
                    .iter()
                    .all(|v| *v > 0. && v.is_normal())
                || (!spatial && (delta.x <= 0. || delta.y != 0. || delta.z != 0.))
                || !delta.norm_squared().is_normal()
                || count < 1.
                || count > (MAX_DOF / 2) as f64
                || meshes.insert(name.as_str(), result.cables.len()).is_some()
            {
                return None;
            }
            let elements = count as usize;
            let first_node = result.nodes.len();
            if first_node + elements + 1 + ids.len() > MAX_DOF / 2 {
                return None;
            }
            let slope = if spatial {
                delta * delta.norm_squared().sqrt().recip()
            } else {
                Vec3::X
            };
            for i in 0..=elements {
                geometry.slopes.push(slope);
                geometry.axes.push([Vec3::X, Vec3::Y, Vec3::Z]);
                result.nodes.push(Node {
                    position: start + delta * (i as f64 / count),
                    position_body: None,
                    slope_body: None,
                    velocity_z: 0.,
                    slope_rate_z: 0.,
                });
            }
            result.cables.push(Cable {
                name: name.clone(),
                first_node,
                elements,
                diameter: section.diameter,
                young: section.young_modulus,
                density: section.density,
            });
        }
        let mut names = BTreeSet::new();
        let endpoint = |mesh: &str, local: i32| {
            let beam = &result.cables[*meshes.get(mesh)?];
            let k = usize::try_from(local).ok()?.checked_sub(1)?;
            (k <= beam.elements).then_some(beam.first_node + k)
        };
        for (name, link) in &d.fea_constraints {
            if name.is_empty() || !names.insert(name) {
                return None;
            }
            let (mesh, local, body, direction) = match link {
                FeaConstraint::NodeFrame { mesh, index, body } => (mesh, *index, body, None),
                FeaConstraint::NodeSlopeFrame {
                    mesh,
                    index,
                    body,
                    direction,
                } => (mesh, *index, body, Some(*direction)),
                FeaConstraint::NodeNode {
                    mesh1,
                    index1,
                    mesh2,
                    index2,
                } => {
                    let a = endpoint(mesh1, *index1)?;
                    let b = endpoint(mesh2, *index2)?;
                    // Like the slope attachments, start from compatible states.
                    if a == b
                        || (result.nodes[a].position - result.nodes[b].position).norm_inf() > 1e-10
                        || geometry.pairs.len() >= result.nodes.len()
                    {
                        return None;
                    }
                    geometry.pairs.push([a, b]);
                    continue;
                }
            };
            let id = *ids.get(body.as_str())?;
            let index = endpoint(mesh, local)?;
            let node = &mut result.nodes[index];
            let slot = match direction {
                None => {
                    let b = &result.bodies[id];
                    if !spatial
                        && !b.fixed
                        && (node.position.y != b.position.y || node.position.z != b.position.z)
                    {
                        return None;
                    }
                    &mut node.position_body
                }
                Some(dir) => {
                    if (!spatial && dir != Vec3::X) || !dir.norm_squared().is_normal() {
                        return None;
                    }
                    let axes = dir.direction_axes_as_x(None)?;
                    // Start from compatible attachments, without an
                    // artificial projection impulse on the first frame.
                    if (axes[0] - geometry.slopes[index]).norm_inf() > 1e-10 {
                        return None;
                    }
                    geometry.axes[index] = axes;
                    &mut node.slope_body
                }
            };
            if slot.replace(id).is_some() {
                return None;
            }
        }
        if result.cables.is_empty() {
            return None;
        }
        // Eliminate coincident translations together for the initial planar
        // solve. Keep each slope independent. A closed chain or a group with
        // two body attachments would overconstrain this reduced profile.
        let mut groups: Vec<_> = (0..result.nodes.len()).collect();
        for &[a, b] in &geometry.pairs {
            let (x, y) = (groups[a], groups[b]);
            if x == y {
                return None;
            }
            let (keep, drop) = match (
                result.nodes[x].position_body.is_some(),
                result.nodes[y].position_body.is_some(),
            ) {
                (true, true) => return None,
                (false, true) => (y, x),
                _ => (x, y),
            };
            for g in &mut groups {
                if *g == drop {
                    *g = keep;
                }
            }
        }
        if !spatial {
            result.solve(&groups)?;
        }
        Some((result, geometry))
    }

    fn solve(&mut self, groups: &[usize]) -> Option<()> {
        // Each moving body has two reduced velocities: Vz and -omega_y.
        // Thus a point at x has Vz + (x - COM.x) * (-omega_y).
        let mut n = 0;
        let body_dofs: Vec<_> = self
            .bodies
            .iter()
            .map(|b| {
                if b.fixed {
                    None
                } else {
                    n += 2;
                    Some(n - 2)
                }
            })
            .collect();
        let mut map = Vec::new();
        let mut shared = vec![None; self.nodes.len()];
        for (node, &group) in self.nodes.iter().zip(groups) {
            let position_body = self.nodes[group].position_body;
            for (slope, attachment) in [(false, position_body), (true, node.slope_body)] {
                let mut row = Vec::with_capacity(2);
                if let Some(i) = attachment {
                    if let Some(k) = body_dofs[i] {
                        if !slope {
                            row.push((k, 1.));
                        }
                        row.push((
                            k + 1,
                            if slope {
                                1.
                            } else {
                                node.position.x - self.bodies[i].position.x
                            },
                        ));
                    }
                } else if slope {
                    row.push((n, 1.));
                    n += 1;
                } else {
                    let dof = shared[group].get_or_insert_with(|| {
                        n += 1;
                        n - 1
                    });
                    row.push((*dof, 1.));
                }
                map.push(row);
            }
        }
        if n == 0 {
            return Some(());
        }
        let mut lhs = vec![0.; n * n];
        let mut rhs = vec![0.; n];
        let dv = self.timestep * self.gravity_z;
        for (body, dof) in self.bodies.iter().zip(&body_dofs) {
            if let Some(k) = *dof {
                lhs[k * n + k] = body.mass;
                lhs[(k + 1) * n + k + 1] = body.inertia_y;
                rhs[k] = body.mass * dv;
            }
        }
        for cable in &self.cables {
            let area = std::f64::consts::PI * cable.diameter.powi(2) / 4.;
            let ei = cable.young * area * cable.diameter.powi(2) / 16.;
            for a in cable.first_node..cable.first_node + cable.elements {
                let l = self.nodes[a + 1].position.x - self.nodes[a].position.x;
                let mass = area * cable.density * l;
                let k = ei / l.powi(3) * self.timestep.powi(2);
                if !(mass > 0. && mass.is_normal() && k > 0. && k.is_normal()) {
                    return None;
                }
                // ChElementCableANCF consistent mass and straight-configuration
                // bending tangent in [z_a, dz_a/dx, z_b, dz_b/dx] order.
                let m = [
                    [156., 22., 54., -13.],
                    [22., 4., 13., -3.],
                    [54., 13., 156., -22.],
                    [-13., -3., -22., 4.],
                ];
                let bend = [
                    [12., 6., -12., 6.],
                    [6., 4., -6., 2.],
                    [-12., -6., 12., -6.],
                    [6., 2., -6., 4.],
                ];
                let gravity = [0.5, 1. / 12., 0.5, -1. / 12.];
                let scale = [1., l, 1., l];
                let rows = &map[2 * a..2 * a + 4];
                for (i, row) in rows.iter().enumerate() {
                    for &(r, u) in row {
                        rhs[r] += u * mass * dv * gravity[i] * scale[i];
                        for (j, col) in rows.iter().enumerate() {
                            let value =
                                scale[i] * scale[j] * (mass * m[i][j] / 420. + k * bend[i][j]);
                            for &(c, v) in col {
                                lhs[r * n + c] += u * v * value;
                            }
                        }
                    }
                }
            }
        }
        let v = Cholesky::new(&lhs).ok()?.solve(&rhs).ok()?;
        for (body, dof) in self.bodies.iter_mut().zip(body_dofs) {
            if let Some(k) = dof {
                body.velocity_z = v[k];
                body.omega_y = -v[k + 1];
            }
        }
        for (node, rows) in self.nodes.iter_mut().zip(map.as_chunks::<2>().0) {
            let rate = |i: usize| rows[i].iter().map(|&(k, w)| v[k] * w).sum::<f64>();
            node.velocity_z = rate(0);
            node.slope_rate_z = rate(1);
            if !(node.position.z + self.timestep * node.velocity_z).is_finite()
                || !(self.timestep * node.slope_rate_z).is_finite()
            {
                return None;
            }
        }
        Some(())
    }
}
