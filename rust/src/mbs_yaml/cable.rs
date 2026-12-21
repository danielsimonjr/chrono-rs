//! Chrono 11 YAML ANCF cables. For cables along +X, [Model::parse] solves
//! the first linearized implicit Euler gravity step in the vertical plane.
//! Translational and slope constraints are eliminated in the consistent
//! mass and tangent matrices. A dense Cholesky solve replaces MINRES.
//! Use [Model] for this initial-response query, or [Motion] to advance
//! nonlinear cable dynamics with linked rigid bodies. For full XYZ use
//! [Motion::parse_spatial], which skips the planar initial-response query.

mod motion;
use super::{body_with_com, syntax};
use crate::{
    dense::{Cholesky, MAX_DOF},
    math::Vec3,
    vehicle_json::Object,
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

fn positive(o: &Object, key: &str) -> Option<f64> {
    let n = o.number(key)?;
    (n > 0. && n.is_normal()).then_some(n)
}

fn settings(wrapper: &Object, solver: &Object) -> Option<(f64, Vec3)> {
    let sim = wrapper.object("simulation")?;
    let g = if sim.contains("gravity") {
        sim.vector("gravity")?
    } else {
        Vec3::Z * -9.8
    };
    let int = solver.object("integrator")?;
    let alg = solver.object("solver")?;
    if !wrapper.only_keys(&[
        "chrono-version",
        "model",
        "solver",
        "type",
        "simulation",
        "visualization",
        "output",
    ]) || wrapper.string("type")? != "MBS"
        || !sim.only_keys(&["end_time", "gravity", "enforce_realtime"])
        || !solver.only_keys(&["chrono-version", "contact_method", "integrator", "solver"])
        || solver.string("contact_method")? != "SMC"
        || !int.only_keys(&["type", "time_step"])
        || int.string("type")? != "Euler_implicit_linearized"
        || !alg.only_keys(&[
            "type",
            "max_iterations",
            "tolerance",
            "enable_diagonal_preconditioner",
            "warm_start",
        ])
        || alg.string("type")? != "MINRES"
        || positive(alg, "max_iterations")? > i32::MAX as f64
        || positive(sim, "end_time")? < positive(int, "time_step")?
    {
        return None;
    }
    positive(alg, "tolerance")?;
    for k in ["enable_diagonal_preconditioner", "warm_start"] {
        if alg.contains(k) {
            alg.boolean(k)?;
        }
    }
    if sim.contains("enforce_realtime") {
        sim.boolean("enforce_realtime")?;
    }
    Some((positive(int, "time_step")?, g))
}

pub(crate) struct Geometry {
    pub spatial: bool,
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
        let wrapper = syntax::parse(scene)?;
        let part = |key| {
            let path = wrapper.string(key)?;
            if path.contains(['/', '\\']) || !path.ends_with(".yaml") {
                return None;
            }
            syntax::parse(catalog.get(path)?)
        };
        let (timestep, gravity) = settings(&wrapper, &part("solver")?)?;
        if !spatial && (gravity.x != 0. || gravity.y != 0.) {
            return None;
        }
        let mut geometry = Geometry {
            spatial,
            gravity,
            inertia: vec![],
            slopes: vec![],
            axes: vec![],
        };
        let file = part("model")?;
        let model = file.object("model")?;
        let fea = model.object("FEA")?;
        if !file.only_keys(&["chrono-version", "model"])
            || !model.only_keys(&["name", "angle_degrees", "data_path", "bodies", "FEA"])
            || !model.boolean("angle_degrees")?
            || !fea.only_keys(&["beam_sections", "beams", "constraints"])
        {
            return None;
        }
        let mut result = Self {
            name: model.string("name")?.into(),
            timestep,
            gravity_z: gravity.z,
            bodies: vec![],
            cables: vec![],
            nodes: vec![],
        };
        let mut ids = BTreeMap::new();
        for o in model.objects("bodies")? {
            let name = o.string("name")?;
            if name.is_empty()
                || o.contains("contact")
                || ids.len() >= MAX_DOF / 2
                || ids.insert(name, result.bodies.len()).is_some()
            {
                return None;
            }
            let b = body_with_com(o, spatial)?;
            geometry.inertia.push(b.inertia);
            result.bodies.push(Support {
                name: name.into(),
                position: b.position,
                fixed: b.fixed,
                mass: b.mass(),
                inertia_y: b.inertia.y,
                velocity_z: 0.,
                omega_y: 0.,
            });
        }
        let mut sections = BTreeMap::new();
        for section in fea.objects("beam_sections")? {
            let name = section.string("name")?;
            if name.is_empty()
                || !section.only_keys(&[
                    "name",
                    "type",
                    "diameter",
                    "Young_modulus",
                    "density",
                    "Rayleigh_damping",
                ])
                || section.string("type")? != "ANCF_CABLE"
                || section.number_or("Rayleigh_damping", 0.)? != 0.
                || sections
                    .insert(
                        name,
                        (
                            positive(section, "diameter")?,
                            positive(section, "Young_modulus")?,
                            positive(section, "density")?,
                        ),
                    )
                    .is_some()
            {
                return None;
            }
        }
        let mut meshes = BTreeMap::new();
        for beam in fea.objects("beams")? {
            let name = beam.string("name")?;
            let (diameter, young, density) = *sections.get(beam.string("section")?)?;
            let start = beam.vector("start_point")?;
            let delta = beam.vector("end_point")? - start;
            let count = positive(beam, "num_elements")?;
            if name.is_empty()
                || !beam.only_keys(&[
                    "name",
                    "type",
                    "num_elements",
                    "start_point",
                    "end_point",
                    "section",
                    "output_nodes",
                    "visualization",
                ])
                || beam.string("type")? != "ANCF_CABLE"
                || (!spatial && (delta.x <= 0. || delta.y != 0. || delta.z != 0.))
                || !delta.norm_squared().is_normal()
                || count > (MAX_DOF / 2) as f64
                || meshes.insert(name, result.cables.len()).is_some()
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
                name: name.into(),
                first_node,
                elements,
                diameter,
                young,
                density,
            });
        }
        let mut names = BTreeSet::new();
        for link in fea.objects("constraints")? {
            let n = link.object("node")?;
            let beam = &result.cables[*meshes.get(n.string("mesh")?)?];
            let local = positive(n, "index")?;
            let id = *ids.get(link.string("body")?)?;
            let name = link.string("name")?;
            if !n.only_keys(&["mesh", "index"])
                || local > (beam.elements + 1) as f64
                || name.is_empty()
                || !names.insert(name)
                || !link.only_keys(&["name", "type", "body", "node", "body_direction"])
            {
                return None;
            }
            let index = beam.first_node + local as usize - 1;
            let node = &mut result.nodes[index];
            let slot = match link.string("type")? {
                "NODE_FRAME" if !link.contains("body_direction") => {
                    let b = &result.bodies[id];
                    if !spatial
                        && !b.fixed
                        && (node.position.y != b.position.y || node.position.z != b.position.z)
                    {
                        return None;
                    }
                    &mut node.position_body
                }
                "NODESLOPE_FRAME" => {
                    let dir = link.vector("body_direction")?;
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
                _ => return None,
            };
            if slot.replace(id).is_some() {
                return None;
            }
        }
        if result.cables.is_empty() {
            return None;
        }
        if !spatial {
            result.solve()?;
        }
        Some((result, geometry))
    }

    fn solve(&mut self) -> Option<()> {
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
        for node in &self.nodes {
            for (slope, attachment) in [(false, node.position_body), (true, node.slope_body)] {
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
                } else {
                    row.push((n, 1.));
                    n += 1;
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
