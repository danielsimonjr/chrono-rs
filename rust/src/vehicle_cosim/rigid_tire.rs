//! `ChVehicleCosimTireNodeRigid`: a rigid mesh tire (`RigidTire` with a
//! `Contact Mesh`) that tells the terrain its triangle mesh and contact
//! material and passes the spindle state and the terrain force through
//! (interface BODY), or sends the moving vertices of the mesh and sums the
//! forces on them (interface MESH). The description is read by [crate::wheel::RigidTire] and
//! the Wavefront file by [crate::surface::ObjReport], which keeps the authored
//! normals and the single precision of Chrono's reader.

use super::geometry::{CosimGeometry, CosimMesh};
use super::nodes::Tire;
use super::tire_output::point_speed;
use super::{BodyState, CosimError, InterfaceType, MeshContact, MeshState, TerrainForce};
use crate::json::Value;
use crate::math::{Frame, Vec3};
use crate::mbs_yaml::utils::ContactMaterial;
use crate::surface::ObjReport;
use crate::wheel::RigidTire;

/// `ChVehicleCosimTireNode::TireType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TireType {
    Rigid,
    Flexible,
    Bypass,
    Unknown,
}

impl TireType {
    /// `GetTireTypeAsString`, the name of the type. The compiled function has
    /// no name for BYPASS and gives "UNKNOWN" for it, as here with
    /// `compiled_quirks`.
    pub fn as_str(self, compiled_quirks: bool) -> &'static str {
        match self {
            Self::Rigid => "RIGID",
            Self::Flexible => "FLEXIBLE",
            Self::Bypass if !compiled_quirks => "BYPASS",
            Self::Bypass | Self::Unknown => "UNKNOWN",
        }
    }

    /// `GetTireTypeFromString`: the inverse of [Self::as_str]. The compiled
    /// function does not know BYPASS.
    pub fn from_name(name: &str, compiled_quirks: bool) -> Self {
        match name {
            "RIGID" => Self::Rigid,
            "FLEXIBLE" => Self::Flexible,
            "BYPASS" if !compiled_quirks => Self::Bypass,
            _ => Self::Unknown,
        }
    }

    /// `GetTireTypeFromSpecfile` on the text of a tire JSON file: a rigid
    /// tire with a contact mesh, or an ANCF or Reissner tire.
    pub fn from_spec(text: &str) -> Self {
        let Some(d) = Value::parse_with_comments(text) else {
            return Self::Unknown;
        };
        let part = ["Type", "Template"].map(|k| d.get(k).and_then(Value::as_str));
        match part {
            [Some("Tire"), Some("RigidTire")] if d.get("Contact Mesh").is_some() => Self::Rigid,
            [Some("Tire"), Some("ANCFTire" | "ReissnerTire")] => Self::Flexible,
            _ => Self::Unknown,
        }
    }
}

/// The rigid mesh tire of a tire node.
#[derive(Clone, Debug)]
pub struct RigidMeshTire {
    pub tire: RigidTire,
    /// How the node talks to the terrain. `ChVehicleCosimTireNodeRigid` takes
    /// BODY, the default. With MESH the node sends the contact mesh moved with
    /// the spindle (`LoadMeshState`) and reduces the forces on its vertices to
    /// the spindle center (`ApplyMeshForces`, `LoadSpindleForce`).
    pub interface: InterfaceType,
    mesh: CosimMesh,
    vertex_area: Vec<f64>,
    /// Current spindle state (position, orientation, velocities).
    pub spindle: BodyState,
    /// Spindle mass received from the MBS node, in kg.
    pub spindle_mass: f64,
    /// Last terrain force, for reporting.
    pub force: TerrainForce,
    /// Simulation time, advanced by the co-simulation step.
    pub time: f64,
    /// Report the tire mass as the compiled C++ does: `GetTireMass` reads the
    /// mass of the tire's `ChPart`, which the co-simulation never initializes,
    /// so the MBS and terrain nodes receive 0 kg instead of the JSON mass.
    pub compiled_quirks: bool,
}

impl RigidMeshTire {
    /// From the tire JSON text and the text of its contact mesh file. `None`
    /// for a description without a contact mesh or an invalid file.
    pub fn from_json(json: &str, obj: &str) -> Option<Self> {
        if TireType::from_spec(json) != TireType::Rigid {
            return None;
        }
        let (tire, _) = RigidTire::from_json(json, |_| Some(obj.to_string()))?;
        let report = ObjReport::from_obj(obj, true, false).ok()?;
        let index = |i: usize| i32::try_from(i).ok();
        let mut mesh = CosimMesh {
            vertices: report.vertices,
            normals: report.normals,
            ..CosimMesh::default()
        };
        for (f, n) in report.indices.iter().zip(&report.normal_indices) {
            mesh.face_vertices
                .push([index(f[0])?, index(f[1])?, index(f[2])?]);
            // A face without normals uses its vertex indices, as Chrono does.
            let n = [0, 1, 2].map(|k| n[k].unwrap_or(f[k]));
            mesh.face_normals
                .push([index(n[0])?, index(n[1])?, index(n[2])?]);
        }
        let vertex_area = vertex_areas(&mesh)?;
        Some(Self {
            tire,
            interface: InterfaceType::Body,
            mesh,
            vertex_area,
            spindle: BodyState::default(),
            spindle_mass: 0.,
            force: TerrainForce::default(),
            time: 0.,
            compiled_quirks: false,
        })
    }

    /// Representative area of each vertex: the mean area of its triangles
    /// (`m_vertexArea`), in m^2. A vertex in no triangle has NaN, as the C++
    /// division by zero gives.
    pub fn vertex_areas(&self) -> &[f64] {
        &self.vertex_area
    }

    /// The contact mesh.
    pub fn mesh(&self) -> &CosimMesh {
        &self.mesh
    }

    /// The contact material as `ChContactMaterialData`, in single precision.
    pub fn material(&self) -> ContactMaterial {
        let d = ContactMaterial::default();
        let t = &self.tire;
        let f = |x: f64| x as f32;
        ContactMaterial {
            mu: t.material.friction.map_or(d.mu, f),
            cr: t.material.restitution.map_or(d.cr, f),
            young: f(t.hertz.young),
            poisson: f(t.hertz.poisson),
            kn: f(t.smc.kn),
            gn: f(t.smc.gn),
            kt: f(t.smc.kt),
            gt: f(t.smc.gt),
        }
    }
}

fn vertex_areas(mesh: &CosimMesh) -> Option<Vec<f64>> {
    let n = mesh.vertices.len();
    let mut sum = vec![0.; n];
    let mut count = vec![0usize; n];
    for f in &mesh.face_vertices {
        let [a, b, c] = f.map(|i| usize::try_from(i).ok().filter(|&i| i < n));
        let (a, b, c) = (a?, b?, c?);
        let (v1, v2, v3) = (mesh.vertices[a], mesh.vertices[b], mesh.vertices[c]);
        let area = 0.5 * (v2 - v1).cross(v3 - v1).norm();
        for v in [a, b, c] {
            sum[v] += area;
            count[v] += 1;
        }
    }
    Some(sum.iter().zip(&count).map(|(s, &k)| s / k as f64).collect())
}

impl Tire for RigidMeshTire {
    fn interface(&self) -> InterfaceType {
        self.interface
    }
    fn initialize_tire(&mut self, location: Vec3) -> Result<(), CosimError> {
        if !location.is_finite() {
            return Err(CosimError::Invalid("tire location must be finite"));
        }
        self.spindle.pos = location;
        Ok(())
    }
    fn mass(&self) -> f64 {
        if self.compiled_quirks {
            0.
        } else {
            self.tire.mass
        }
    }
    fn radius(&self) -> f64 {
        self.tire.radius
    }
    fn width(&self) -> f64 {
        self.tire.width
    }
    fn geometry(&self) -> CosimGeometry {
        CosimGeometry {
            materials: vec![self.material()],
            meshes: vec![self.mesh.clone()],
            ..CosimGeometry::default()
        }
    }
    fn set_spindle_mass(&mut self, mass: f64) -> Result<(), CosimError> {
        self.spindle_mass = mass;
        Ok(())
    }
    fn apply_spindle_state(&mut self, state: &BodyState) -> Result<(), CosimError> {
        self.spindle = *state;
        Ok(())
    }
    fn apply_spindle_force(&mut self, force: &TerrainForce) {
        self.force = *force;
    }
    fn load_mesh_state(&self) -> MeshState {
        let frame = Frame::new(self.spindle.pos, self.spindle.rot);
        let vertices = self.mesh.vertices.iter();
        MeshState {
            vpos: vertices
                .clone()
                .map(|&v| frame.transform_point(v))
                .collect(),
            vvel: vertices.map(|&v| point_speed(&self.spindle, v)).collect(),
        }
    }
    /// A force on a vertex that the mesh does not have is left out.
    fn apply_mesh_forces(&mut self, contact: &MeshContact) -> Result<(), CosimError> {
        let frame = Frame::new(self.spindle.pos, self.spindle.rot);
        let mut sum = TerrainForce {
            point: self.spindle.pos,
            ..TerrainForce::default()
        };
        for (&i, &f) in contact.vidx.iter().zip(&contact.vforce) {
            let vertex = usize::try_from(i)
                .ok()
                .and_then(|i| self.mesh.vertices.get(i));
            if let Some(&v) = vertex {
                sum.force += f;
                sum.moment += (frame.transform_point(v) - sum.point).cross(f);
            }
        }
        self.force = sum;
        Ok(())
    }
    fn load_spindle_force(&self) -> TerrainForce {
        self.force
    }
    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        self.time += step_size;
        Ok(())
    }
}
