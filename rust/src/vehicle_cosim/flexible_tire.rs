//! `ChVehicleCosimTireNodeFlexible`: a deformable tire of ANCF or Reissner
//! shells on the spindle body (interface MESH). The node sends the vertices of
//! its contact mesh, applies the terrain forces on them and returns the
//! reaction of the rim. The mesh comes from [crate::tire_fea] and the HHT step
//! from [crate::timestepper].

use super::geometry::{CosimGeometry, CosimMesh};
use super::nodes::{heavy_substeps, Tire};
use super::rigid_tire::TireType;
use super::tire_output::{tire_results, TireFiles};
use super::{BodyState, CosimError, InterfaceType, MeshContact, MeshState, TerrainForce, GRAVITY};
use crate::ancf_core::{ContactMaterial as SkinMaterial, MeshSystem};
use crate::chrono_io::csv::CsvWriter;
use crate::constrained_hht::JacobianUpdate;
use crate::fea::contact::surface::{ContactSurface, SurfaceKind};
use crate::fea::contact::{ContactNode, NodeKind as ContactKind};
use crate::fea::step::Element;
use crate::json::Value;
use crate::math::{Quat, Vec3};
use crate::mbs_yaml::utils::ContactMaterial;
use crate::physics::{HertzMaterial, Material, Smc, SmcMaterial};
use crate::solver::print_number;
use crate::timestepper::{ImplicitControls, Timestepper, TimestepperKind};
use crate::tire_fea::analysis::mass_properties;
use crate::tire_fea::links::{
    rim_force, ContactSettings, ContactSurface as TireSurface, ContactSurfaceType, RimConnection,
    TireOptions,
};
use crate::tire_fea::stepping::{rim_reaction, SteppedTire};
use crate::tire_fea::{NodeKind, Shell, TireSpec, WheelFrame};

/// `spindle_inertia(1, 1, 1)` of `ChVehicleCosimTireNode::Initialize`, kg m^2.
const SPINDLE_INERTIA: [[f64; 3]; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

/// `ChCollisionModel::GetDefaultSuggestedEnvelope`, m.
const ENVELOPE: f64 = 0.03;

/// A remainder of the co-simulation step below this length is not stepped, s
/// (ChVehicleCosimTireNodeFlexible.cpp:83). The C++ node with a shorter step
/// size never moves its tire and reports nothing; here it is refused.
const SMALLEST_STEP: f64 = 1e-8;

/// Largest number of layers of all shell elements together (a lug element
/// counts as one) and of elements of a stepped tire. In WebAssembly they keep
/// the memory of a step below 96 MiB.
const MAX_LAYERS: usize = if cfg!(target_arch = "wasm32") {
    1792
} else {
    65_536
};
const MAX_ELEMENTS: usize = if cfg!(target_arch = "wasm32") {
    512
} else {
    16_384
};

/// The tire after `InitializeTire`.
#[derive(Clone, Debug)]
struct Running {
    stepper: Timestepper<MeshSystem<Element>>,
    spindle: usize,
    rim: Vec<RimConnection>,
    rim_links: Vec<[usize; 2]>,
    /// The reactions of the Reissner rim links, which the C++ link computes at
    /// the end of a step.
    held: Vec<[Vec3; 2]>,
    /// The first four nodes of each element (`m_adjVertices`).
    connectivity: Vec<[usize; 4]>,
    /// The node of each vertex of the contact mesh.
    order: Vec<usize>,
    geometry: CosimMesh,
    mass: f64,
}

/// The deformable tire of a tire node.
#[derive(Clone, Debug)]
pub struct FlexibleTire {
    spec: TireSpec,
    material: ContactMaterial,
    pressure: bool,
    step_size: f64,
    compiled_quirks: bool,
    running: Option<Box<Running>>,
    forces: MeshContact,
}

fn invalid(what: &'static str) -> CosimError {
    CosimError::Invalid(what)
}

/// `ReadMaterialInfoJSON` of the tire file. A missing group keeps its defaults.
fn contact_material(json: &str) -> Option<ContactMaterial> {
    let document = Value::parse_with_comments(json)?;
    let m = document.get("Contact Material")?;
    let number = |v: &Value, key: &str| Some(v.get(key)?.as_f64()? as f32);
    let mut out = ContactMaterial {
        mu: number(m, "Coefficient of Friction")?,
        cr: number(m, "Coefficient of Restitution")?,
        ..ContactMaterial::default()
    };
    if let Some(p) = m.get("Properties") {
        out.young = number(p, "Young Modulus")?;
        out.poisson = number(p, "Poisson Ratio")?;
    }
    if let Some(c) = m.get("Coefficients") {
        out.kn = number(c, "Normal Stiffness")?;
        out.gn = number(c, "Normal Damping")?;
        out.kt = number(c, "Tangential Stiffness")?;
        out.gt = number(c, "Tangential Damping")?;
    }
    Some(out)
}

impl FlexibleTire {
    /// From the text of an `ANCFTire` or `ReissnerTire` file. The steps of the
    /// tire last at most `step_size` s (`SetStepSize`). `compiled_quirks`
    /// - reports the mass of a Reissner tire and of its lugs as 0 kg, since the
    ///   C++ classes do not override `ComputeNodalMass`;
    /// - shares the damping matrix of a Reissner material among its layers;
    /// - sends the undeformed contact mesh in world axes, where the C++ source
    ///   announces vertices in the frame of the tire.
    pub fn from_json(
        json: &str,
        step_size: f64,
        compiled_quirks: bool,
    ) -> Result<Self, CosimError> {
        if TireType::from_spec(json) != TireType::Flexible {
            return Err(invalid("not the file of a flexible tire"));
        }
        let spec = TireSpec::from_json(json).map_err(|_| invalid("invalid flexible tire"))?;
        let material =
            contact_material(json).ok_or(invalid("invalid contact material of the tire"))?;
        if !(step_size.is_finite() && step_size >= SMALLEST_STEP) {
            return Err(invalid("step size must be at least 1e-8 s"));
        }
        Ok(Self {
            spec,
            material,
            pressure: true,
            step_size,
            compiled_quirks,
            running: None,
            forces: MeshContact::default(),
        })
    }

    /// `EnableTirePressure`, before the node is initialized: true by default,
    /// the default pressure of the file.
    pub fn enable_pressure(&mut self, pressure: bool) -> Result<(), CosimError> {
        if self.running.is_some() {
            return Err(CosimError::Phase("tire already initialized"));
        }
        self.pressure = pressure;
        Ok(())
    }

    /// The description of the tire.
    pub fn spec(&self) -> &TireSpec {
        &self.spec
    }

    /// The mesh with the spindle as its last node, after `initialize_tire`.
    pub fn system(&self) -> Option<&MeshSystem<Element>> {
        self.running.as_ref().map(|r| r.stepper.integrable())
    }

    /// Simulation time, s.
    pub fn time(&self) -> f64 {
        self.system().map_or(0., |s| s.mesh().time())
    }

    /// The state of the spindle, after `initialize_tire`.
    pub fn spindle(&self) -> Option<BodyState> {
        let r = self.running.as_ref()?;
        let (x, v) = r.stepper.integrable().mesh().node(r.spindle)?;
        let rot = Quat::new(x[3], x[4], x[5], x[6]);
        Some(BodyState {
            pos: Vec3::new(x[0], x[1], x[2]),
            rot,
            lin_vel: Vec3::new(v[0], v[1], v[2]),
            ang_vel: rot.rotate(Vec3::new(v[3], v[4], v[5])),
        })
    }

    /// `ReportTireForce`: the force (N) and moment (N m) of the tire on the
    /// spindle, about the spindle center.
    fn rim_reaction(&self) -> Option<TerrainForce> {
        let r = self.running.as_ref()?;
        let mesh = r.stepper.integrable().mesh();
        let reactions = if r.held.is_empty() {
            r.rim
                .iter()
                .zip(&r.rim_links)
                .map(|(c, &links)| rim_reaction(mesh, r.spindle, c, links))
                .collect::<Option<Vec<_>>>()?
        } else {
            r.held.clone()
        };
        let s = self.spindle()?;
        let frame = WheelFrame {
            position: s.pos,
            rotation: s.rot,
            velocity: s.lin_vel,
            angular_velocity: s.ang_vel,
        };
        rim_force(&r.rim, &reactions, &frame, 0.)
    }

    /// The contact mesh in the order of `ChLoadContactSurfaceMesh::OutputSimpleMesh`.
    fn contact_mesh(
        &self,
        nodes: &[crate::tire_fea::TireNode],
        faces: &[[usize; 3]],
        location: Vec3,
    ) -> Option<(Vec<usize>, CosimMesh)> {
        let mut surface = ContactSurface::new(SurfaceKind::Mesh, None, None);
        for n in nodes {
            let kind = if n.kind == NodeKind::Frame {
                ContactKind::XyzRot
            } else {
                ContactKind::Xyz
            };
            surface.add_node(ContactNode::new(kind, n.position)).ok()?;
        }
        surface.add_faces_from_triplets(faces, 0.).ok()?;
        let (order, _) = surface.vertex_order();
        let output = surface.output_simple_mesh();
        let origin = if self.compiled_quirks {
            Vec3::ZERO
        } else {
            location
        };
        let index = |i: usize| i32::try_from(i).ok();
        let face_vertices = output
            .triangles
            .iter()
            .map(|t| Some([index(t[0])?, index(t[1])?, index(t[2])?]))
            .collect::<Option<Vec<_>>>()?;
        Some((
            order,
            CosimMesh {
                vertices: output.vert_pos.iter().map(|&p| p - origin).collect(),
                normals: Vec::new(),
                face_normals: face_vertices.clone(),
                face_vertices,
                material: 0,
            },
        ))
    }

    fn start(&self, location: Vec3) -> Result<Running, CosimError> {
        if !location.is_finite() {
            return Err(invalid("tire location must be finite"));
        }
        let refused = |_| invalid("the tire mesh cannot be stepped");
        let frame = WheelFrame {
            position: location,
            ..WheelFrame::default()
        };
        let options = TireOptions {
            pressure: self.pressure.then_some(0.),
            contact: Some(ContactSettings {
                surface: ContactSurfaceType::TriangleMesh,
                ..ContactSettings::default()
            }),
            rim: true,
        };
        let quirks = self.compiled_quirks;
        let tire = self
            .spec
            .assemble(&frame, 0., &options, quirks)
            .map_err(refused)?;
        let elements = &tire.mesh.elements;
        let layers: usize = elements.iter().map(|e| e.layers.len().max(1)).sum();
        if elements.len() > MAX_ELEMENTS || layers > MAX_LAYERS {
            return Err(invalid("the tire has too many elements or layers"));
        }
        let Some(TireSurface::Faces(faces, swept)) = &tire.contact else {
            return Err(invalid("the tire has no contact mesh"));
        };
        let (order, geometry) = self
            .contact_mesh(&tire.mesh.nodes, faces, location)
            .ok_or(invalid("the contact mesh of the tire is too large"))?;
        let SteppedTire {
            mesh,
            spindle,
            rim_links,
        } = tire
            .stepped(
                &frame,
                (1., SPINDLE_INERTIA),
                gravity(),
                self.weighs(),
                quirks,
            )
            .map_err(refused)?;
        let unstepped = |_| invalid("the tire mesh cannot be stepped");
        let mut system = MeshSystem::new(mesh).map_err(unstepped)?;
        system
            .set_skin(
                faces,
                [ENVELOPE, *swept],
                self.skin_material(),
                Smc::default(),
            )
            .map_err(unstepped)?;
        // ChVehicleCosimTireNodeFlexible: the settings of its ChTimestepperHHT.
        let mut stepper = Timestepper::new(TimestepperKind::Hht { alpha: -0.2 }, system)
            .map_err(|_| invalid("the tire mesh cannot be stepped"))?;
        stepper
            .set_controls(ImplicitControls {
                max_iterations: 50,
                state_tolerance: 1e-4,
                multiplier_tolerance: 1e2,
                jacobian_update: JacobianUpdate::EveryIteration,
                step_control: false,
                ..ImplicitControls::default()
            })
            .map_err(|_| invalid("the tire mesh cannot be stepped"))?;
        let connectivity = tire.mesh.elements.iter();
        Ok(Running {
            stepper,
            spindle,
            held: if self.spec.shell == Shell::Reissner {
                vec![[Vec3::ZERO; 2]; tire.rim.len()]
            } else {
                Vec::new()
            },
            rim: tire.rim,
            rim_links,
            connectivity: connectivity
                .map(|e| [e.nodes[0], e.nodes[1], e.nodes[2], e.nodes[3]])
                .collect(),
            order,
            geometry,
            mass: mass_properties(&tire.mesh, quirks).map_err(refused)?.mass,
        })
    }

    /// `ChReissnerTire` and `ANCFTire::CreateContactMaterial`.
    fn skin_material(&self) -> SkinMaterial {
        let m = &self.material;
        SkinMaterial {
            material: Material {
                friction: Some(m.mu.into()),
                restitution: Some(m.cr.into()),
                ..Material::default()
            },
            hertz: HertzMaterial {
                young: m.young.into(),
                poisson: m.poisson.into(),
            },
            smc: SmcMaterial {
                kn: m.kn.into(),
                gn: m.gn.into(),
                kt: m.kt.into(),
                gt: m.gt.into(),
                ..SmcMaterial::default()
            },
        }
    }

    /// Whether gravity acts on the tire: `ReissnerTire::CreateMesh` switches
    /// the automatic gravity of its mesh off.
    fn weighs(&self) -> bool {
        self.spec.shell != Shell::Reissner
    }

    /// `PrintLowestNode`: the first node with the smallest height and that
    /// height in m.
    pub fn lowest_node(&self) -> Option<(usize, f64)> {
        let r = self.running.as_ref()?;
        let mesh = r.stepper.integrable().mesh();
        let heights = (0..r.spindle).filter_map(|i| Some((i, mesh.node(i)?.0[2])));
        heights.fold(None, |low: Option<(usize, f64)>, next| match low {
            Some(l) if next.1 >= l.1 => low,
            _ => Some(next),
        })
    }

    /// The line that `PrintLowestNode` writes to the console.
    pub fn lowest_node_text(&self) -> Option<String> {
        let (index, height) = self.lowest_node()?;
        Some(format!(
            "[Tire node   ] lowest node:    index = {index}  height = {}\n",
            print_number(height)
        ))
    }

    /// The lines of `PrintContactData` for the last forces of the terrain.
    pub fn contact_text(&self) -> String {
        let mut text = String::from("[Tire node   ] contact forces\n");
        for (i, f) in self.forces.vidx.iter().zip(&self.forces.vforce) {
            let [x, y, z] = [f.x, f.y, f.z].map(print_number);
            text += &format!("  id = {i}  force = {x}  {y}  {z}\n");
        }
        text
    }

    /// `OutputData` at the present state, after `initialize_tire`: the lines of
    /// `results.dat`, `mesh_info.dat`, the coordinates and velocities of all
    /// nodes, and the spindle force with the forces of the terrain.
    pub fn output(&self) -> Option<TireFiles> {
        Some(TireFiles {
            results: tire_results(&self.spindle()?, self.time(), self.spec.tire_radius)?,
            mesh_info: self.mesh_info()?,
            mesh_state: self.mesh_state()?,
            terrain_force: self.force_file()?,
        })
    }

    /// `WriteTireMeshInformation`.
    fn mesh_info(&self) -> Option<String> {
        let elements = &self.running.as_ref()?.connectivity;
        let count = i64::try_from(elements.len()).ok()?;
        let mut csv = CsvWriter::new(" ")?;
        csv.text("\n Connectivity ")?
            .int(count)?
            .int(5 * count)?
            .endl()?;
        for e in elements {
            for &n in e {
                csv.int(i64::try_from(n).ok()?)?;
            }
            csv.endl()?;
        }
        Some(csv.file_text(""))
    }

    /// The time and `WriteTireStateInformation`: the numbers of nodes,
    /// coordinates and velocities, then the values.
    fn mesh_state(&self) -> Option<String> {
        let r = self.running.as_ref()?;
        let mesh = r.stepper.integrable().mesh();
        let (mut x, mut v) = (Vec::new(), Vec::new());
        for (position, velocity) in (0..r.spindle).filter_map(|i| mesh.node(i)) {
            x.extend_from_slice(position);
            v.extend_from_slice(velocity);
        }
        let mut csv = CsvWriter::new(" ")?;
        csv.real(self.time())?.endl()?;
        for n in [r.spindle, x.len(), v.len()] {
            csv.int(i64::try_from(n).ok()?)?;
        }
        csv.endl()?;
        for &value in x.iter().chain(&v) {
            csv.real(value)?.endl()?;
        }
        Some(csv.file_text(""))
    }

    /// The time and `WriteTireTerrainForces`.
    fn force_file(&self) -> Option<String> {
        let force = self.rim_reaction()?;
        let mut csv = CsvWriter::new(" ")?;
        csv.real(self.time())?.endl()?;
        for v in [force.point, force.force, force.moment] {
            csv.vec3(v)?.endl()?;
        }
        csv.int(i64::try_from(self.forces.vidx.len()).ok()?)?
            .endl()?;
        for (&i, &f) in self.forces.vidx.iter().zip(&self.forces.vforce) {
            csv.int(i64::from(i))?.vec3(f)?.endl()?;
        }
        Some(csv.file_text(""))
    }
}

fn gravity() -> Vec3 {
    Vec3::new(0., 0., GRAVITY)
}

impl Tire for FlexibleTire {
    fn interface(&self) -> InterfaceType {
        InterfaceType::Mesh
    }

    /// `InitializeTire`, once: build the tire around the spindle at `location`.
    fn initialize_tire(&mut self, location: Vec3) -> Result<(), CosimError> {
        if self.running.is_some() {
            return Err(CosimError::Phase("tire already initialized"));
        }
        self.running = Some(Box::new(self.start(location)?));
        Ok(())
    }

    fn mass(&self) -> f64 {
        self.running.as_ref().map_or(0., |r| r.mass)
    }

    fn radius(&self) -> f64 {
        self.spec.tire_radius
    }

    fn width(&self) -> f64 {
        self.spec.width
    }

    fn geometry(&self) -> CosimGeometry {
        CosimGeometry {
            materials: vec![self.material],
            meshes: self.running.iter().map(|r| r.geometry.clone()).collect(),
            ..CosimGeometry::default()
        }
    }

    fn set_spindle_mass(&mut self, mass: f64) -> Result<(), CosimError> {
        let own_weight = if self.weighs() { Vec3::ZERO } else { gravity() };
        let r = running(&mut self.running)?;
        let weight = own_weight * mass;
        let mesh = r.stepper.integrable_mut().mesh_mut();
        mesh.set_node_mass(r.spindle, mass, SPINDLE_INERTIA)
            .and_then(|_| mesh.set_force(r.spindle, [weight.x, weight.y, weight.z]))
            .map_err(|_| invalid("invalid spindle mass"))
    }

    fn apply_spindle_state(&mut self, state: &BodyState) -> Result<(), CosimError> {
        let refused = invalid("invalid spindle state");
        if !state.valid() {
            return Err(refused);
        }
        let r = running(&mut self.running)?;
        let mesh = r.stepper.integrable_mut().mesh_mut();
        let q = state.rot;
        let w = q.conjugate().rotate(state.ang_vel);
        let (p, v) = (state.pos, state.lin_vel);
        let a = mesh.node_acceleration(r.spindle).unwrap_or_default();
        mesh.set_node_state(
            r.spindle,
            &[p.x, p.y, p.z, q.w, q.x, q.y, q.z],
            &[v.x, v.y, v.z, w.x, w.y, w.z],
            &a,
        )
        .map_err(|_| refused)
    }

    fn load_mesh_state(&self) -> MeshState {
        let Some(r) = &self.running else {
            return MeshState::default();
        };
        let mesh = r.stepper.integrable().mesh();
        let first = |a: &[f64]| Vec3::new(a[0], a[1], a[2]);
        let nodes = r.order.iter().filter_map(|&n| mesh.node(n));
        let (vpos, vvel) = nodes.map(|(x, v)| (first(x), first(v))).unzip();
        MeshState { vpos, vvel }
    }

    /// `InputSimpleForces`: the forces replace those of the last exchange, and
    /// the forces on one vertex add up.
    fn apply_mesh_forces(&mut self, contact: &MeshContact) -> Result<(), CosimError> {
        let r = running(&mut self.running)?;
        if contact.vidx.len() != contact.vforce.len() {
            return Err(invalid("mesh contact needs one force per index"));
        }
        let mut sums = vec![Vec3::ZERO; r.order.len()];
        for (&i, &f) in contact.vidx.iter().zip(&contact.vforce) {
            let sum = usize::try_from(i).ok().and_then(|i| sums.get_mut(i));
            *sum.ok_or(invalid("force on an unknown vertex"))? += f;
        }
        if !sums.iter().all(|f| f.is_finite()) {
            return Err(invalid("vertex forces must be finite"));
        }
        let mesh = r.stepper.integrable_mut().mesh_mut();
        for (&node, f) in r.order.iter().zip(&sums) {
            mesh.set_force(node, [f.x, f.y, f.z])
                .map_err(|_| invalid("vertex forces must be finite"))?;
        }
        self.forces = contact.clone();
        Ok(())
    }

    fn load_spindle_force(&self) -> TerrainForce {
        self.rim_reaction().unwrap_or_default()
    }

    /// Steps of at most `step_size` until the co-simulation step ends. A step
    /// that fails gives the state before the call back.
    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        if step_size < SMALLEST_STEP {
            return Err(invalid("a step below 1e-8 s does not move the tire"));
        }
        let steps = heavy_substeps(step_size, self.step_size)?;
        let r = running(&mut self.running)?;
        let before = r.stepper.integrable().save();
        for h in steps.into_iter().filter(|&h| h >= SMALLEST_STEP) {
            let refreshed = r.stepper.integrable_mut().start_step(h);
            if refreshed.is_err() || r.stepper.advance(h).is_err() {
                r.stepper.integrable_mut().restore(&before);
                return Err(invalid("the step of the flexible tire failed"));
            }
        }
        if !r.held.is_empty() {
            let mesh = r.stepper.integrable().mesh();
            for ((held, c), &links) in r.held.iter_mut().zip(&r.rim).zip(&r.rim_links) {
                *held = rim_reaction(mesh, r.spindle, c, links).unwrap_or_default();
            }
        }
        Ok(())
    }
}

fn running(r: &mut Option<Box<Running>>) -> Result<&mut Running, CosimError> {
    r.as_deref_mut()
        .ok_or(CosimError::Phase("the tire is not initialized"))
}

impl FlexibleTire {
    /// `ChDeformableTire::WriteCheckpoint` in ASCII component format.
    /// The calling vehicle owns the spindle and must restore it separately.
    pub fn write_checkpoint(&self) -> Option<String> {
        let r = self.running.as_ref()?;
        r.stepper
            .integrable()
            .mesh()
            .write_tire_component(r.spindle)
    }

    /// `ChDeformableTire::ReadCheckpoint`. Requires the same initialized
    /// tire. Rejects malformed or mismatched state before replacing the mesh.
    pub fn read_checkpoint(&mut self, text: &str) -> Result<(), CosimError> {
        let r = running(&mut self.running)?;
        r.stepper
            .integrable_mut()
            .mesh_mut()
            .read_tire_component(r.spindle, text)
            .ok_or(invalid("invalid tire component checkpoint"))
    }
}
