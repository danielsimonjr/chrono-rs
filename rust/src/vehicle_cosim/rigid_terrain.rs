//! `ChVehicleCosimTerrainNodeRigid`: a fixed container box `length` x `width`
//! x 0.2 m with its top face at z = 0, optional free obstacles, and the
//! proxies of the interacting objects. With the BODY interface an object has
//! one proxy body that carries its contact geometry; with the MESH interface
//! it has one sphere of the proxy radius for each vertex of its mesh. The
//! proxies follow the state received at each exchange; the terrain node
//! returns the contact force and torque on each from the last integration
//! step (`GetContactForce`, `GetContactTorque`).
//!
//! With "Fix proxies" the C++ container is a 1 kg body welded to a fixed
//! ground and the proxies are fixed bodies. Chrono keeps the velocity of a
//! fixed body for the contact damping, while [System] treats fixed bodies as
//! at rest, so here fixed proxies are free bodies whose state is reset to the
//! received spindle state before every integration step. Smooth contact forces
//! are evaluated at the start of the step, so the force is that of the fixed
//! proxy. With NSC contact fixed proxies are refused: both sides of a contact
//! are held then, so that a penetration has no solution and the C++ returns
//! whatever its solver holds after the last iteration. Units are SI.

use super::chrono_terrain::{
    typed_spec, ChronoTerrainType, ObstacleFrame, RigidObstacle, MAX_OBSTACLES, TAG_OBSTACLES,
};
use super::nodes::{substeps, Terrain, TerrainSetup};
use super::{BodyState, CosimError, InterfaceType, MeshContact, MeshState, TerrainForce, GRAVITY};
use crate::chrono_io::utils::{
    write_visualization_assets, AssetBody, AssetGeometry, AssetShape, CollisionShape,
};
use crate::cxx_text::general;
use crate::geometry::CollisionMesh;
use crate::joints::{Joint, Solver};
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::utils::ContactMaterial;
use crate::physics::contact_material::ContactMethod;
use crate::physics::{
    Body, HertzMaterial, Material, MeshContactMode, Nsc, Smc, SmcMaterial, SmcModel, System,
};
use crate::surface::TriangleMesh;

/// Collision margin of Bullet boxes in Chrono (`ChCollisionModel` default), in m.
const BOX_MARGIN: f64 = 0.01;
/// Height of the box of the container, below z = 0, in m.
const CONTAINER_HEIGHT: f64 = 0.2;
/// Most vertices of all mesh objects together, one proxy body each. A step
/// fails for thousands of vertices closer to each other than the proxy radius:
/// their overlaps exceed the visits that the broadphase allows.
pub const MAX_MESH_PROXIES: usize = 1 << 14;

/// Material of the terrain surface (`ChContactMaterialSMC`, or with NSC
/// contact the friction and restitution of `ChContactMaterialNSC`). Chrono
/// stores single precision, so the values are rounded to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainMaterial {
    pub friction: f64,
    pub restitution: f64,
    /// Young modulus in Pa and Poisson ratio.
    pub young: f64,
    pub poisson: f64,
    /// Stiffness (N/m) and damping (N s/m) coefficients.
    pub kn: f64,
    pub gn: f64,
    pub kt: f64,
    pub gt: f64,
}

impl Default for TerrainMaterial {
    /// `ChContactMaterialSMC` defaults.
    fn default() -> Self {
        Self {
            friction: 0.6,
            restitution: 0.4,
            young: 2e5,
            poisson: 0.3,
            kn: 2e5,
            gn: 40.,
            kt: 2e5,
            gt: 20.,
        }
    }
}

/// Tangential displacement model of `ChSystemSMC`, shared with the physical SMC law.
pub use crate::physics::TangentialModel;

/// `ChVehicleCosimTerrainNodeRigid`.
#[derive(Clone, Debug)]
pub struct RigidTerrain {
    /// Patch length (X) and width (Y), in m.
    pub length: f64,
    pub width: f64,
    pub method: ContactMethod,
    /// `SetMaterialSurface`.
    pub material: TerrainMaterial,
    pub model: SmcModel,
    pub tangential: TangentialModel,
    pub use_material_properties: bool,
    /// `SetProxyContactRadius`: radius of the vertex proxies and sweep radius
    /// of the proxy and obstacle meshes, in m.
    pub proxy_radius: f64,
    /// `SetProxyFixed`.
    pub fixed_proxies: bool,
    /// Integration step of the terrain system (`SetStepSize`), in s.
    pub step_size: f64,
    /// Reproduce the compiled C++: "PlainCoulomb" in a specification file
    /// selects Hertz (the reader tests "Hertz" twice). For NSC nodes this
    /// also selects the historical APGD search if APGD is requested.
    pub compiled_quirks: bool,
    obstacles: Vec<RigidObstacle>,
    system: Option<System>,
    obstacle_bodies: Vec<ObstacleFrame>,
    // First proxy of each object, and the end of the last: with the MESH
    // interface an object has one proxy for each vertex.
    first: Vec<usize>,
    mesh: bool,
    proxies: Vec<usize>,
    states: Vec<BodyState>,
    forces: Vec<TerrainForce>,
}

impl Default for RigidTerrain {
    fn default() -> Self {
        Self {
            length: 0.,
            width: 0.,
            method: ContactMethod::Smc,
            material: TerrainMaterial::default(),
            model: SmcModel::Hertz,
            tangential: TangentialModel::OneStep,
            use_material_properties: true,
            proxy_radius: 0.01,
            fixed_proxies: false,
            step_size: 1e-4,
            compiled_quirks: false,
            obstacles: Vec::new(),
            system: None,
            obstacle_bodies: Vec::new(),
            first: Vec::new(),
            mesh: false,
            proxies: Vec::new(),
            states: Vec::new(),
            forces: Vec::new(),
        }
    }
}

fn spec_error() -> CosimError {
    CosimError::Invalid("rigid terrain specification")
}

impl RigidTerrain {
    /// `ChVehicleCosimTerrainNodeRigid(length, width, SMC)`.
    pub fn new(length: f64, width: f64) -> Option<Self> {
        Self::with_method(length, width, ContactMethod::Smc)
    }

    /// `ChVehicleCosimTerrainNodeRigid(length, width, method)`.
    pub fn with_method(length: f64, width: f64, method: ContactMethod) -> Option<Self> {
        let ok = |x: f64| x.is_finite() && x > 0.;
        (ok(length) && ok(width)).then(|| Self {
            length,
            width,
            method,
            ..Self::default()
        })
    }

    /// `ChVehicleCosimTerrainNodeRigid(specfile, SMC)`: the text of a RIGID
    /// terrain specification such as `data/vehicle/cosim/terrain/rigid.json`.
    /// Rejects texts above [super::MAX_SPEC_BYTES], missing or nonpositive
    /// dimensions and invalid materials. Unknown model names keep the
    /// defaults, as in the C++.
    pub fn from_json(text: &str, compiled_quirks: bool) -> Result<Self, CosimError> {
        Self::from_json_with(text, ContactMethod::Smc, compiled_quirks)
    }

    /// [Self::from_json] for the contact method `method`. NSC contact takes
    /// the friction and the restitution of the material, and none of the
    /// contact models.
    pub fn from_json_with(
        text: &str,
        method: ContactMethod,
        compiled_quirks: bool,
    ) -> Result<Self, CosimError> {
        let (d, [length, width]) =
            typed_spec(text, ChronoTerrainType::Rigid).map_err(|_| spec_error())?;
        let mut t = Self::with_method(length, width, method).ok_or_else(spec_error)?;
        t.compiled_quirks = compiled_quirks;
        let m = d.object("Material properties").ok_or_else(spec_error)?;
        let n = |k: &str| m.number(k).ok_or_else(spec_error);
        t.material = TerrainMaterial {
            friction: n("Coefficient of friction")?,
            restitution: n("Coefficient of restitution")?,
            young: n("Young modulus")?,
            poisson: n("Poisson ratio")?,
            kn: n("Kn")?,
            gn: n("Gn")?,
            kt: n("Kt")?,
            gt: n("Gt")?,
        };
        let s = d.object("Simulation settings").ok_or_else(spec_error)?;
        match s.string("Normal contact model").ok_or_else(spec_error)? {
            "Hertz" => t.model = SmcModel::Hertz,
            "Hooke" => t.model = SmcModel::Hooke,
            "Flores" => t.model = SmcModel::Flores,
            "PlainCoulomb" if !compiled_quirks => t.model = SmcModel::PlainCoulomb,
            _ => {}
        }
        match s
            .string("Tangential displacement model")
            .ok_or_else(spec_error)?
        {
            "MultiStep" => t.tangential = TangentialModel::MultiStep,
            "OneStep" => t.tangential = TangentialModel::OneStep,
            "None" => t.tangential = TangentialModel::None,
            _ => {}
        }
        t.use_material_properties = s
            .boolean("Use material properties")
            .ok_or_else(spec_error)?;
        t.proxy_radius = s.number("Proxy contact radius").ok_or_else(spec_error)?;
        t.fixed_proxies = s.boolean("Fix proxies").ok_or_else(spec_error)?;
        t.validate()?;
        Ok(t)
    }

    fn validate(&self) -> Result<(), CosimError> {
        let m = &self.material;
        let hertz = HertzMaterial {
            young: m.young,
            poisson: m.poisson,
        };
        let coefficients = [m.kn, m.gn, m.kt, m.gt];
        let ok = self.length.is_finite()
            && self.length > 0.
            && self.width.is_finite()
            && self.width > 0.
            && m.friction.is_finite()
            && m.friction >= 0.
            && (0.0..=1.0).contains(&m.restitution)
            && hertz.valid()
            && coefficients.iter().all(|c| c.is_finite() && *c >= 0.)
            && self.proxy_radius.is_finite()
            && self.proxy_radius >= 0.
            && self.step_size.is_finite()
            && self.step_size > 0.;
        if !ok {
            return Err(spec_error());
        }
        if self.method == ContactMethod::Nsc && self.fixed_proxies {
            return Err(CosimError::Invalid(
                "NSC contact does not support fixed proxies",
            ));
        }
        Ok(())
    }

    /// `GetType` of the Chrono terrain nodes.
    pub fn terrain_type(&self) -> ChronoTerrainType {
        ChronoTerrainType::Rigid
    }

    pub fn system(&self) -> Option<&System> {
        self.system.as_ref()
    }

    /// `GetSystem`, to choose the solver of an NSC system after
    /// initialization. `None` before.
    pub fn system_mut(&mut self) -> Option<&mut System> {
        self.system.as_mut()
    }

    /// Proxy body of object `i` in [Self::system]; of its first vertex with
    /// the MESH interface.
    pub fn proxy(&self, i: usize) -> Option<usize> {
        self.proxies.get(*self.first.get(i)?).copied()
    }

    /// `AddRigidObstacle`, before the initialization. An error, with the
    /// terrain unchanged, for an invalid obstacle, more than
    /// [MAX_OBSTACLES] and an initialized terrain.
    pub fn add_obstacle(&mut self, obstacle: RigidObstacle) -> Result<(), CosimError> {
        if self.system.is_some() || self.obstacles.len() >= MAX_OBSTACLES {
            return Err(CosimError::Phase("no more terrain obstacles"));
        }
        obstacle.body(self.proxy_radius, self.compiled_quirks)?;
        self.obstacles.push(obstacle);
        Ok(())
    }

    /// State of obstacle `k`: the pose of its mesh axes, and the velocities
    /// in world axes. `None` before the initialization.
    pub fn obstacle(&self, k: usize) -> Option<BodyState> {
        RigidObstacle::state(self.system.as_ref()?, *self.obstacle_bodies.get(k)?)
    }

    /// Set the state of obstacle `k`. False, with the terrain unchanged, for
    /// an invalid state or no such obstacle.
    pub fn set_obstacle(&mut self, k: usize, state: &BodyState) -> bool {
        match (&mut self.system, self.obstacle_bodies.get(k)) {
            (Some(sys), Some(&id)) => RigidObstacle::set_state(sys, id, state),
            _ => false,
        }
    }

    /// `GetNumContacts`: the contacts of the last integration step.
    pub fn num_contacts(&self) -> usize {
        let sys = self.system.as_ref();
        sys.map_or(0, |s| s.contact_reports().len())
    }

    /// The text of the file `settings.info` that `Construct` writes.
    pub fn settings_info(&self) -> String {
        // Values that Chrono keeps in single precision, and in double.
        let f = |x: f64| general(f64::from(x as f32), 6);
        let d = |x: f64| general(x, 6);
        let m = &self.material;
        let smc = self.method == ContactMethod::Smc;
        let mut t = format!(
            "System settings\n   Integration step size = {}\n   Contact method = {}\n\
             Patch dimensions\n   X = {}  Y = {}\nTerrain material properties\n   \
             Coefficient of friction    = {}\n   Coefficient of restitution = {}\n",
            d(self.step_size),
            if smc { "SMC" } else { "NSC" },
            d(self.length),
            d(self.width),
            f(m.friction),
            f(m.restitution),
        );
        if smc {
            t += &format!(
                "   Young modulus              = {}\n   Poisson ratio              = {}\n   \
                 Adhesion force             = 0\n   Kn = {}\n   Gn = {}\n   Kt = {}\n   Gt = {}\n",
                f(m.young),
                f(m.poisson),
                f(m.kn),
                f(m.gn),
                f(m.kt),
                f(m.gt),
            );
        } else {
            t += "   Cohesion force             = 0\n";
        }
        t + &format!(
            "Proxy body properties\n   proxies fixed? {}\n   proxy contact radius = {}\n",
            if self.fixed_proxies { "YES" } else { "NO" },
            d(self.proxy_radius),
        )
    }

    /// The file `visualization/vis_N.dat` of `OutputVisualizationData`: the
    /// pose and the box of the container, then the pose and the mesh name of
    /// each obstacle. `id` is the `GetIdentifier` of the container; the other
    /// bodies follow in the order of their construction. None before the
    /// initialization and for identifiers above the largest i32.
    pub fn visualization_file(&self, id: i32) -> Option<String> {
        let sys = self.system.as_ref()?;
        let container = self.proxies.len();
        let b = sys.body(container)?;
        let mut bodies = vec![AssetBody {
            id,
            active: !b.fixed,
            frame: Frame::IDENTITY,
            shapes: vec![AssetShape {
                frame: Frame::new(b.position, b.orientation),
                color: None,
                geometry: AssetGeometry::Solid(CollisionShape::Box {
                    half_lengths: Vec3::new(self.length, self.width, CONTAINER_HEIGHT) * 0.5,
                }),
            }],
        }];
        for (o, &body) in self.obstacles.iter().zip(&self.obstacle_bodies) {
            let id = id.checked_add(i32::try_from(body.id - container).ok()?)?;
            bodies.push(o.asset(id, &RigidObstacle::state(sys, body)?));
        }
        write_visualization_assets(&bodies, &[], |_| true, true, ",")
    }

    fn terrain_surface(&self, body: &mut Body) {
        let f = |x: f64| x as f32;
        let m = &self.material;
        let surface = ContactMaterial {
            mu: f(m.friction),
            cr: f(m.restitution),
            young: f(m.young),
            poisson: f(m.poisson),
            kn: f(m.kn),
            gn: f(m.gn),
            kt: f(m.kt),
            gt: f(m.gt),
        };
        tire_surface(body, &surface);
    }

    // The proxies of a mesh object: a sphere for each vertex, with an equal
    // share of the load.
    fn vertex_proxies(&self, setup: &TerrainSetup, i: usize) -> Result<Vec<Body>, CosimError> {
        let bad = || CosimError::Invalid("unsupported proxy geometry");
        let shape = *setup.object_map.get(i).ok_or_else(bad)?;
        let g = setup.geometry.get(shape).ok_or_else(bad)?;
        let load = *setup.load_mass.get(shape).ok_or_else(bad)?;
        // As in the C++, the first mesh is the shape of the object.
        let mesh = g.meshes.first().ok_or_else(bad)?;
        let material = usize::try_from(mesh.material).ok();
        let material = material.and_then(|k| g.materials.get(k)).ok_or_else(bad)?;
        let n = mesh.vertices.len();
        if !(1..=MAX_MESH_PROXIES).contains(&n) || self.proxy_radius <= 0. {
            return Err(bad());
        }
        let mass = load / n as f64;
        let mut body = Body::new(mass, Vec3::ZERO).map_err(|_| bad())?;
        body.radius = self.proxy_radius;
        body.inertia = Vec3::splat(0.4 * mass * self.proxy_radius * self.proxy_radius);
        tire_surface(&mut body, material);
        body.family = 1;
        body.mask = !(1 << 1);
        body.validate().map_err(|_| bad())?;
        Ok(vec![body; n])
    }

    /// `UpdateRigidProxy`: the state of the proxy body of object `i`. False,
    /// with the terrain unchanged, for no such object, the MESH interface and
    /// an invalid state.
    pub fn move_body(&mut self, i: usize, state: &BodyState) -> bool {
        let ok = !self.mesh && i < self.proxies.len() && state.valid();
        if ok {
            self.receive(i, *state);
        }
        ok
    }

    /// `UpdateMeshProxy`: the vertex positions and velocities of object `i`.
    /// False, with the terrain unchanged, for no such object, the BODY
    /// interface, another number of vertices and values that are not finite.
    pub fn move_mesh(&mut self, i: usize, state: &MeshState) -> bool {
        let Some(range) = self.range(i).filter(|_| self.mesh) else {
            return false;
        };
        if !state.valid(range.len()) {
            return false;
        }
        for (k, (&pos, &lin_vel)) in range.zip(state.vpos.iter().zip(&state.vvel)) {
            self.receive(
                k,
                BodyState {
                    pos,
                    lin_vel,
                    ..BodyState::default()
                },
            );
        }
        true
    }

    // Write the received state of a proxy, and keep it for fixed proxies.
    fn receive(&mut self, k: usize, state: BodyState) {
        if let (Some(sys), Some(&id)) = (&mut self.system, self.proxies.get(k)) {
            Self::set_proxy(sys, id, &state);
            self.states[k] = state;
        }
    }

    // First and end proxy of object `i`.
    fn range(&self, i: usize) -> Option<std::ops::Range<usize>> {
        Some(*self.first.get(i)?..*self.first.get(i + 1)?)
    }

    fn set_proxy(sys: &mut System, id: usize, s: &BodyState) {
        if let Some(b) = sys.body_mut(id) {
            b.position = s.pos;
            b.orientation = s.rot;
            b.velocity = s.lin_vel;
            b.angular_velocity = s.ang_vel;
        }
    }
}

/// Give `body` the contact material `m`.
pub(super) fn tire_surface(body: &mut Body, m: &ContactMaterial) {
    let f = f64::from;
    body.material = Material {
        friction: Some(f(m.mu)),
        restitution: Some(f(m.cr)),
        ..Material::default()
    };
    body.hertz_material = HertzMaterial {
        young: f(m.young),
        poisson: f(m.poisson),
    };
    body.smc_material = SmcMaterial {
        kn: f(m.kn),
        gn: f(m.gn),
        kt: f(m.kt),
        gt: f(m.gt),
        ..SmcMaterial::default()
    };
}

/// The proxy body of one tire geometry: a single triangle mesh, cylinder or
/// sphere (the shapes of the rigid, flexible and bypass tire nodes). The mass
/// is the load of the object's shape, as `ChVehicleCosimTerrainNodeSCM` reads
/// it: one per tire, or one for all track shoes. The rigid node reads
/// `m_load_mass[i]`, past the end of the single shoe mass for shoe 1 on.
pub(super) fn proxy_body(setup: &TerrainSetup, i: usize, radius: f64) -> Result<Body, CosimError> {
    let bad = CosimError::Invalid("unsupported proxy geometry");
    let shape = *setup.object_map.get(i).ok_or(bad.clone())?;
    let g = setup.geometry.get(shape).ok_or(bad.clone())?;
    let mass = *setup.load_mass.get(shape).ok_or(bad.clone())?;
    let location = setup.locations.get(i).copied().unwrap_or(Vec3::ZERO);
    let mut body = Body::new(mass, location).map_err(|_| bad.clone())?;
    let shapes = g.meshes.len() + g.cylinders.len() + g.spheres.len() + g.boxes.len();
    if shapes != 1 || g.hulls != 0 {
        return Err(bad);
    }
    let material = if let Some(m) = g.meshes.first() {
        let faces = m
            .face_vertices
            .iter()
            .map(|f| f.map(|v| usize::try_from(v).ok()))
            .map(|f| Some([f[0]?, f[1]?, f[2]?]))
            .collect::<Option<Vec<_>>>()
            .ok_or(bad.clone())?;
        let surface = TriangleMesh::new(m.vertices.clone(), faces).map_err(|_| bad.clone())?;
        body.mesh = Some(CollisionMesh::new(surface).ok_or(bad.clone())?);
        body.mesh_sweep_radius = radius;
        m.material
    } else if let Some(c) = g.cylinders.first() {
        body.cylinder =
            Some(crate::geometry::Cylinder::new(c.radius, c.length).ok_or(bad.clone())?);
        body.reference_to_com = Frame::new(c.pos, c.rot);
        body.compound = (body.reference_to_com != Frame::IDENTITY).then_some(Frame::IDENTITY);
        c.material
    } else if let Some(s) = g.spheres.first() {
        if s.pos != Vec3::ZERO {
            return Err(bad);
        }
        body.radius = s.radius;
        s.material
    } else {
        return Err(bad);
    };
    let m = usize::try_from(material)
        .ok()
        .and_then(|k| g.materials.get(k))
        .ok_or(bad)?;
    tire_surface(&mut body, m);
    body.set_safe_margin(Body::SAFE_MARGIN);
    // Proxies collide with the terrain only (family 1, not with family 1).
    body.family = 1;
    body.mask = !(1 << 1);
    Ok(body)
}

impl Terrain for RigidTerrain {
    fn init_height(&self) -> f64 {
        0.
    }

    fn supports_mesh(&self) -> bool {
        true
    }

    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
        self.validate()?;
        let mut sys = System::new(Vec3::new(0., 0., GRAVITY));
        sys.mesh_contact_mode = MeshContactMode::Scalar;
        let smc = self.method == ContactMethod::Smc;
        let model = Smc {
            model: self.model,
            use_material_properties: self.use_material_properties,
            // ChContactSMC has no history of its contacts and computes MultiStep as OneStep.
            one_step: self.tangential != TangentialModel::None,
            ..Smc::default()
        };
        let set = if smc {
            sys.set_smc(Some(model))
        } else {
            sys.set_nsc(Some(Nsc::default()))
        };
        if !set {
            return Err(spec_error());
        }
        if !smc {
            // The default solver of ChSystemNSC, 50 PSOR sweeps.
            sys.joint_solver = Solver::ChronoPsor;
            if self.compiled_quirks {
                sys.set_compiled_quirks(crate::physics::CompiledQuirks {
                    apgd_search: true,
                    ..sys.compiled_quirks()
                });
            }
        }
        // The C++ gives the proxies to the collision system first, and the
        // other bodies at the first step. Bullet takes pairs in that order.
        let mesh = setup.interface == Some(InterfaceType::Mesh);
        let (mut proxies, mut first) = (Vec::new(), vec![0]);
        for i in 0..setup.locations.len() {
            let bodies = if mesh {
                self.vertex_proxies(setup, i)?
            } else {
                vec![proxy_body(setup, i, self.proxy_radius)?]
            };
            if mesh && proxies.len() + bodies.len() > MAX_MESH_PROXIES {
                return Err(CosimError::Invalid("mesh objects above MAX_MESH_PROXIES"));
            }
            for body in bodies {
                proxies.push(sys.add_body(body));
            }
            first.push(proxies.len());
        }
        // The container: mass 1 kg, unit inertia, box below z = 0.
        let lengths = Vec3::new(self.length, self.width, CONTAINER_HEIGHT);
        let mut container = Body::cuboid(1., Vec3::new(self.length / 2., 0., -0.1), lengths)
            .map_err(|_| spec_error())?;
        container.inertia = Vec3::new(1., 1., 1.);
        container.mesh_box_margin = BOX_MARGIN;
        // The compiled container sits at the origin with the box off its center.
        container.compound = Some(Frame::new(-container.position, Quat::IDENTITY));
        self.terrain_surface(&mut container);
        container.set_tag(TAG_OBSTACLES);
        container.set_name("container");
        let c = sys.add_body(container);
        if self.fixed_proxies {
            let mut ground = Body::new(1., Vec3::ZERO).map_err(|_| spec_error())?;
            ground.fixed = true;
            let g = sys.add_body(ground);
            let weld = Joint::weld(g, c, sys.bodies()).ok_or_else(spec_error)?;
            sys.joints.push(weld);
        } else if let Some(b) = sys.body_mut(c) {
            b.fixed = true;
        }
        let mut obstacle_bodies = Vec::with_capacity(self.obstacles.len());
        for o in &self.obstacles {
            let (body, center) = o.body(self.proxy_radius, self.compiled_quirks)?;
            obstacle_bodies.push(ObstacleFrame {
                id: sys.add_body(body),
                center,
            });
        }
        self.states = proxies
            .iter()
            .map(|&id| {
                let b = &sys.bodies()[id];
                BodyState {
                    pos: b.position,
                    rot: Quat::IDENTITY,
                    ..BodyState::default()
                }
            })
            .collect();
        self.forces = vec![TerrainForce::default(); proxies.len()];
        self.proxies = proxies;
        self.first = first;
        self.mesh = mesh;
        self.obstacle_bodies = obstacle_bodies;
        self.system = Some(sys);
        Ok(())
    }

    fn update_rigid_proxy(&mut self, i: usize, state: &BodyState) {
        self.move_body(i, state);
    }

    fn rigid_force(&mut self, i: usize) -> TerrainForce {
        let force = self.forces.get(i).filter(|_| !self.mesh);
        force.copied().unwrap_or_default()
    }

    /// [RigidTerrain::move_mesh]; an invalid state is ignored.
    fn update_mesh_proxy(&mut self, i: usize, state: &MeshState) {
        self.move_mesh(i, state);
    }

    /// `GetForceMeshProxy`: the vertices of object `i` that carry a force of
    /// more than 1e-15 N, in ascending order.
    fn mesh_force(&mut self, i: usize) -> MeshContact {
        let range = self.range(i).filter(|_| self.mesh).unwrap_or(0..0);
        let forces = self.forces[range].iter().map(|f| f.force);
        let loaded = forces.enumerate().filter(|(_, f)| f.norm() > 1e-15);
        let (vidx, vforce) = loaded.map(|(k, f)| (k as i32, f)).unzip();
        MeshContact { vidx, vforce }
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        let Some(sys) = &mut self.system else {
            return Err(CosimError::Phase("rigid terrain not initialized"));
        };
        for h in substeps(step_size, self.step_size)? {
            if self.fixed_proxies {
                for (s, &id) in self.states.iter().zip(&self.proxies) {
                    Self::set_proxy(sys, id, s);
                }
            }
            sys.step(h)
                .map_err(|_| CosimError::Invalid("rigid terrain step failed"))?;
        }
        for (f, &id) in self.forces.iter_mut().zip(&self.proxies) {
            // The moment is about the center at the end of the step, which a
            // fixed proxy does not move.
            let load = sys.contact_wrench(id).unwrap_or_default();
            let moment = if self.fixed_proxies {
                sys.contact_load(id).unwrap_or_default().torque - load.couple
            } else {
                load.torque
            };
            *f = TerrainForce {
                point: Vec3::ZERO,
                force: load.force,
                moment,
            };
        }
        Ok(())
    }
}
