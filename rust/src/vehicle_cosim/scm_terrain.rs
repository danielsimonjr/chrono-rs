//! `ChVehicleCosimTerrainNodeSCM`: a Soil Contact Model patch `length` x
//! `width` centred at (length / 2, 0, 0) with its surface at z = 0, and the
//! proxies of the interacting objects. With the BODY interface an object has
//! one free proxy body that carries its contact geometry, and the SCM grid
//! ([crate::scm::Grid]) gives the soil force and torque on it
//! (`GetContactForceBody`) at the start of every terrain step. The soil rays
//! go through the collision shapes of the proxies ([System::ray_hit]): a mesh
//! is thickened by the proxy contact radius, and a cylinder or sphere is met
//! by the single-precision convex cast of Bullet. With the MESH interface an object is a deformable surface
//! of the grid, and the soil gives the force on each of its vertices
//! (`GetContactForceNode`).
//!
//! The grid runs in co-simulation mode: the soil forces do not act on the
//! proxies, which fall freely between exchanges, nor on the obstacles.
//! Obstacles touch the proxy bodies with SMC contact; they do not touch the
//! mesh surfaces. Units are SI.

use super::chrono_terrain::{
    typed_spec, ChronoTerrainType, ObstacleFrame, RigidObstacle, MAX_OBSTACLES,
};
use super::nodes::{substeps, Terrain, TerrainSetup};
use super::rigid_terrain::proxy_body;
use super::{
    BodyState, CosimError, CosimGeometry, InterfaceType, MeshContact, MeshState, TerrainForce,
    GRAVITY,
};
use crate::chrono_io::csv::CsvWriter;
use crate::cxx_text::general;
use crate::geometry::CollisionMesh;
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{MeshContactMode, Smc, System};
use crate::scm::{ActiveDomain, Grid, MAX_NODE_LEVELS};
use crate::soil::Soil;
use crate::synchrono::messages::NodeLevel;

/// `ChVehicleCosimTerrainNodeSCM` (SMC system).
#[derive(Clone, Debug)]
pub struct ScmTerrain {
    /// Patch length (X) and width (Y), in m.
    pub length: f64,
    pub width: f64,
    /// Requested grid spacing (`SetPropertiesSCM`), in m.
    pub spacing: f64,
    pub soil: Soil,
    /// Collision margin of proxy meshes for the soil rays, in m.
    pub proxy_radius: f64,
    /// Integration step of the terrain system (`SetStepSize`), in s.
    pub step_size: f64,
    /// `SetNumThreads`: the Chrono count of [System::set_num_threads], which
    /// the system keeps. The soil and the bodies step on one thread.
    pub num_threads: i32,
    /// Reproduce the compiled C++: those of
    /// [crate::scm::Grid::set_compiled_quirks]; the node reads a received
    /// mesh state, and lists the forces, in the order in which the vertices
    /// appear in the faces, not by vertex index; and with an obstacle the
    /// rays do not look for the mesh surfaces outside the box of an obstacle.
    pub compiled_quirks: bool,
    obstacles: Vec<RigidObstacle>,
    checkpoint: Option<Vec<NodeLevel>>,
    system: Option<System>,
    grid: Option<Grid>,
    obstacle_bodies: Vec<ObstacleFrame>,
    proxies: Vec<usize>,
    // The vertex of each entry of a mesh state, for each mesh object.
    surfaces: Vec<Surface>,
    forces: Vec<TerrainForce>,
}

/// A mesh object: its undeformed vertices, its faces and the vertex that
/// each entry of a mesh state belongs to.
#[derive(Clone, Debug)]
pub(super) struct Surface {
    pub(super) vertices: Vec<Vec3>,
    pub(super) faces: Vec<[usize; 3]>,
    pub(super) order: Vec<usize>,
}

fn spec_error() -> CosimError {
    CosimError::Invalid("SCM terrain specification")
}

impl ScmTerrain {
    /// `ChVehicleCosimTerrainNodeSCM(length, width)`: default soil, spacing
    /// 0.1 m and proxy radius 5 mm.
    pub fn new(length: f64, width: f64) -> Option<Self> {
        let ok = |x: f64| x.is_finite() && x > 0.;
        (ok(length) && ok(width)).then(|| Self {
            length,
            width,
            spacing: 0.1,
            soil: Soil::default(),
            proxy_radius: 5e-3,
            step_size: 1e-4,
            num_threads: 1,
            compiled_quirks: false,
            obstacles: Vec::new(),
            checkpoint: None,
            system: None,
            grid: None,
            obstacle_bodies: Vec::new(),
            proxies: Vec::new(),
            surfaces: Vec::new(),
            forces: Vec::new(),
        })
    }

    /// `ChVehicleCosimTerrainNodeSCM(specfile)`: the text of an SCM terrain
    /// specification such as `data/vehicle/cosim/terrain/scm_soft.json`, at
    /// most [super::MAX_SPEC_BYTES]. "Fix proxies" is read and ignored: SCM proxies
    /// are always free, as in the C++.
    pub fn from_json(text: &str) -> Result<Self, CosimError> {
        let (d, [length, width]) =
            typed_spec(text, ChronoTerrainType::Scm).map_err(|_| spec_error())?;
        let mut t = Self::new(length, width).ok_or_else(spec_error)?;
        t.spacing = d.number("Grid spacing").ok_or_else(spec_error)?;
        let p = d.object("Soil parameters").ok_or_else(spec_error)?;
        let n = |k: &str| p.number(k).ok_or_else(spec_error);
        t.soil = Soil {
            k_phi: n("Bekker Kphi")?,
            k_c: n("Bekker Kc")?,
            n: n("Bekker n exponent")?,
            cohesion: n("Mohr cohesive limit")?,
            friction_deg: n("Mohr friction limit")?,
            janosi: n("Janosi shear coefficient")?,
            elastic: n("Elastic stiffness")?,
            damping: n("Damping")?,
        };
        let s = d.object("Simulation settings").ok_or_else(spec_error)?;
        t.proxy_radius = s.number("Proxy contact radius").ok_or_else(spec_error)?;
        s.boolean("Fix proxies").ok_or_else(spec_error)?;
        t.validate()?;
        Ok(t)
    }

    fn validate(&self) -> Result<(), CosimError> {
        let positive = |x: f64| x.is_finite() && x > 0.;
        let ok = positive(self.length)
            && positive(self.width)
            && positive(self.spacing)
            && self.soil.valid()
            && self.proxy_radius.is_finite()
            && self.proxy_radius >= 0.
            && positive(self.step_size);
        ok.then_some(()).ok_or_else(spec_error)
    }

    /// The SCM grid of `SCMTerrain::Initialize(length, width, spacing)`:
    /// 2 nx + 1 by 2 ny + 1 nodes with nx = ceil(length / 2 / spacing),
    /// ny = ceil(width / 2 / spacing) and the spacing length / (2 nx).
    pub fn grid(&self) -> Result<Grid, CosimError> {
        let nx = (self.length / 2. / self.spacing).ceil();
        let ny = (self.width / 2. / self.spacing).ceil();
        let nodes = (2. * nx + 1.) * (2. * ny + 1.);
        if !nodes.is_finite() || nodes > (1u64 << 18) as f64 {
            return Err(CosimError::Invalid("SCM grid above 2^18 nodes"));
        }
        let delta = self.length / (2. * nx);
        let origin = Vec3::new(-nx * delta, -ny * delta, 0.);
        let frame = Frame::new(Vec3::new(self.length / 2., 0., 0.), Quat::IDENTITY);
        Grid::new(
            origin,
            2 * nx as usize + 1,
            2 * ny as usize + 1,
            delta,
            self.soil,
        )
        .and_then(|g| g.with_reference_frame(frame))
        .ok_or_else(spec_error)
    }

    /// `GetType` of the Chrono terrain nodes.
    pub fn terrain_type(&self) -> ChronoTerrainType {
        ChronoTerrainType::Scm
    }

    pub fn system(&self) -> Option<&System> {
        self.system.as_ref()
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

    /// `SetInputFromCheckpoint`: the text of a file that
    /// [Self::write_checkpoint] wrote. The initialization gives the listed
    /// grid nodes their heights, and starts from time zero. False, with the
    /// terrain unchanged, for an initialized terrain, a text that is no
    /// checkpoint, or one of more than [MAX_NODE_LEVELS] nodes.
    pub fn set_checkpoint(&mut self, text: &str) -> bool {
        let nodes = read_checkpoint(text).filter(|_| self.system.is_none());
        let ok = nodes.is_some();
        if ok {
            self.checkpoint = nodes;
        }
        ok
    }

    /// `WriteCheckpoint`: the time, the number of grid nodes that the rays
    /// have hit so far, then the lattice indices and the height of each, one
    /// node per line (`ChWriterCSV(" ")`: 6 significant digits, a space after
    /// each value). The nodes come in grid order; the C++ lists them in hash
    /// order. `None` before the initialization.
    pub fn write_checkpoint(&self) -> Option<String> {
        let sys = self.system.as_ref()?;
        let nodes = self.soil_grid()?.modified_nodes(true)?;
        let mut csv = CsvWriter::new(" ")?;
        csv.real(sys.time())?.endl()?;
        csv.int(i64::try_from(nodes.len()).ok()?)?.endl()?;
        for n in nodes {
            csv.int(n.x.into())?
                .int(n.y.into())?
                .real(n.level)?
                .endl()?;
        }
        Some(csv.file_text(""))
    }

    /// The text of the file `settings.info` that `Construct` writes.
    pub fn settings_info(&self) -> String {
        let d = |x: f64| general(x, 6);
        let s = &self.soil;
        format!(
            "System settings\n  Integration step size = {}\nPatch dimensions\n  X = {}  Y = {}\n  \
             spacing = {}\nTerrain material properties\n  Kphi = {}\n  Kc   = {}\n  n    = {}\n  \
             c    = {}\n  mu   = {}\n  J    = {}\n  Ke   = {}\n  Rd   = {}\n",
            d(self.step_size),
            d(self.length),
            d(self.width),
            d(self.spacing),
            d(s.k_phi),
            d(s.k_c),
            d(s.n),
            d(s.cohesion),
            d(s.friction_deg),
            d(s.janosi),
            d(s.elastic),
            d(s.damping),
        )
    }

    /// The soil after the initialization.
    pub fn soil_grid(&self) -> Option<&Grid> {
        self.grid.as_ref()
    }

    /// `UpdateRigidProxy`: the state of the proxy body of object `i`. False,
    /// with the terrain unchanged, for no such object, the MESH interface and
    /// an invalid state.
    pub fn move_body(&mut self, i: usize, state: &BodyState) -> bool {
        match (&mut self.system, self.proxies.get(i)) {
            (Some(sys), Some(&id)) if state.valid() => {
                Self::set_proxy(sys, id, state);
                true
            }
            _ => false,
        }
    }

    /// `UpdateMeshProxy`: the vertex positions and velocities of object `i`.
    /// False, with the terrain unchanged, for no such object, the BODY
    /// interface, another number of vertices, values that are not finite and
    /// positions that make no valid surface.
    pub fn move_mesh(&mut self, i: usize, state: &MeshState) -> bool {
        let (Some(grid), Some(s)) = (&mut self.grid, self.surfaces.get(i)) else {
            return false;
        };
        let n = s.vertices.len();
        if !state.valid(n) {
            return false;
        }
        let (mut p, mut v) = (vec![Vec3::ZERO; n], vec![Vec3::ZERO; n]);
        for (k, &vertex) in s.order.iter().enumerate() {
            p[vertex] = state.vpos[k];
            v[vertex] = state.vvel[k];
        }
        CollisionMesh::from_nodes(p, s.faces.clone())
            .is_some_and(|mesh| grid.move_surface(i, mesh, &v))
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

/// The nodes of a checkpoint text: a line that the C++ discards, a count and
/// one line per node.
fn read_checkpoint(text: &str) -> Option<Vec<NodeLevel>> {
    let mut lines = text.lines();
    lines.next()?;
    let count: usize = lines.next()?.split_whitespace().next()?.parse().ok()?;
    if count > MAX_NODE_LEVELS || count > text.len() {
        return None;
    }
    let mut nodes = Vec::with_capacity(count);
    for _ in 0..count {
        let mut fields = lines.next()?.split_whitespace();
        let x = fields.next()?.parse().ok()?;
        let y = fields.next()?.parse().ok()?;
        let level: f64 = fields.next()?.parse().ok()?;
        nodes.push(NodeLevel { x, y, level });
    }
    nodes.iter().all(|n| n.level.is_finite()).then_some(nodes)
}

/// The surface of a mesh object. The C++ numbers the vertices in the order in
/// which they appear in the faces, and takes that number for the index of a
/// vertex in the mesh state (`compiled_quirks`).
pub(super) fn mesh_surface(g: &CosimGeometry, compiled_quirks: bool) -> Option<Surface> {
    let mesh = g.meshes.first()?;
    let n = mesh.vertices.len();
    let index = |v: i32| usize::try_from(v).ok().filter(|&v| v < n);
    let faces = (mesh.face_vertices.iter())
        .map(|f| Some([index(f[0])?, index(f[1])?, index(f[2])?]))
        .collect::<Option<Vec<_>>>()?;
    let mut order: Vec<usize> = (0..n).collect();
    if compiled_quirks {
        let mut seen = vec![false; n];
        order.clear();
        for &v in faces.iter().flatten() {
            if !std::mem::replace(&mut seen[v], true) {
                order.push(v);
            }
        }
        // A vertex of no face has no node in the C++, and here no force.
        order.extend((0..n).filter(|&v| !seen[v]));
    }
    Some(Surface {
        vertices: mesh.vertices.clone(),
        faces,
        order,
    })
}

/// The box of a geometry (`CalculateAABB`) as an active domain of `body`.
fn domain(body: usize, g: &CosimGeometry) -> Option<ActiveDomain> {
    let b = g.bounds()?;
    Some(ActiveDomain {
        body,
        center: (b.min + b.max) * 0.5,
        dimensions: b.max - b.min,
    })
}

impl Terrain for ScmTerrain {
    fn init_height(&self) -> f64 {
        0.
    }

    fn supports_mesh(&self) -> bool {
        true
    }

    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
        self.validate()?;
        let bad = || CosimError::Invalid("unsupported proxy geometry");
        let limits = || CosimError::Invalid("SCM proxies above the mesh limits");
        let mut grid = self.grid()?;
        grid.set_cosimulation_mode(true);
        grid.set_compiled_quirks(self.compiled_quirks);
        if let Some(nodes) = &self.checkpoint {
            if !grid.set_modified_nodes(nodes) {
                return Err(CosimError::Invalid("SCM checkpoint node off the grid"));
            }
        }
        let mut sys = System::new(Vec3::new(0., 0., GRAVITY));
        sys.mesh_contact_mode = MeshContactMode::Scalar;
        sys.set_smc(Some(Smc::default()));
        sys.set_num_threads(self.num_threads, 1, 1);
        let mesh = setup.interface == Some(InterfaceType::Mesh);
        // The C++ casts the rays below the box of each proxy body and
        // obstacle. Without any box they look for every collision shape.
        let (mut proxies, mut surfaces) = (Vec::new(), Vec::new());
        for i in 0..setup.locations.len() {
            let shape = *setup.object_map.get(i).ok_or_else(bad)?;
            let geometry = setup.geometry.get(shape).ok_or_else(bad)?;
            if mesh {
                let s = mesh_surface(geometry, self.compiled_quirks).ok_or_else(bad)?;
                let faces = CollisionMesh::from_nodes(s.vertices.clone(), s.faces.clone());
                grid.add_surface(faces.ok_or_else(bad)?, self.proxy_radius, None)
                    .ok_or_else(limits)?;
                surfaces.push(s);
                continue;
            }
            let body = proxy_body(setup, i, self.proxy_radius)?;
            let id = sys.add_body(body);
            grid.add_body(id, None, None).ok_or_else(limits)?;
            if !grid.add_active_domain(domain(id, geometry).ok_or_else(bad)?) {
                return Err(limits());
            }
            proxies.push(id);
        }
        let mut obstacle_bodies = Vec::with_capacity(self.obstacles.len());
        for o in &self.obstacles {
            let (body, center) = o.body(self.proxy_radius, self.compiled_quirks)?;
            let id = sys.add_body(body);
            grid.add_body(id, None, None).ok_or_else(limits)?;
            let boxed = ActiveDomain {
                body: id,
                center: o.box_center - center,
                dimensions: o.box_dimensions,
            };
            if (!mesh || self.compiled_quirks) && !grid.add_active_domain(boxed) {
                return Err(limits());
            }
            obstacle_bodies.push(ObstacleFrame { id, center });
        }
        if setup.locations.is_empty() {
            return Err(CosimError::Invalid("SCM terrain needs a proxy"));
        }
        self.forces = vec![TerrainForce::default(); proxies.len()];
        self.proxies = proxies;
        self.surfaces = surfaces;
        self.obstacle_bodies = obstacle_bodies;
        self.system = Some(sys);
        self.grid = Some(grid);
        Ok(())
    }

    fn update_rigid_proxy(&mut self, i: usize, state: &BodyState) {
        self.move_body(i, state);
    }

    fn rigid_force(&mut self, i: usize) -> TerrainForce {
        let (Some(sys), Some(&id)) = (&self.system, self.proxies.get(i)) else {
            return TerrainForce::default();
        };
        TerrainForce {
            // The proxy has the state of the exchange already.
            point: sys.bodies()[id].position,
            ..self.forces[i]
        }
    }

    /// [ScmTerrain::move_mesh]; an invalid state is ignored.
    fn update_mesh_proxy(&mut self, i: usize, state: &MeshState) {
        self.move_mesh(i, state);
    }

    /// `GetForceMeshProxy`: the vertices of the loaded faces of object `i`
    /// with their soil forces, in ascending order; the C++ lists them in the
    /// order of their addresses.
    fn mesh_force(&mut self, i: usize) -> MeshContact {
        let (Some(grid), Some(s)) = (&self.grid, self.surfaces.get(i)) else {
            return MeshContact::default();
        };
        let forces = s.order.iter().enumerate();
        let loaded = forces.filter_map(|(k, &v)| Some((k as i32, grid.surface_force(i, v)?)));
        let (vidx, vforce) = loaded.unzip();
        MeshContact { vidx, vforce }
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        let (Some(sys), Some(grid)) = (&mut self.system, &mut self.grid) else {
            return Err(CosimError::Phase("SCM terrain not initialized"));
        };
        let failed = || CosimError::Invalid("SCM terrain step failed");
        for h in substeps(step_size, self.step_size)? {
            grid.observe(sys, h).ok_or_else(failed)?;
            sys.step(h).map_err(|_| failed())?;
        }
        for (f, &id) in self.forces.iter_mut().zip(&self.proxies) {
            let load = grid.body_load(id);
            *f = TerrainForce {
                point: Vec3::ZERO,
                force: load.force,
                moment: load.torque,
            };
        }
        Ok(())
    }
}
