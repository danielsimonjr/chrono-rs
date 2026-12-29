//! `ChVehicleCosimTerrainNodeGranularSPH`: granular terrain as a continuum on
//! the SPH solver of [crate::sph::run] (`CRMTerrain`), a box patch centered at
//! (length / 2, 0) with its bottom at z = 0, or particles and boundary markers
//! at the grid points of two files. The spacing is twice the particle radius.
//! The scheme is RK2 with the default soil of `ChFsiFluidSystemSPH` (mu(I)
//! rheology, E = 1 MPa, nu = 0.3, mu_s = mu_2 = 0.7) and the density and the
//! cohesion of the node. The "SPH Parameters" and "Elastic SPH" sections of a
//! specification are not read: `SetPropertiesSPH` of the C++ stores the name
//! of the file and no code uses it.
//!
//! With the BODY interface an object is a fixed body with boundary markers in
//! its shapes; with the MESH interface it is a sheet of markers on its
//! triangles. Neither removes particles at the start; an obstacle, a free
//! body, does. Fluid and bodies step concurrently ([crate::fsi]): the fluid
//! sees a received state from the second step of an exchange on, and the force
//! on an object is that of the last step. Units are SI.
//!
//! Three defects of the compiled node are left out unless
//! [GranularSphTerrain::compiled_quirks] is set. It gives the obstacles and
//! the proxies contact shapes but its system no collision system, so nothing
//! touches. It reads the force of a mesh vertex where the FSI interface does
//! not write it, so a flexible object never gets one. And it leaves the mesh
//! proxies at the origin instead of their initial locations until the first
//! exchange, and reads a mesh state in the order in which the vertices appear
//! in the faces, as the SCM node does. Obstacles do not touch mesh objects.

use super::chrono_terrain::{
    patch_size, read_spec, ChronoTerrainType, ObstacleFrame, RigidObstacle, MAX_OBSTACLES,
};
use super::nodes::{heavy_substeps, Terrain, TerrainSetup};
use super::rigid_terrain::proxy_body;
use super::scm_terrain::{mesh_surface, Surface};
use super::{
    BodyState, CosimError, CosimGeometry, InterfaceType, MeshContact, MeshState, TerrainForce,
    GRAVITY,
};
use crate::chrono_io::utils::{write_visualization_assets, AssetGeometry};
use crate::color::Color;
use crate::cxx_text::general;
use crate::driver::{istream_double, istream_rows};
use crate::fea::contact::surface::{ContactSurface, SurfaceKind};
use crate::fea::contact::{ContactNode, NodeKind};
use crate::fsi::{FsiSystem, NodeState};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{Body, MeshContactMode, Smc, System};
use crate::sph::boundary::{Method, Problem as Physics};
use crate::sph::crm::{Rheology, Viscosity};
use crate::sph::problem::{
    box_side, BodyMesh, Error as ProblemError, Grid, ParticleProperties, Problem, RigidBody, Shape,
    ALL_SIDES,
};
use crate::sph::run::{Config, Granular, Integrator, System as Fluid};
use crate::sph::types::OutputLevel;
use crate::sph::{shifting, Eos, Kernel};

/// Most points of a path file.
pub const MAX_PATH_POINTS: usize = 1 << 12;
/// `color_meshes` of `ChBodyGeometry`.
const COLOR: Color = Color::new(0.5, 0.75, 0.75);
/// Radius (m) that sweeps the collision mesh of an obstacle.
const THICKNESS: f64 = 0.01;
/// Squared force (N²) up to which a vertex counts as not loaded.
const ZERO_FORCE: f64 = 1e-10;

fn spec_error() -> CosimError {
    CosimError::Invalid("terrain specification")
}

/// `ConstructionMethod` with its data.
#[derive(Clone, Debug)]
enum Patch {
    /// `PATCH`: length, width and depth.
    Box,
    /// `FILES`: the names of the particle, marker and path files, and the
    /// particles and markers once [GranularSphTerrain::set_patch_files] read
    /// them.
    Files {
        names: [String; 3],
        points: Option<Box<Problem>>,
    },
}

#[derive(Clone, Debug)]
struct Running {
    system: System,
    fsi: FsiSystem<Fluid>,
    /// Bodies in the system; their FSI bodies are the obstacles, then the
    /// proxies.
    obstacles: Vec<ObstacleFrame>,
    proxies: Vec<usize>,
    /// The mesh objects with the first of their nodes in the node table.
    surfaces: Vec<(usize, Surface)>,
}

/// `ChVehicleCosimTerrainNodeGranularSPH` (SMC system).
#[derive(Clone, Debug)]
pub struct GranularSphTerrain {
    /// Patch length (X), width (Y) and soil depth, in m; zero for a patch
    /// from files.
    pub length: f64,
    pub width: f64,
    pub depth: f64,
    /// `SetGranularMaterial`: particle radius (m), density (kg/m³) and
    /// cohesion (Pa).
    pub radius: f64,
    pub density: f64,
    pub cohesion: f64,
    /// Step of the fluid and of the bodies (`SetStepSize`), in s.
    pub step_size: f64,
    /// Reproduce the compiled C++ (see the module text), with the quirks of
    /// [Fluid::set_compiled_quirks].
    pub compiled_quirks: bool,
    patch: Patch,
    path: Vec<Vec3>,
    obstacles: Vec<RigidObstacle>,
    running: Option<Box<Running>>,
}

impl GranularSphTerrain {
    /// `ChVehicleCosimTerrainNodeGranularSPH(length, width, depth)` with its
    /// default material: radius 0.01 m, 2000 kg/m³, no cohesion. The compiled
    /// constructor leaves the construction method unset; this is a box patch.
    /// `None` for sizes that are not positive and finite.
    pub fn new(length: f64, width: f64, depth: f64) -> Option<Self> {
        let t = Self {
            length,
            width,
            depth,
            radius: 0.01,
            density: 2000.,
            cohesion: 0.,
            step_size: 1e-4,
            compiled_quirks: false,
            patch: Patch::Box,
            path: [0., length / 2., length]
                .map(|x| Vec3::new(x, 0., depth))
                .to_vec(),
            obstacles: Vec::new(),
            running: None,
        };
        t.validate().is_ok().then_some(t)
    }

    /// `ChVehicleCosimTerrainNodeGranularSPH(specfile)` with the text of a
    /// JSON specification of type GRANULAR_SPH. With "Patch data files" the
    /// texts of the files follow with [Self::set_patch_files]. An error for
    /// missing and invalid values.
    pub fn from_json(text: &str, compiled_quirks: bool) -> Result<Self, CosimError> {
        let d = read_spec(text)?.ok_or_else(spec_error)?;
        if d.string("Type").map(ChronoTerrainType::from_name)
            != Some(ChronoTerrainType::GranularSph)
        {
            return Err(spec_error());
        }
        let mut t = if let Some(files) = d.object("Patch data files") {
            let name = |key| files.string(key).map(str::to_owned).ok_or_else(spec_error);
            let mut t = Self::new(1., 1., 1.).ok_or_else(spec_error)?;
            (t.length, t.width, t.depth) = (0., 0., 0.);
            t.path.clear();
            t.patch = Patch::Files {
                names: [
                    name("SPH particles file")?,
                    name("BCE markers file")?,
                    name("Path file")?,
                ],
                points: None,
            };
            t
        } else {
            let [length, width] = patch_size(&d)?.ok_or_else(spec_error)?;
            let depth = d.object("Patch dimensions").and_then(|p| p.number("Depth"));
            Self::new(length, width, depth.ok_or_else(spec_error)?).ok_or_else(spec_error)?
        };
        let m = d.object("Granular material").ok_or_else(spec_error)?;
        t.radius = m.number("Radius").ok_or_else(spec_error)?;
        t.density = m.number("Density").ok_or_else(spec_error)?;
        t.cohesion = m.number("Cohesion").ok_or_else(spec_error)?;
        t.compiled_quirks = compiled_quirks;
        t.validate()?;
        Ok(t)
    }

    fn validate(&self) -> Result<(), CosimError> {
        let positive = |x: f64| x.is_finite() && x > 0.;
        let sizes = [self.length, self.width, self.depth];
        let ok = [self.radius, self.density, self.step_size]
            .into_iter()
            .all(positive)
            && positive(self.sound_speed())
            && self.cohesion.is_finite()
            && self.cohesion >= 0.
            && match self.patch {
                Patch::Box => sizes.into_iter().all(positive),
                Patch::Files { .. } => sizes == [0.; 3],
            };
        ok.then_some(()).ok_or_else(spec_error)
    }

    /// `GetType` of the Chrono terrain nodes.
    pub fn terrain_type(&self) -> ChronoTerrainType {
        ChronoTerrainType::GranularSph
    }

    /// The names in "Patch data files": particles, boundary markers and path.
    /// `None` for a box patch.
    pub fn patch_file_names(&self) -> Option<&[String; 3]> {
        match &self.patch {
            Patch::Box => None,
            Patch::Files { names, .. } => Some(names),
        }
    }

    /// The texts of the files of [Self::patch_file_names]: one point per line
    /// in grid coordinates for the particles and the markers; for the path a
    /// line with the number of points and of columns, then the points (m). The
    /// path gets one more point beyond its end and is raised by 0.1 m. False,
    /// with the terrain unchanged, for a box patch, an initialized terrain, no
    /// particle, too many points and a path of fewer than two points or more
    /// than [MAX_PATH_POINTS].
    pub fn set_patch_files(&mut self, sph: &str, bce: &str, path: &str) -> bool {
        let spacing = 2. * self.radius;
        let running = self.running.is_some();
        let Patch::Files { names, points } = &mut self.patch else {
            return false;
        };
        let read = || {
            let mut problem = Problem::new(Grid::Cartesian, spacing, 3)?;
            problem
                .construct_points((&names[0], sph), (&names[1], bce), Vec3::ZERO, true)
                .ok()?;
            Some((problem, read_path(path)?))
        };
        let Some((problem, path)) = read().filter(|(p, _)| !running && p.num_sph() > 0) else {
            return false;
        };
        *points = Some(Box::new(problem));
        self.path = path;
        true
    }

    /// `m_path_points`, which the node sends to the MBS node (m); empty for a
    /// patch from files before [Self::set_patch_files].
    pub fn path(&self) -> &[Vec3] {
        &self.path
    }

    /// `GetSystem`: the obstacles, the proxies of the BODY interface and the
    /// fixed body of the boundary markers. `None` before initialization.
    pub fn system(&self) -> Option<&System> {
        self.running.as_ref().map(|r| &r.system)
    }

    /// The SPH system. `None` before initialization.
    pub fn fluid(&self) -> Option<&Fluid> {
        self.running.as_ref().map(|r| r.fsi.fluid())
    }

    /// `AddRigidObstacle`, before the initialization. An error, with the
    /// terrain unchanged, for an invalid obstacle, more than
    /// [MAX_OBSTACLES] and an initialized terrain.
    pub fn add_obstacle(&mut self, obstacle: RigidObstacle) -> Result<(), CosimError> {
        if self.running.is_some() || self.obstacles.len() >= MAX_OBSTACLES {
            return Err(CosimError::Phase("no more terrain obstacles"));
        }
        obstacle.body(THICKNESS, self.compiled_quirks)?;
        self.obstacles.push(obstacle);
        Ok(())
    }

    /// State of obstacle `k`: the pose of its mesh axes, and the velocities
    /// in world axes. `None` before the initialization.
    pub fn obstacle(&self, k: usize) -> Option<BodyState> {
        let r = self.running.as_ref()?;
        RigidObstacle::state(&r.system, *r.obstacles.get(k)?)
    }

    /// Set the state of obstacle `k`. False, with the terrain unchanged, for
    /// an invalid state or no such obstacle.
    pub fn set_obstacle(&mut self, k: usize, state: &BodyState) -> bool {
        self.running.as_mut().is_some_and(|r| {
            let id = r.obstacles.get(k);
            id.is_some_and(|&id| RigidObstacle::set_state(&mut r.system, id, state))
        })
    }

    /// The contacts of the last step, between obstacles and proxies.
    pub fn num_contacts(&self) -> usize {
        self.system().map_or(0, |s| s.contact_reports().len())
    }

    /// The text of the file `settings.info` that `Construct` writes.
    pub fn settings_info(&self) -> String {
        let d = |x: f64| general(x, 6);
        format!(
            "System settings\n   Integration step size = {}\nPatch dimensions\n   X = {}  Y = {}\n   \
             depth = {}\n",
            d(self.step_size),
            d(self.length),
            d(self.width),
            d(self.depth),
        )
    }

    /// The files of `OnOutputData` in the folder `simulation`
    /// (`SaveParticleData` with `OutputLevel::STATE`) as names and texts, for
    /// the output frame `frame`. None before the initialization.
    pub fn output_files(&self, frame: u32) -> Option<Vec<(String, String)>> {
        self.fluid()?.output_files(OutputLevel::State, frame)
    }

    /// The file `visualization/vis_N.csv` of `OutputVisualizationData`. None
    /// before the initialization.
    pub fn visualization_file(&self) -> Option<String> {
        self.fluid()?.particle_file()
    }

    /// The file `visualization/vis_N.dat` of `OutputVisualizationData`: the
    /// pose and the mesh name of each obstacle. `id` is the `GetIdentifier` of
    /// the first obstacle; the others follow. None without an obstacle, before
    /// the initialization and for identifiers above the largest i32.
    pub fn obstacle_file(&self, id: i32) -> Option<String> {
        let r = self.running.as_ref().filter(|r| !r.obstacles.is_empty())?;
        let mut bodies = Vec::with_capacity(r.obstacles.len());
        for (k, (o, &body)) in self.obstacles.iter().zip(&r.obstacles).enumerate() {
            let id = id.checked_add(i32::try_from(k).ok()?)?;
            // `CreateVisualizationAssets` of the contact geometry: its mesh
            // has no name and the default color of a mesh.
            let mut asset = o.asset(id, &RigidObstacle::state(&r.system, body)?);
            for shape in &mut asset.shapes {
                shape.color = Some(COLOR);
                shape.geometry = AssetGeometry::TriangleMesh(String::new());
            }
            bodies.push(asset);
        }
        write_visualization_assets(&bodies, &[], |_| true, true, ",")
    }

    /// `UpdateRigidProxy`: the state of the proxy body of object `i`, at rest
    /// in acceleration. False, with the terrain unchanged, for no such object,
    /// the MESH interface and an invalid state.
    pub fn move_body(&mut self, i: usize, state: &BodyState) -> bool {
        let Some(r) = self.running.as_mut().filter(|_| state.valid()) else {
            return false;
        };
        let body = r.proxies.get(i).and_then(|&id| r.system.body_mut(id));
        body.is_some_and(|b| {
            b.position = state.pos;
            b.orientation = state.rot;
            b.velocity = state.lin_vel;
            b.angular_velocity = state.ang_vel;
            b.acceleration = Vec3::ZERO;
            b.angular_acceleration = Vec3::ZERO;
            true
        })
    }

    /// `UpdateMeshProxy`: the vertex positions and velocities of object `i`.
    /// False, with the terrain unchanged, for no such object, the BODY
    /// interface, another number of vertices and values that are not finite.
    pub fn move_mesh(&mut self, i: usize, state: &MeshState) -> bool {
        let Some(r) = &mut self.running else {
            return false;
        };
        let Some((first, s)) = r.surfaces.get(i) else {
            return false;
        };
        if !state.valid(s.order.len()) {
            return false;
        }
        let mut nodes = r.fsi.nodes().to_vec();
        for (k, &vertex) in s.order.iter().enumerate() {
            nodes[first + vertex] = NodeState {
                pos: state.vpos[k],
                vel: state.vvel[k],
                acc: Vec3::ZERO,
            };
        }
        r.fsi.set_nodes(&nodes)
    }

    /// `K_bulk` of the default soil over the density, as `Initialize` sets the
    /// speed of sound (m/s).
    fn sound_speed(&self) -> f64 {
        let g = self.soil();
        (g.young_modulus / (3. * (1. - 2. * g.poisson_ratio)) / self.density).sqrt()
    }

    /// The `SoilProperties` defaults with the cohesion of the node.
    fn soil(&self) -> Granular {
        Granular {
            rheology: Rheology::MuOfI,
            young_modulus: 1e6,
            poisson_ratio: 0.3,
            mu_fric_s: 0.7,
            mu_fric_2: 0.7,
            mu_i0: 0.03,
            average_diameter: 0.005,
            cohesion: self.cohesion,
            mcc_m: 0.,
            mcc_kappa: 0.,
            mcc_lambda: 0.,
            mcc_v_lambda: 2.,
        }
    }

    /// `ChFsiFluidSystemSPH::InitParams` with the settings of `Construct`.
    fn config(&self) -> Config {
        let d0 = 2. * self.radius;
        Config {
            problem: Physics::Crm,
            kernel: Kernel::CubicSpline,
            d0,
            h: 1.2 * d0,
            rho0: self.density,
            mu0: 1e-3,
            sound_speed: self.sound_speed(),
            eos: Eos::Isothermal,
            base_pressure: 0.,
            viscosity: Viscosity::ArtificialUnilateral,
            artificial_viscosity: 0.02,
            use_delta_sph: false,
            density_delta: 0.1,
            eps_min_dis: 0.01,
            gravity: Vec3::new(0., 0., GRAVITY),
            body_force: Vec3::ZERO,
            free_surface_threshold: 2.4,
            shifting: Some((shifting::Method::Xsph, [0.5, 3., 1., 1., 2.9, 2.])),
            granular: self.soil(),
            integrator: Integrator::Rk2,
            domain_min: Vec3::ZERO,
            domain_max: Vec3::ZERO,
            periodic: [false; 3],
            density_reinit_steps: i32::MAX as u32,
            proximity_search_steps: 1,
            variable_time_step: false,
            boundary_method: Method::Adami,
            consistent_gradient: false,
            consistent_laplacian: false,
        }
    }

    /// The particles and the boundary markers of `CRMTerrain::Construct`.
    fn problem(&self) -> Result<Problem, CosimError> {
        let bad = || CosimError::Invalid("SPH patch above the marker limits");
        match &self.patch {
            Patch::Box => {
                let mut p = Problem::new(Grid::Cartesian, 2. * self.radius, 3).ok_or_else(bad)?;
                let size = Vec3::new(self.length, self.width, self.depth);
                let at = Vec3::new(self.length / 2., 0., 0.);
                p.construct_box(size, at, ALL_SIDES & !box_side::Z_POS)
                    .map_err(|_| bad())?;
                Ok(p)
            }
            Patch::Files { points, .. } => {
                let p = points.as_deref().cloned();
                p.filter(|p| p.spacing() == 2. * self.radius)
                    .ok_or(CosimError::Phase("SPH patch without its data files"))
            }
        }
    }

    /// The fixed proxy body of object `i`, with contact shapes only where it
    /// can meet an obstacle. The contact damping sees its stored velocity.
    fn proxy(&self, setup: &TerrainSetup, i: usize) -> Result<Body, CosimError> {
        let bad = || CosimError::Invalid("unsupported proxy geometry");
        let mut body = if self.obstacles.is_empty() || self.compiled_quirks {
            let shape = *setup.object_map.get(i).ok_or_else(bad)?;
            let mass = *setup.load_mass.get(shape).ok_or_else(bad)?;
            let at = setup.locations.get(i).copied().unwrap_or(Vec3::ZERO);
            Body::new(mass, at).map_err(|_| bad())?
        } else {
            proxy_body(setup, i, self.radius)?
        };
        body.fixed = true;
        Ok(body)
    }

    fn start(&self, setup: &TerrainSetup) -> Result<Running, CosimError> {
        self.validate()?;
        let bad = || CosimError::Invalid("unsupported proxy geometry");
        let limits = || CosimError::Invalid("SPH terrain above the marker limits");
        let mut problem = self.problem()?;
        let mut sys = System::new(Vec3::new(0., 0., GRAVITY));
        sys.mesh_contact_mode = MeshContactMode::Scalar;
        sys.set_smc(Some(Smc::default()));
        let mut coupled = Vec::new();
        let mut obstacles = Vec::with_capacity(self.obstacles.len());
        for (k, o) in self.obstacles.iter().enumerate() {
            let (mut body, center) = o.body(THICKNESS, self.compiled_quirks)?;
            if self.compiled_quirks {
                body.mask = 0;
            }
            // The embedded-particle fill starts at the COM. Sample boundary
            // markers on the same centered vertices used for collision.
            let mesh = BodyMesh::new(
                o.mesh.vertices(),
                o.mesh.faces(),
                center,
                1.,
                Frame::new(-center, Quat::IDENTITY),
            );
            let id = sys.add_body(body);
            problem.add_body_mesh(k, mesh.ok_or_else(bad)?);
            coupled.push(RigidBody {
                id,
                shapes: Vec::new(),
                check_embedded: true,
            });
            obstacles.push(ObstacleFrame { id, center });
        }
        let by_mesh = setup.interface == Some(InterfaceType::Mesh);
        let (mut proxies, mut surfaces) = (Vec::new(), Vec::new());
        let mut nodes = 0;
        for i in 0..setup.locations.len() {
            let shape = *setup.object_map.get(i).ok_or_else(bad)?;
            let geometry = setup.geometry.get(shape).ok_or_else(bad)?;
            if by_mesh {
                let mut s = mesh_surface(geometry, self.compiled_quirks).ok_or_else(bad)?;
                if !self.compiled_quirks {
                    for v in &mut s.vertices {
                        *v += setup.locations[i];
                    }
                }
                let n = s.vertices.len();
                surfaces.push((nodes, s));
                nodes += n;
                continue;
            }
            let id = sys.add_body(self.proxy(setup, i)?);
            for m in body_meshes(geometry).ok_or_else(bad)? {
                problem.add_body_mesh(coupled.len(), m);
            }
            coupled.push(RigidBody {
                id,
                shapes: shapes(geometry),
                check_embedded: false,
            });
            proxies.push(id);
        }
        // The shapes of a proxy stand in the axes of the body. Its contact
        // frame, which is that of its cylinder, is no reference frame.
        let mut frames = Vec::with_capacity(proxies.len());
        for &id in &proxies {
            if let Some(b) = sys.body_mut(id) {
                frames.push(std::mem::replace(&mut b.reference_to_com, Frame::IDENTITY));
            }
        }
        let list = problem.place_bodies(&sys, &coupled).map_err(|_| bad())?;
        for (&id, frame) in proxies.iter().zip(frames) {
            if let Some(b) = sys.body_mut(id) {
                b.reference_to_com = frame;
            }
        }
        // The ground of the boundary markers joins last.
        let mut ground = Body::new(1., Vec3::ZERO).map_err(|_| bad())?;
        ground.fixed = true;
        sys.add_body(ground);
        let config = self.config();
        let props = ParticleProperties {
            density: config.rho0,
            viscosity: config.mu0,
            sound_speed: config.sound_speed,
            gravity: config.gravity,
            zero_height: None,
            velocity: None,
            mcc_spacing: None,
            base_pressure: 0.,
        };
        let (mut fluid, _) =
            Fluid::from_problem(&mut problem, config, &props, &list).map_err(|e| match e {
                ProblemError::NotWatertight => CosimError::Invalid(
                    "the markers of an obstacle are not watertight at this particle spacing",
                ),
                _ => limits(),
            })?;
        fluid.set_compiled_quirks(self.compiled_quirks);
        let ids: Vec<usize> = coupled.iter().map(|b| b.id).collect();
        let mut fsi =
            FsiSystem::new(fluid, &mut sys, &ids, self.step_size).map_err(|_| limits())?;
        fsi.set_verbose(false);
        let table = node_table(&surfaces).ok_or_else(bad)?;
        for (first, s) in &surfaces {
            let surface = contact_surface(&table, *first, s, self.radius).ok_or_else(bad)?;
            fsi.add_fea_mesh_2d(&sys, &surface)
                .map_err(|_| limits())?
                .ok_or_else(bad)?;
        }
        Ok(Running {
            system: sys,
            fsi,
            obstacles,
            proxies,
            surfaces,
        })
    }
}

/// `SetPathFromSpecfile`.
fn read_path(text: &str) -> Option<Vec<Vec3>> {
    let (head, rows) = text.split_once('\n')?;
    let (count, _) = istream_double(head)?;
    if count.fract() != 0. || !(2. ..=MAX_PATH_POINTS as f64).contains(&count) {
        return None;
    }
    let count = count as usize;
    // The rows after the first `count` are not read.
    let end = rows.match_indices('\n').nth(count - 1);
    let rows = &rows[..end.map_or(rows.len(), |(at, _)| at)];
    let rows = istream_rows(rows, 3, 3 * count)?;
    if rows.len() != count {
        return None;
    }
    let mut points: Vec<Vec3> = rows.iter().map(|r| Vec3::new(r[0], r[1], r[2])).collect();
    points.push(points[count - 1] * 2. - points[count - 2]);
    for p in &mut points {
        p.z += 0.1;
    }
    points.iter().all(|p| p.is_finite()).then_some(points)
}

/// The primitives of `geometry` in the order of `CreateRigidBodyBce`.
fn shapes(geometry: &CosimGeometry) -> Vec<Shape> {
    let spheres = geometry.spheres.iter().map(|s| Shape::Sphere {
        center: s.pos,
        radius: s.radius,
    });
    let boxes = geometry.boxes.iter().map(|b| Shape::Box {
        center: b.pos,
        rot: b.rot,
        dims: b.dims,
    });
    let cylinders = geometry.cylinders.iter().map(|c| Shape::Cylinder {
        center: c.pos,
        rot: c.rot,
        radius: c.radius,
        length: c.length,
    });
    spheres.chain(boxes).chain(cylinders).collect()
}

/// The meshes of `geometry`. `None` for a geometry without any shape that is
/// sent, with a convex hull, or with an invalid mesh.
fn body_meshes(geometry: &CosimGeometry) -> Option<Vec<BodyMesh>> {
    if geometry.hulls != 0 || geometry.bounds().is_none() {
        return None;
    }
    let mesh = |m: &super::CosimMesh| {
        let index = |v: i32| usize::try_from(v).ok();
        let faces = (m.face_vertices.iter())
            .map(|f| Some([index(f[0])?, index(f[1])?, index(f[2])?]))
            .collect::<Option<Vec<_>>>()?;
        BodyMesh::new(&m.vertices, &faces, Vec3::ZERO, 1., Frame::IDENTITY)
    };
    geometry.meshes.iter().map(mesh).collect()
}

/// The nodes of all surfaces.
fn node_table(surfaces: &[(usize, Surface)]) -> Option<ContactSurface> {
    let mut table = ContactSurface::new(SurfaceKind::Mesh, None, None);
    for &v in surfaces.iter().flat_map(|(_, s)| &s.vertices) {
        table.add_node(ContactNode::new(NodeKind::Xyz, v)).ok()?;
    }
    Some(table)
}

/// `ConstructFromTrimesh` of a surface whose nodes start at `first` in `table`.
fn contact_surface(
    table: &ContactSurface,
    first: usize,
    s: &Surface,
    radius: f64,
) -> Option<ContactSurface> {
    let faces: Vec<_> = s.faces.iter().map(|f| f.map(|v| v + first)).collect();
    let mut surface = table.clone();
    surface.add_faces_from_triplets(&faces, radius).ok()?;
    Some(surface)
}

impl Terrain for GranularSphTerrain {
    /// The soil depth; 0 for a patch from files.
    fn init_height(&self) -> f64 {
        self.depth
    }

    fn supports_mesh(&self) -> bool {
        true
    }

    /// `OnInitialize`: `Construct`, the proxies and `CRMTerrain::Initialize`,
    /// once.
    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
        if self.running.is_some() {
            return Err(CosimError::Phase("SPH terrain initialized"));
        }
        self.running = Some(Box::new(self.start(setup)?));
        Ok(())
    }

    /// [GranularSphTerrain::move_body]; an invalid state is ignored.
    fn update_rigid_proxy(&mut self, i: usize, state: &BodyState) {
        self.move_body(i, state);
    }

    /// `GetForceRigidProxy`: the fluid force and its torque about the body
    /// origin, at the point 0.
    fn rigid_force(&mut self, i: usize) -> TerrainForce {
        let load = self.running.as_ref().and_then(|r| {
            (i < r.proxies.len()).then_some(())?;
            r.fsi.body_load(r.obstacles.len() + i)
        });
        let (force, moment) = load.unwrap_or_default();
        TerrainForce {
            point: Vec3::ZERO,
            force,
            moment,
        }
    }

    /// [GranularSphTerrain::move_mesh]; an invalid state is ignored.
    fn update_mesh_proxy(&mut self, i: usize, state: &MeshState) {
        self.move_mesh(i, state);
    }

    /// `GetForceMeshProxy`: the vertices of object `i` with a fluid force
    /// above 1e-5 N, in ascending order; the C++ lists them in the order of
    /// their addresses. The compiled `ChNodeFEAxyz::GetForce` leaves out the
    /// accumulators that hold the fluid forces
    /// (ChVehicleCosimTerrainNodeGranularSPH.cpp:438), so with
    /// [GranularSphTerrain::compiled_quirks] no vertex is loaded.
    fn mesh_force(&mut self, i: usize) -> MeshContact {
        let Some((r, (first, s))) = (self.running.as_ref())
            .filter(|_| !self.compiled_quirks)
            .and_then(|r| Some((r, r.surfaces.get(i)?)))
        else {
            return MeshContact::default();
        };
        let forces = r.fsi.node_forces();
        let forces = s.order.iter().map(|&v| forces[first + v]).enumerate();
        let loaded = forces.filter(|(_, f)| f.norm_squared() > ZERO_FORCE);
        let (vidx, vforce) = loaded.map(|(k, f)| (k as i32, f)).unzip();
        MeshContact { vidx, vforce }
    }

    /// `OnAdvance`. On an error the terrain is unchanged.
    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        let Some(running) = &mut self.running else {
            return Err(CosimError::Phase("SPH terrain not initialized"));
        };
        let steps = heavy_substeps(step_size, self.step_size)?;
        // A copy of a body has another identifier, so the copy is the one to
        // fall back to.
        let before = running.clone();
        for h in steps {
            if running.fsi.step(&mut running.system, h).is_err() {
                *running = before;
                return Err(CosimError::Invalid("SPH terrain step failed"));
            }
        }
        Ok(())
    }
}
