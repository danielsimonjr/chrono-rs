//! `ChVehicleCosimTerrainNodeGranularDEM` on the CPU discrete element method of
//! [crate::dem] in place of the CUDA `ChSystemDemMesh`: a box domain centered
//! at the origin (`length` x `width` x `init_depth` + 1 m, the `EXTRA_HEIGHT`
//! of the C++, in single precision) whose six walls bound spheres of one
//! radius and density, generated on a grid, a hexagonal close packing or a
//! Poisson-disk sampling in the bottom `init_depth`, in one volume or layer by
//! layer from one separation above the floor. The bed settles under gravity
//! ([GranularDemTerrain::settle]); each tire or track shoe (BODY interface) is
//! the triangle mesh of its geometry, moved to the state received at each
//! exchange (`ApplyMeshMotion`), which returns the contact force and the
//! torque about its origin, both in the absolute frame
//! (`CollectMeshContactForces`).
//!
//! As in the C++, the grid and close-packing samplers run in `float` on the
//! `float` radius and separation, and the particle positions are `float`. Grains and walls share the Hertz
//! coefficients Kn, Gn, Kt, Gt and the static friction of the terrain material
//! (`SetMatPropertiesInternal`); cohesion and adhesion are zero. The mesh
//! contacts use the composite of the terrain material and the first material
//! of the object (`SetMatPropertiesExternal`, one set for all meshes, the last
//! proxy's). Only the collision mesh of a geometry enters the DEM: boxes,
//! spheres and cylinders are ignored, as in the C++, and a geometry needs
//! exactly one mesh (the C++ throws for two and has no mesh to read for none).
//!
//! The C++ node cannot run without a CUDA device; its host statements
//! (specification reads, sampling, initial height, packing density, material
//! composites) are compared with a compiled replay of them, and its device
//! physics with the formulas that [crate::dem] ports from Chrono::DEM.
//! There is no mesh interface ([Terrain::supports_mesh]).
//!
//! A rigid obstacle ([GranularDemTerrain::add_obstacle]) is a mesh of the DEM
//! at rest at its initial pose: the node steps the host system that holds the
//! bodies of the obstacles only while it draws, and gives them no contact
//! force of the grains. The compiled node leaves the mesh at the origin,
//! gives it the volume in place of the mass (it forgets the density), and
//! `UpdateRigidProxy` and `GetForceRigidProxy` of object `i` take the mesh
//! `i`, which with obstacles is one of those; `compiled_quirks` does the
//! same. Units are SI.

use super::chrono_terrain::{
    patch_size, read_spec, ChronoTerrainType, RigidObstacle, MAX_OBSTACLES,
};
use super::granular::{
    common_spec, object_material, positive, proxy_surface, sample_bed, settle_loop, spec_error,
    Layout, Sampling, SettleReport, SettleStats, SettlingFiles, MAX_CHECKPOINT_BYTES,
    MAX_PARTICLES,
};
use super::nodes::{substeps, Terrain, TerrainSetup};
use super::{BodyState, CosimError, TerrainForce, GRAVITY};
use crate::chrono_io::csv::CsvWriter;
use crate::chrono_io::utils::write_visualization_assets;
use crate::cxx_text::general;
use crate::dem::output::{ANG_VEL_COMPONENTS, FORCE_COMPONENTS, VEL_COMPONENTS};
use crate::dem::{Dem, Friction, Integrator, Mesh, Surface, SurfaceCoefficients};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::contact_material::{CompositeSmc, ContactMaterialSmc, DefaultComposition};
use std::sync::Arc;

/// `EXTRA_HEIGHT`: the domain height above the generation volume, m.
pub const EXTRA_HEIGHT: f64 = 1.0;

/// `dem::CHDEM_FRICTION_MODE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DemFriction {
    /// `FRICTIONLESS`.
    Frictionless,
    /// `SINGLE_STEP`.
    SingleStep,
    /// `MULTI_STEP`, the default.
    MultiStep,
}

/// `ChVehicleCosimTerrainNodeGranularDEM`.
#[derive(Clone, Debug)]
pub struct GranularDemTerrain {
    /// Patch length (X) and width (Y), m.
    pub length: f64,
    pub width: f64,
    /// Particle radius (m) and density (kg/m^3) (`SetGranularMaterial`).
    pub radius: f64,
    pub density: f64,
    /// Surface of the grains and walls; its Kn (N/m), Gn (1/s), Kt (N/m), Gt
    /// (1/s) and static friction enter the contact law.
    pub material: ContactMaterialSmc,
    pub sampling: Sampling,
    /// Height of the generation volume (m), radius inflation factor and
    /// layer-by-layer generation (`SetSamplingMethod`).
    pub init_depth: f64,
    pub separation_factor: f64,
    pub in_layers: bool,
    /// Seed of the Poisson-disk sampling.
    pub seed: u64,
    /// `SetIntegratorType`, centered difference by default.
    pub integrator: Integrator,
    /// `SetTangentialDisplacementModel`, multi-step by default.
    pub tangential: DemFriction,
    pub fixed_proxies: bool,
    /// Integration step of the DEM (`SetStepSize`), s.
    pub step_size: f64,
    /// Settling ends after `settling_time` (s), or with `settling_energy` set,
    /// once the kinetic energy (J) is at most that after 0.1 s.
    pub settling_time: f64,
    pub settling_energy: Option<f64>,
    /// `EnableSettlingOutput`: [Self::settle] keeps the particle file of the
    /// first step and of every `ceil(1 / (settling_fps * step_size))`-th one
    /// after it ([Self::settling_files]).
    pub settling_output: bool,
    /// Frequency of these files, 1/s.
    pub settling_fps: f64,
    /// Reproduce the compiled C++: a specification reads the friction model
    /// "FRCTIONLESS" (misspelled) as frictionless and keeps the previous model
    /// for "FRICTIONLESS"; the initial height sent before the bed exists is 0.
    pub compiled_quirks: bool,
    settling_files: Vec<String>,
    settled: Option<(SettleStats, SettleReport)>,
    obstacles: Vec<RigidObstacle>,
    obstacle_meshes: Vec<usize>,
    checkpoint: Option<String>,
    dem: Option<Dem>,
    num_particles: usize,
    init_height: f64,
    meshes: Vec<usize>,
}

impl GranularDemTerrain {
    /// `ChVehicleCosimTerrainNodeGranularDEM(length, width)` with its
    /// defaults: radius 0.01 m, density 2000 kg/m^3, Poisson-disk sampling of
    /// a 0.2 m volume with separation factor 1.001, settling for 0.4 s.
    pub fn new(length: f64, width: f64) -> Option<Self> {
        (positive(length) && positive(width)).then(|| Self {
            length,
            width,
            radius: 0.01,
            density: 2000.,
            material: ContactMaterialSmc::default(),
            sampling: Sampling::PoissonDisk,
            init_depth: 0.2,
            separation_factor: 1.001,
            in_layers: false,
            seed: 0,
            integrator: Integrator::CenteredDifference,
            tangential: DemFriction::MultiStep,
            fixed_proxies: false,
            step_size: 1e-4,
            settling_time: 0.4,
            settling_energy: None,
            settling_output: false,
            settling_fps: 100.,
            settling_files: Vec::new(),
            settled: None,
            obstacles: Vec::new(),
            obstacle_meshes: Vec::new(),
            compiled_quirks: false,
            checkpoint: None,
            dem: None,
            num_particles: 0,
            init_height: 0.,
            meshes: Vec::new(),
        })
    }

    /// `ChVehicleCosimTerrainNodeGranularDEM(specfile)`: the text of a
    /// specification such as `data/vehicle/cosim/terrain/granular_dem.json`.
    /// The C++ constructor does not read "Type"; here it must be
    /// "GRANULAR_DEM" or the "GRANULAR_GPU" of that sample file (which
    /// `GetTypeFromString` does not know). The adhesion of the material is the
    /// cohesion pressure times the particle's cross-section, in single
    /// precision, without effect on the DEM. Rejects texts above
    /// [super::MAX_SPEC_BYTES], missing or invalid entries. Unknown sampling
    /// and model names keep the previous choice, as in the C++. The C++
    /// constructor leaves the settling duration and the sampling type unset;
    /// here they are those of [Self::new].
    pub fn from_json(text: &str, compiled_quirks: bool) -> Result<Self, CosimError> {
        let d = read_spec(text)?.ok_or_else(spec_error)?;
        let kind = d.string("Type").ok_or_else(spec_error)?;
        if ChronoTerrainType::from_name(kind) != ChronoTerrainType::GranularDem
            && kind != "GRANULAR_GPU"
        {
            return Err(spec_error());
        }
        let [length, width] = patch_size(&d)?.ok_or_else(spec_error)?;
        let mut t = Self::new(length, width).ok_or_else(spec_error)?;
        t.compiled_quirks = compiled_quirks;
        let c = common_spec(&d)?;
        t.radius = c.radius;
        t.density = c.density;
        t.material = c.material;
        if let Some(sampling) = c.sampling {
            t.sampling = sampling;
        }
        t.init_depth = c.init_depth;
        t.separation_factor = c.separation_factor;
        t.in_layers = c.in_layers;
        let s = d.object("Simulation settings").ok_or_else(spec_error)?;
        let frictionless = if compiled_quirks {
            "FRCTIONLESS"
        } else {
            "FRICTIONLESS"
        };
        match s
            .string("Tangential displacement model")
            .ok_or_else(spec_error)?
        {
            "MULTI_STEP" => t.tangential = DemFriction::MultiStep,
            "SINGLE_STEP" => t.tangential = DemFriction::SingleStep,
            m if m == frictionless => t.tangential = DemFriction::Frictionless,
            _ => {}
        }
        t.fixed_proxies = s.boolean("Fix proxies").ok_or_else(spec_error)?;
        t.validate()?;
        Ok(t)
    }

    /// `GetType` of the Chrono terrain nodes.
    pub fn terrain_type(&self) -> ChronoTerrainType {
        ChronoTerrainType::GranularDem
    }

    /// `SetInputFromCheckpoint`: the text of a file that
    /// [Self::write_checkpoint] wrote, read at construction in place of the
    /// sampling. False, unchanged, for a text above [MAX_CHECKPOINT_BYTES].
    pub fn set_checkpoint(&mut self, text: &str) -> bool {
        let ok = text.len() <= MAX_CHECKPOINT_BYTES;
        if ok {
            self.checkpoint = Some(text.to_owned());
        }
        ok
    }

    fn validate(&self) -> Result<(), CosimError> {
        let m = &self.material;
        let ok = positive(self.length)
            && positive(self.width)
            && positive(self.radius)
            && positive(self.density)
            && m.valid()
            && positive(f64::from(m.kn))
            && m.gn >= 0.
            && m.kt >= 0.
            && m.gt >= 0.
            && positive(self.init_depth)
            && positive(self.separation_factor)
            && positive(self.step_size)
            && positive(self.settling_fps)
            && self.settling_time.is_finite()
            && self.settling_time >= 0.
            && self
                .settling_energy
                .is_none_or(|e| e.is_finite() && e >= 0.)
            && (self.tangential != DemFriction::MultiStep || m.kt > 0.);
        if ok {
            Ok(())
        } else {
            Err(spec_error())
        }
    }

    /// `SetMatPropertiesInternal`: Kn (N/m), Gn (1/s), Kt (N/m), Gt (1/s)
    /// and static friction of grain and wall contacts.
    pub fn grain_coefficients(&self) -> [f64; 5] {
        let m = &self.material;
        [m.kn, m.gn, m.kt, m.gt, m.friction.static_friction].map(f64::from)
    }

    /// `SetMatPropertiesExternal`: the same coefficients for the contacts
    /// with an object of material `object`, combined with the terrain's by
    /// the default strategy; `None` for an invalid material.
    pub fn mesh_coefficients(&self, object: &ContactMaterialSmc) -> Option<[f64; 5]> {
        let c = CompositeSmc::new(&DefaultComposition, &self.material, object)?;
        Some([c.kn, c.gn, c.kt, c.gt, c.mu_eff].map(f64::from))
    }

    /// The DEM of the bed once constructed.
    pub fn dem(&self) -> Option<&Dem> {
        self.dem.as_ref()
    }

    /// Number of particles of the bed (0 before construction).
    pub fn num_particles(&self) -> usize {
        self.num_particles
    }

    /// The `float` inflated radius `r`, separation `delta` and domain height
    /// `dimZ` of `Construct`.
    pub fn construct_lengths(&self) -> [f64; 3] {
        let r = (self.separation_factor * f64::from(self.radius as f32)) as f32;
        let delta = 2.0f32 * r;
        let dim_z = (self.init_depth + EXTRA_HEIGHT) as f32;
        [r, delta, dim_z].map(f64::from)
    }

    /// The particle centers of `Construct`, after an upper estimate of their
    /// number against [MAX_PARTICLES]: the grid and close-packing samplers
    /// run in `float` as `ChSampler<float>`; the Poisson disk (whose C++
    /// random sequence is not reproduced) runs in `double`, rounded to `float`.
    pub fn sample(&self) -> Result<Vec<Vec3>, CosimError> {
        self.validate()?;
        let [r, delta, dim_z] = self.construct_lengths();
        let f = |x: f64| f64::from(x as f32);
        let half = [f(self.length / 2. - r), f(self.width / 2. - r)];
        let layout = if self.in_layers {
            Layout::Layers {
                first: delta,
                depth: self.init_depth,
                offset: -dim_z / 2.,
            }
        } else {
            Layout::Block {
                center: f(self.init_depth / 2. - dim_z / 2.),
                half: f(self.init_depth / 2. - r),
            }
        };
        let mut points = sample_bed(
            self.sampling,
            true,
            self.seed,
            delta,
            [0., 0.],
            half,
            layout,
            MAX_PARTICLES,
        )?;
        for p in &mut points {
            *p = Vec3::new(f(p.x), f(p.y), f(p.z));
        }
        Ok(points)
    }

    /// `Construct`: the DEM, its walls and the particles (from the checkpoint
    /// if one was set). Does nothing once constructed.
    pub fn construct(&mut self) -> Result<(), CosimError> {
        if self.dem.is_some() {
            return Ok(());
        }
        self.validate()?;
        let states = match &self.checkpoint {
            Some(text) => read_checkpoint(text)?,
            None => self
                .sample()?
                .into_iter()
                .map(|p| [p, Vec3::ZERO, Vec3::ZERO])
                .collect(),
        };
        let [_, _, dim_z] = self.construct_lengths();
        let f = |x: f64| f64::from(x as f32);
        let half = Vec3::new(f(self.length) / 2., f(self.width) / 2., dim_z / 2.);
        let (radius, density) = (f(self.radius), f(self.density));
        let mass = 4.0 / 3.0 * std::f64::consts::PI * radius * radius * radius * density;
        let m = &self.material;
        let mut dem = Dem::new(
            radius,
            mass,
            f64::from(m.kn),
            f64::from(m.gn),
            Vec3::new(0., 0., f(GRAVITY)),
            -half,
            half,
        )
        .ok_or_else(spec_error)?;
        dem.set_integrator(self.integrator);
        let friction = Friction {
            coefficient: f64::from(m.friction.static_friction),
            stiffness: f64::from(m.kt),
            damping: f64::from(m.gt),
        };
        let ok = match self.tangential {
            DemFriction::Frictionless => true,
            DemFriction::SingleStep => dem.set_friction(friction),
            DemFriction::MultiStep => dem.set_multi_step_friction(friction),
        };
        if !ok {
            return Err(spec_error());
        }
        for [p, v, w] in &states {
            let id = dem.add_particle(*p, *v).ok_or_else(spec_error)?;
            dem.set_angular_velocity(id, *w);
        }
        let mut obstacle_meshes = Vec::with_capacity(self.obstacles.len());
        for o in &self.obstacles {
            // DEM registers an externally posed mesh and only uses its mass.
            let solid = o.solid(true)?;
            let mut frame = Frame::new(o.position, o.rotation);
            let mut mass = solid.mass;
            if self.compiled_quirks {
                frame = Frame::new(Vec3::ZERO, Quat::IDENTITY);
                mass /= o.density;
            }
            let id = dem.add_mesh(Mesh {
                surface: Arc::new(o.mesh.clone()),
                mass: f64::from(mass as f32),
                frame,
                velocity: Vec3::ZERO,
                angular_velocity: Vec3::ZERO,
            });
            obstacle_meshes.push(id.ok_or(CosimError::Invalid("granular DEM mesh limits"))?);
        }
        self.obstacle_meshes = obstacle_meshes;
        self.num_particles = states.len();
        let top = states
            .iter()
            .map(|s| s[0].z)
            .fold(-f64::from(f32::MAX), f64::max);
        self.init_height = top + self.radius;
        self.dem = Some(dem);
        Ok(())
    }

    /// `AddRigidObstacle`: a mesh that [Self::construct] adds. An error, with
    /// the terrain unchanged, for an invalid obstacle, more than
    /// [MAX_OBSTACLES] and a constructed bed.
    pub fn add_obstacle(&mut self, obstacle: RigidObstacle) -> Result<(), CosimError> {
        if self.dem.is_some() || self.obstacles.len() >= MAX_OBSTACLES {
            return Err(CosimError::Phase("no more terrain obstacles"));
        }
        obstacle.body(0., true)?;
        self.obstacles.push(obstacle);
        Ok(())
    }

    /// State of the mesh of obstacle `k`. None before construction.
    pub fn obstacle(&self, k: usize) -> Option<BodyState> {
        let m = self.dem.as_ref()?;
        let m = m.meshes().get(*self.obstacle_meshes.get(k)?)?;
        Some(BodyState {
            pos: m.frame.position,
            rot: m.frame.rotation,
            lin_vel: m.velocity,
            ang_vel: m.angular_velocity,
        })
    }

    /// Set the state of the mesh of obstacle `k`. False, with the terrain
    /// unchanged, for an invalid state or no such obstacle.
    pub fn set_obstacle(&mut self, k: usize, state: &BodyState) -> bool {
        let id = self.obstacle_meshes.get(k).copied();
        set_mesh(&mut self.dem, id, state)
    }

    /// `UpdateRigidProxy`: `ApplyMeshMotion` of object `i` with the received
    /// position, rotation, velocity and angular velocity (absolute frame).
    /// False, with the mesh where it was, for no such object and an invalid
    /// state.
    pub fn move_body(&mut self, i: usize, state: &BodyState) -> bool {
        let id = self.meshes.get(i).copied();
        set_mesh(&mut self.dem, id, state)
    }

    /// `GetNumContacts` of the last step.
    pub fn num_contacts(&self) -> usize {
        self.dem.as_ref().map_or(0, Dem::contact_count)
    }

    /// `OnOutputData` (`simulation/simulation_N.csv`): a header and the
    /// position, velocity, angular velocity (with friction) and contact force
    /// of each particle, in six significant digits. As in the C++,
    /// [Self::visualization_file] has the same columns from then on. None
    /// before construction.
    pub fn particle_file(&mut self) -> Option<String> {
        output_file(self.dem.as_mut()?)
    }

    /// The file `visualization/vis_N.csv` of `OutputVisualizationData`: the
    /// position and the speed of each particle, until [Self::particle_file]
    /// or [Self::settling_output] choose other columns. None before
    /// construction.
    pub fn visualization_file(&self) -> Option<String> {
        String::from_utf8(self.dem.as_ref()?.particle_file()?).ok()
    }

    /// The file `visualization/vis_N.dat` that `OutputVisualizationData`
    /// writes for the obstacles beside [Self::visualization_file]: the pose
    /// and the mesh name of each one. `id` is the `GetIdentifier` of the
    /// first obstacle; the others follow. In the compiled node the bodies of
    /// this file are not those that the DEM moves
    /// (ChVehicleCosimTerrainNodeGranularDEM.cpp:790), so with
    /// [Self::compiled_quirks] the obstacles stay where `Construct` placed
    /// them. None without an obstacle, before construction and for
    /// identifiers above the largest i32.
    pub fn obstacle_file(&self, id: i32) -> Option<String> {
        self.dem.as_ref().filter(|_| !self.obstacles.is_empty())?;
        let mut bodies = Vec::with_capacity(self.obstacles.len());
        for (k, o) in self.obstacles.iter().enumerate() {
            let state = match self.compiled_quirks {
                true => BodyState {
                    pos: o.position,
                    rot: o.rotation,
                    ..BodyState::default()
                },
                false => self.obstacle(k)?,
            };
            bodies.push(o.asset(id.checked_add(i32::try_from(k).ok()?)?, &state));
        }
        write_visualization_assets(&bodies, &[], |_| true, true, ",")
    }

    /// The files `settling/settling_N.csv` of the last [Self::settle], from
    /// N = 1; empty without [Self::settling_output].
    pub fn settling_files(&self) -> &[String] {
        &self.settling_files
    }

    /// `settling_stats.info` of the last [Self::settle] ([SettleStats::info]),
    /// with the wall-clock time `simulation_time` (s) of its steps, which the
    /// caller measures. None before settling or for a non-finite time.
    pub fn settling_info(&self, simulation_time: f64) -> Option<String> {
        let (stats, report) = self.settled.as_ref()?;
        stats.info(&SettleReport {
            simulation_time,
            ..*report
        })
    }

    /// The text of the file `settings.info` that `Construct` writes. None
    /// before construction.
    pub fn settings_info(&self) -> Option<String> {
        self.dem.as_ref()?;
        // Values that Chrono keeps in single precision, and in double.
        let f = |x: f32| general(f64::from(x), 6);
        let d = |x: f64| general(x, 6);
        let m = &self.material;
        Some(format!(
            "System settings\n   Integration step size = {}\nTerrain patch dimensions\n   \
             X = {}  Y = {}\nTerrain material properties\n   \
             Coefficient of friction    = {}\n   Coefficient of restitution = {}\n   \
             Young modulus              = {}\n   Poisson ratio              = {}\n   \
             Adhesion force             = {}\n   Kn = {}\n   Gn = {}\n   Kt = {}\n   Gt = {}\n\
             Granular material properties\n   particle radius  = {}\n   particle density = {}\n   \
             number particles = {}\n",
            d(self.step_size),
            d(self.length),
            d(self.width),
            f(m.friction.sliding_friction),
            f(m.friction.restitution),
            f(m.young_modulus),
            f(m.poisson_ratio),
            f(m.constant_adhesion),
            f(m.kn),
            f(m.gn),
            f(m.kt),
            f(m.gt),
            d(self.radius),
            d(self.density),
            self.num_particles,
        ))
    }

    /// `GetMaxParticleZ`: the highest particle center, m.
    pub fn current_height(&self) -> Option<f64> {
        self.dem.as_ref()?.particle_range(2).map(|r| r[1])
    }

    /// `GetParticlesKineticEnergy`, J.
    pub fn kinetic_energy(&self) -> Option<f64> {
        self.dem.as_ref()?.particles_kinetic_energy()
    }

    /// `CalculatePackingDensity`: the packing density and the depth (m) of
    /// the material, from the highest particle center down to the floor of
    /// the domain, z = -(init_depth + 1) / 2.
    pub fn packing_density(&self) -> Option<(f64, f64)> {
        let z_max = self.current_height()?;
        let z_min = -(self.init_depth + EXTRA_HEIGHT) / 2.;
        let depth = z_max - z_min;
        let vt = self.length * self.width * depth;
        let vs =
            self.num_particles as f64 * (4.0 / 3.0) * std::f64::consts::PI * self.radius.powi(3);
        Some((vs / vt, depth))
    }

    /// `Settle`: construct, then step until the settling time or energy is
    /// reached (at least one step), and take the new height of the bed.
    /// Rejects the settings that construction rejects (checked again on a
    /// built bed) and more than [super::granular::MAX_SETTLING_STEPS] steps,
    /// the bed unchanged.
    pub fn settle(&mut self) -> Result<SettleStats, CosimError> {
        // A built bed skips the checks of construction: the settings may
        // have changed since.
        self.validate()?;
        self.construct()?;
        let Some(mut dem) = self.dem.clone() else {
            return Err(CosimError::Phase("granular terrain not constructed"));
        };
        let (eta0, depth0) = self.packing_density().ok_or_else(spec_error)?;
        let mut files = SettlingFiles::new(self.settling_output, self.settling_fps, self.step_size);
        let (steps, time, ke, max_contacts, cum_contacts) = settle_loop(
            &mut dem,
            self.step_size,
            self.settling_time,
            self.settling_energy,
            |dem, h| {
                dem.step(h)
                    .map_err(|_| CosimError::Invalid("granular terrain step failed"))?;
                files.record(|| output_file(dem))?;
                Ok(dem.contact_count())
            },
            |dem| dem.particles_kinetic_energy().unwrap_or(f64::INFINITY),
        )?;
        self.dem = Some(dem);
        self.settling_files = files.files;
        self.init_height = self.current_height().ok_or_else(spec_error)? + self.radius;
        let (eta1, depth1) = self.packing_density().ok_or_else(spec_error)?;
        let stats = SettleStats {
            steps,
            duration: time,
            kinetic_energy: ke,
            depth: [depth0, depth1],
            packing_density: [eta0, eta1],
            max_contacts,
            average_contacts: cum_contacts as f64 / steps as f64,
        };
        let report = SettleReport {
            particles: self.num_particles,
            output: self.settling_output,
            output_fps: self.settling_fps,
            simulation_time: 0.,
        };
        self.settled = Some((stats, report));
        Ok(stats)
    }

    /// `WriteCheckpoint`: the number of particles, then the index, `float`
    /// position, velocity and angular velocity of each particle, one per
    /// line (`ChWriterCSV(" ")`: 6 significant digits, a space after each
    /// value). None before construction.
    pub fn write_checkpoint(&self) -> Option<String> {
        let dem = self.dem.as_ref()?;
        let mut csv = CsvWriter::new(" ")?;
        csv.int(i64::try_from(self.num_particles).ok()?)?.endl()?;
        for (i, p) in dem.particles().iter().enumerate() {
            csv.int(i64::try_from(i).ok()?)?;
            for v in [p.position, p.velocity, dem.angular_velocity(i)?] {
                csv.real32(v.x as f32)?
                    .real32(v.y as f32)?
                    .real32(v.z as f32)?;
            }
            csv.endl()?;
        }
        Some(csv.file_text(""))
    }
}

/// `WriteParticleFile` with the columns of `OnOutputData`, which stay chosen.
fn output_file(dem: &mut Dem) -> Option<String> {
    dem.set_output_flags(VEL_COMPONENTS | ANG_VEL_COMPONENTS | FORCE_COMPONENTS);
    String::from_utf8(dem.particle_file()?).ok()
}

/// Set the pose and the rates of mesh `id`. False, with the mesh unchanged,
/// for no such mesh and an invalid state.
fn set_mesh(dem: &mut Option<Dem>, id: Option<usize>, state: &BodyState) -> bool {
    let (Some(dem), Some(id)) = (dem, id) else {
        return false;
    };
    let frame = Frame::new(state.pos, state.rot);
    dem.set_mesh_motion(id, frame, state.lin_vel, state.ang_vel)
}

/// The particle states (position, velocity, angular velocity, `float`) of a
/// checkpoint text. The count is checked against [MAX_PARTICLES] before any
/// allocation; a missing or non-finite value, or an index out of order (an
/// `assert` in the C++), is rejected.
fn read_checkpoint(text: &str) -> Result<Vec<[Vec3; 3]>, CosimError> {
    let bad = || CosimError::Invalid("granular checkpoint");
    let mut lines = text.lines();
    let count: usize = lines
        .next()
        .and_then(|l| l.split_whitespace().next())
        .and_then(|v| v.parse().ok())
        .ok_or_else(bad)?;
    if count > MAX_PARTICLES {
        return Err(CosimError::Invalid(
            "more granular particles than MAX_PARTICLES",
        ));
    }
    let mut states = Vec::with_capacity(count);
    for i in 0..count {
        let mut it = lines.next().ok_or_else(bad)?.split_whitespace();
        let id: usize = it.next().and_then(|v| v.parse().ok()).ok_or_else(bad)?;
        let mut v = [0f64; 9];
        for x in v.iter_mut() {
            let y: f32 = it.next().and_then(|t| t.parse().ok()).ok_or_else(bad)?;
            *x = f64::from(y);
        }
        if id != i || v.iter().any(|x| !x.is_finite()) {
            return Err(bad());
        }
        states.push([
            Vec3::new(v[0], v[1], v[2]),
            Vec3::new(v[3], v[4], v[5]),
            Vec3::new(v[6], v[7], v[8]),
        ]);
    }
    Ok(states)
}

impl Terrain for GranularDemTerrain {
    /// The height of the bed: constructed, the highest particle center plus
    /// the radius. Before construction the C++ node sends its initial value
    /// 0 (with `compiled_quirks`); here it is the height that the bed will
    /// have.
    fn init_height(&self) -> f64 {
        if self.dem.is_some() || self.compiled_quirks || self.checkpoint.is_some() {
            return self.init_height;
        }
        self.sample()
            .ok()
            .and_then(|p| p.iter().map(|p| p.z).reduce(f64::max))
            .map_or(0., |z| z + self.radius)
    }

    /// `SupportsMeshInterface`: false.
    fn supports_mesh(&self) -> bool {
        false
    }

    /// `OnInitialize`: construct the bed if needed and add the mesh of each
    /// object, with the object's load mass as `float`. Rejects the mesh
    /// interface, a geometry without exactly one mesh, coefficients that the
    /// DEM refuses and the limits of [Dem::add_mesh], the bed unchanged.
    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
        if setup.interface == Some(super::InterfaceType::Mesh) {
            return Err(CosimError::Invalid(
                "the granular DEM terrain has no mesh interface",
            ));
        }
        self.construct()?;
        let Some(mut dem) = self.dem.clone() else {
            return Err(CosimError::Phase("granular terrain not constructed"));
        };
        let bad = || CosimError::Invalid("unsupported proxy geometry");
        let mut meshes = Vec::with_capacity(setup.locations.len());
        for i in 0..setup.locations.len() {
            let shape = *setup.object_map.get(i).ok_or_else(bad)?;
            let g = setup.geometry.get(shape).ok_or_else(bad)?;
            let [mesh] = g.meshes.as_slice() else {
                return Err(CosimError::Invalid(
                    "a granular DEM proxy needs exactly one collision mesh",
                ));
            };
            // SetMatPropertiesExternal: the first material of the geometry.
            let [kn, gn, kt, gt, mu] = self
                .mesh_coefficients(&object_material(setup, i, 0)?)
                .ok_or_else(bad)?;
            let sliding = self.tangential != DemFriction::Frictionless;
            let coefficients = SurfaceCoefficients {
                normal_stiffness: kn,
                normal_damping: gn,
                friction: if sliding { mu } else { 0. },
                tangential_stiffness: kt,
                tangential_damping: gt,
                spinning: 0.,
            };
            if !dem.set_surface_coefficients(Surface::Mesh, coefficients) {
                return Err(CosimError::Invalid("mesh contact coefficients"));
            }
            // The load of the object's shape (the C++ reads m_load_mass[i],
            // past the single shoe mass for shoe 1 on).
            let mass = *setup
                .load_mass
                .get(shape)
                .ok_or(CosimError::Invalid("no load mass"))?;
            let id = dem
                .add_mesh(Mesh {
                    surface: Arc::new(proxy_surface(mesh)?),
                    mass: f64::from(mass as f32),
                    frame: Frame {
                        position: Vec3::ZERO,
                        rotation: Quat::new(1., 0., 0., 0.),
                    },
                    velocity: Vec3::ZERO,
                    angular_velocity: Vec3::ZERO,
                })
                .ok_or(CosimError::Invalid("granular DEM mesh limits"))?;
            meshes.push(if self.compiled_quirks { i } else { id });
        }
        self.dem = Some(dem);
        self.meshes = meshes;
        Ok(())
    }

    /// [Self::move_body]; a refused state leaves the mesh where it was.
    fn update_rigid_proxy(&mut self, i: usize, state: &BodyState) {
        self.move_body(i, state);
    }

    /// `GetForceRigidProxy`: the contact force and the torque about the mesh
    /// origin of the last step, absolute frame, at the point 0.
    fn rigid_force(&mut self, i: usize) -> TerrainForce {
        match (&self.dem, self.meshes.get(i)) {
            (Some(dem), Some(&id)) => TerrainForce {
                point: Vec3::ZERO,
                force: dem.mesh_forces()[id],
                moment: dem.mesh_torques()[id],
            },
            _ => TerrainForce::default(),
        }
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        let Some(dem) = &mut self.dem else {
            return Err(CosimError::Phase("granular terrain not initialized"));
        };
        for h in substeps(step_size, self.step_size)? {
            dem.step(h)
                .map_err(|_| CosimError::Invalid("granular terrain step failed"))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::contact_material::ContactMaterialData;
    use crate::vehicle_cosim::geometry::{CosimGeometry, CosimMesh};

    fn small() -> GranularDemTerrain {
        let mut t = GranularDemTerrain::new(0.3, 0.14).unwrap();
        t.radius = 0.02;
        t.init_depth = 0.1;
        t.sampling = Sampling::HcpPack;
        t
    }

    fn setup(meshes: usize, mu: f32) -> TerrainSetup {
        let mesh = CosimMesh {
            vertices: vec![
                Vec3::new(-0.1, -0.1, 0.),
                Vec3::new(0.1, -0.1, 0.),
                Vec3::new(0., 0.1, 0.),
            ],
            face_vertices: vec![[0, 1, 2]],
            ..CosimMesh::default()
        };
        let material = ContactMaterialData {
            mu,
            ..ContactMaterialData::default()
        };
        let geometry = CosimGeometry {
            materials: vec![material],
            meshes: vec![mesh; meshes],
            ..CosimGeometry::default()
        };
        TerrainSetup {
            wheeled: true,
            interface: None,
            locations: vec![Vec3::ZERO],
            geometry: vec![geometry],
            object_map: vec![0],
            load_mass: vec![100.],
        }
    }

    const SPEC: &str = r#"{ "Type": "GRANULAR_DEM",
        "Patch dimensions": { "Length": 0.3, "Width": 0.14 },
        "Granular material": { "Radius": 0.02, "Density": 2500 },
        "Material properties": { "Coefficient of friction": 0.8, "Coefficient of restitution": 0,
            "Young modulus": 8e5, "Poisson ratio": 0.3, "Cohesion pressure": 0,
            "Kn": 2e5, "Gn": 40, "Kt": 2e5, "Gt": 20 },
        "Particle generation": { "Sampling method": "HCP_PACK", "Separation factor": 1.001,
            "Initial height": 0.1, "Initialize in layers": false },
        "Simulation settings": { "Tangential displacement model": "FRICTIONLESS", "Fix proxies": true } }"#;

    #[test]
    fn specification_reads_and_refusals() {
        let t = GranularDemTerrain::from_json(SPEC, false).unwrap();
        assert_eq!(t.tangential, DemFriction::Frictionless);
        let q = GranularDemTerrain::from_json(SPEC, true).unwrap();
        assert_eq!(q.tangential, DemFriction::MultiStep);
        let misspelled = SPEC.replace("\"FRICTIONLESS\"", "\"FRCTIONLESS\"");
        assert_eq!(
            GranularDemTerrain::from_json(&misspelled, true)
                .unwrap()
                .tangential,
            DemFriction::Frictionless
        );
        assert_eq!(
            GranularDemTerrain::from_json(&misspelled, false)
                .unwrap()
                .tangential,
            DemFriction::MultiStep
        );
        let sample = include_str!("../../../data/vehicle/cosim/terrain/granular_dem.json");
        let s = GranularDemTerrain::from_json(sample, false).unwrap();
        assert_eq!((s.length, s.width, s.radius), (8., 2., 0.02));
        for bad in [
            SPEC.replace("GRANULAR_DEM", "GRANULAR_OMP"),
            SPEC.replace("\"Kn\": 2e5", "\"Kn\": 0"),
            SPEC.replace("\"Radius\": 0.02", "\"Radius\": -1"),
            SPEC.replace("\"FRICTIONLESS\"", "\"MULTI_STEP\"")
                .replace("\"Kt\": 2e5", "\"Kt\": 0"),
            SPEC.replace("\"Fix proxies\": true", "\"Fix proxies\": 1"),
        ] {
            assert!(GranularDemTerrain::from_json(&bad, false).is_err(), "{bad}");
        }
    }

    #[test]
    fn particle_limit_is_checked_before_sampling() {
        let mut t = GranularDemTerrain::new(4.0, 3.2).unwrap();
        t.sampling = Sampling::RegularGrid;
        t.in_layers = true;
        t.init_depth = 0.03;
        t.radius = 0.01;
        t.separation_factor = 1.0;
        // One layer of 201 x 161 points: refused on the estimate.
        assert!(t.sample().is_err());
        t.length = 2.5;
        t.width = 1.2;
        let points = t.sample().unwrap();
        let n = points.len();
        assert!(n <= MAX_PARTICLES && n > 7000, "{n}");
        // The host samples in float: every coordinate is a float value.
        let float = |x: f64| f64::from(x as f32) == x;
        assert!(points
            .iter()
            .all(|p| float(p.x) && float(p.y) && float(p.z)));
        let mut thin = GranularDemTerrain::new(0.3, 0.14).unwrap();
        thin.separation_factor = 1.001;
        thin.sampling = Sampling::HcpPack;
        let points = thin.sample().unwrap();
        assert!(points.iter().all(|p| float(p.z)) && points.len() > 10);
        t.checkpoint = Some(format!("{}\n", MAX_PARTICLES + 1));
        assert!(t.construct().is_err());
        assert!(t.dem().is_none());
    }

    #[test]
    fn checkpoint_round_trip_and_rejections() {
        let mut t = small();
        t.construct().unwrap();
        t.settling_time = 2e-3;
        t.settle().unwrap();
        let spin = Vec3::new(1.5, -2., 3.);
        t.dem.as_mut().unwrap().set_angular_velocity(0, spin);
        let text = t.write_checkpoint().unwrap();
        // ChWriterCSV(" ") ends each value with its delimiter.
        assert!(text.starts_with(&format!("{} \n0 ", t.num_particles())));
        assert!(text.lines().all(|l| l.ends_with(' ')));
        let mut u = small();
        assert!(u.set_checkpoint(&text));
        u.construct().unwrap();
        assert_eq!(u.num_particles(), t.num_particles());
        let (a, b) = (t.dem().unwrap(), u.dem().unwrap());
        for (p, q) in a.particles().iter().zip(b.particles()) {
            assert!((p.position - q.position).norm() < 1e-6);
        }
        assert!((b.angular_velocity(0).unwrap() - spin).norm() < 1e-5);
        for bad in [
            text.replacen("\n0 ", "\n1 ", 1),
            text.replacen("\n0 ", "\n0 nan ", 1),
            text.lines().take(3).collect::<Vec<_>>().join("\n"),
        ] {
            let mut v = small();
            assert!(v.set_checkpoint(&bad));
            assert!(v.construct().is_err());
            assert!(v.dem().is_none());
        }
        assert!(!u.set_checkpoint(&" ".repeat(MAX_CHECKPOINT_BYTES + 1)));
        assert!(u.set_checkpoint(&" ".repeat(MAX_CHECKPOINT_BYTES)));
    }

    #[test]
    fn tracked_shoes_take_the_load_mass_of_their_shape() {
        // A tracked vehicle sends one load mass for all shoes
        // (ChVehicleCosimTerrainNode.cpp:208); CreateRigidProxy reads
        // m_load_mass[i] (GranularDEM.cpp:617, 643), past the vector from
        // shoe 1 on. Each shoe takes the mass of its shape here.
        let mut t = small();
        assert!(t.material.friction.set_friction(0.8));
        let mut shoes = setup(1, 0.8);
        shoes.wheeled = false;
        shoes.locations = vec![Vec3::ZERO; 5];
        shoes.object_map = vec![0; 5];
        shoes.load_mass = vec![7.25];
        t.on_initialize(&shoes).unwrap();
        let meshes = t.dem().unwrap().meshes();
        assert_eq!(meshes.len(), 5);
        assert!(meshes.iter().all(|m| m.mass == 7.25));
        // A second shape without a load mass is refused.
        let mut t = small();
        assert!(t.material.friction.set_friction(0.8));
        let second = shoes.geometry[0].clone();
        shoes.geometry.push(second);
        shoes.object_map[3] = 1;
        assert!(t.on_initialize(&shoes).is_err());
    }

    #[test]
    fn proxies_and_their_refusals_leave_the_bed() {
        let mut t = small();
        assert!(t.material.friction.set_friction(0.8));
        t.construct().unwrap();
        let before = t.dem().unwrap().meshes().len();
        for bad in [setup(0, 0.8), setup(2, 0.8), setup(1, f32::NAN)] {
            assert!(t.on_initialize(&bad).is_err());
            assert_eq!(t.dem().unwrap().meshes().len(), before);
        }
        let mut mesh_setup = setup(1, 0.8);
        mesh_setup.interface = Some(crate::vehicle_cosim::InterfaceType::Mesh);
        assert!(t.on_initialize(&mesh_setup).is_err());
        t.on_initialize(&setup(1, 0.8)).unwrap();
        assert_eq!(t.dem().unwrap().meshes().len(), 1);
        // The load mass as a float.
        assert_eq!(t.dem().unwrap().meshes()[0].mass, 100.);
        let state = BodyState {
            pos: Vec3::new(0., 0., t.init_height - 0.005),
            rot: Quat::new(1., 0., 0., 0.),
            lin_vel: Vec3::ZERO,
            ang_vel: Vec3::new(0., 0., 1e-3),
        };
        t.update_rigid_proxy(0, &state);
        assert_eq!(t.dem().unwrap().meshes()[0].angular_velocity, state.ang_vel);
        let start = t.dem().unwrap().time();
        t.advance(1e-3).unwrap();
        // Ten terrain steps of 1e-4 s.
        assert!((t.dem().unwrap().time() - start - 1e-3).abs() < 1e-15);
        // The triangle lies on the bed: the grains push it up, off its
        // origin, with the torque of the DEM about the origin.
        let load = t.rigid_force(0);
        assert!(load.force.z > 0.);
        assert!(load.moment.norm() > 0.);
        assert_eq!(load.moment, t.dem().unwrap().mesh_torques()[0]);
        let before = t.dem().unwrap().meshes()[0].frame;
        let nan = BodyState {
            pos: Vec3::new(f64::NAN, 0., 0.),
            ..state
        };
        t.update_rigid_proxy(0, &nan);
        assert_eq!(t.dem().unwrap().meshes()[0].frame, before);
    }

    #[test]
    fn settling_limit_leaves_the_bed() {
        let mut t = small();
        t.construct().unwrap();
        let before = t.dem().unwrap().particles().to_vec();
        t.settling_time = 1e3;
        assert!(t.settle().is_err());
        assert_eq!(t.dem().unwrap().particles(), &before[..]);
        t.settling_time = 0.;
        assert_eq!(t.settle().unwrap().steps, 1);
    }

    #[test]
    fn settling_by_energy_integrator_and_interfaces() {
        let mut t = small();
        assert!(!t.supports_mesh());
        // With a checkpoint the height is unknown before construction.
        let mut c = small();
        // The domain is centered at the origin: the bed lies below z = 0.
        assert!(c.init_height() < 0.);
        assert!(c.set_checkpoint("1\n0 0 0 0 0 0 0 0 0 0\n"));
        assert_eq!(c.init_height(), 0.);
        // A count far above the limit is refused before any allocation.
        let mut c = small();
        assert!(c.set_checkpoint("10000000000000000\n"));
        assert!(c.construct().is_err());
        t.integrator = Integrator::Chung;
        t.settling_energy = Some(f64::MAX);
        let s = t.settle().unwrap();
        assert_eq!(t.dem().unwrap().integrator(), Integrator::Chung);
        // The energy test starts once the sum of the steps passes 0.1 s (the
        // sum of 1,000 steps of 1e-4 s does, by rounding), and reports the
        // kinetic energy of the bed as a float.
        assert_eq!(s.steps, 1000);
        let ke = t.kinetic_energy().unwrap();
        assert!(ke > 0. && s.kinetic_energy == f64::from(ke as f32), "{ke}");
    }
}
