//! `ChVehicleCosimTerrainNodeGranularOMP` with either contact method: a
//! container open at the top (`length` x `width`, walls `wall_thickness`
//! thick, the floor's top face at z = 0) filled with spheres of one radius and
//! density, generated on a grid, a hexagonal close packing or a Poisson-disk
//! sampling, in one volume or layer by layer. The bed settles under gravity
//! ([GranularOmpTerrain::settle]); one rigid proxy body per tire or track
//! shoe (BODY interface) carries the contact geometry of the object, follows
//! the state received at each exchange and returns the contact force and
//! torque of the last step. The system is the `ChSystemMulticoreSMC` or
//! `ChSystemMulticoreNSC` step with the multicore collision system
//! ([GranularSystem]). That step takes at most 16,384 bodies, so the bed holds
//! at most [MAX_PARTICLES] particles here.
//!
//! The C++ node keeps the rigid proxy at the origin until the first exchange,
//! gives it unit inertia and the mass `m_load_mass[i]`, and ignores the proxy
//! contact radius (the multicore collision system has no sweep radius for
//! triangles). The torque it returns is in the frame of the proxy body
//! (`GetBodyContactTorque` of Chrono::Multicore), as here.
//!
//! With the MESH interface each face of an object's mesh has a proxy body of
//! its own, rebuilt at each exchange: at the centroid of its vertices, with
//! their mean velocity, no rotation and the triangle through them. The
//! contact force of a face goes in equal parts to its vertices. The compiled
//! `UpdateMeshProxy` writes the triangles of every object from the first
//! triangle of the system on, so that with two meshed objects the first
//! takes the shapes of the second, whose own faces keep their shape of
//! construction; `compiled_quirks` does the same. Units are SI.

use super::chrono_terrain::{typed_spec, ChronoTerrainType};
use super::granular::{
    common_spec, mesh_triangles, object_contact_material, positive, sample_bed, settle_loop,
    spec_error, Layout,
};
pub use super::granular::{
    Sampling, SettleReport, SettleStats, MAX_CHECKPOINT_BYTES, MAX_SETTLING_OUTPUT_BYTES,
    MAX_SETTLING_STEPS,
};
use super::granular_system::GranularSystem;
use super::nodes::{substeps, Terrain, TerrainSetup};
use super::{BodyState, CosimError, InterfaceType, MeshContact, MeshState, TerrainForce};
use crate::chrono_io::csv::CsvWriter;
use crate::collision::system::{CollisionSystem, ModelShape, Narrowphase, ShapeInstance};
use crate::math::{Quat, Vec3};
use crate::multicore_contact::constraints::MAX_BODIES;
use crate::multicore_contact::smc::{Displacement, ForceModel, Settings as SmcSettings};
use crate::multicore_contact::system::RigidBody;
use crate::physics::contact_material::{
    ContactMaterial, ContactMaterialNsc, ContactMaterialSmc, ContactMethod,
};

/// Most particles of one bed: the bodies of [GranularSystem] less the
/// container and room for 383 proxies (a tracked vehicle has one per shoe).
pub const MAX_PARTICLES: usize = super::granular::MAX_PARTICLES;
/// Most contacts of one step.
pub const MAX_CONTACTS: usize = crate::multicore_contact::smc::MAX_SMC_CONTACTS;

/// Tag of every rigid obstacle body (`tag_obstacles`).
pub const TAG_OBSTACLES: i32 = 100;
/// Tag of the first particle; the others follow (`tag_particles`).
pub const TAG_PARTICLES: i32 = 200;
/// `ChVehicleCosimTerrainNodeGranularOMP`.
#[derive(Clone, Debug)]
pub struct GranularOmpTerrain {
    method: ContactMethod,
    /// Patch length (X) and width (Y), m.
    pub length: f64,
    pub width: f64,
    /// Container wall thickness (`SetWallThickness`), m.
    pub wall_thickness: f64,
    /// Particle radius (m) and material density (kg/m^3); set both with
    /// [Self::set_granular_material] to also set the collision envelope.
    pub radius: f64,
    pub density: f64,
    /// Collision envelope that the node asks for, m. Without effect under SMC:
    /// `ChSystemMulticoreSMC::Setup` sets the envelope to zero at every step.
    pub envelope: f64,
    /// Surface of the container and of every particle. NSC contact takes its
    /// friction coefficients and restitution, and its constant adhesion (N)
    /// as the cohesion.
    pub material: ContactMaterialSmc,
    pub model: ForceModel,
    pub tangential: Displacement,
    pub use_material_properties: bool,
    pub sampling: Sampling,
    /// Height of the generation volume (m), radius inflation factor and
    /// layer-by-layer generation (`SetSamplingMethod`).
    pub init_depth: f64,
    pub separation_factor: f64,
    pub in_layers: bool,
    /// Seed of the Poisson-disk sampling.
    pub seed: u64,
    /// `SetProxyContactRadius` (m); kept for the specification, without effect.
    pub proxy_radius: f64,
    pub fixed_proxies: bool,
    /// Integration step of the terrain system (`SetStepSize`), s.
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
    /// Reproduce the compiled C++: "PlainCoulomb" in a specification file
    /// selects nothing (the reader tests "Hertz" twice); the initial height
    /// sent before the bed exists is 0; zero broadphase bins are rejected.
    pub compiled_quirks: bool,
    settling_files: Vec<String>,
    settled: Option<(SettleStats, SettleReport)>,
    checkpoint: Option<String>,
    // Most particles, and most contacts of a step.
    limits: [usize; 2],
    system: Option<GranularSystem>,
    // `GetTag` of each body of the system.
    tags: Vec<i32>,
    // Moment of inertia of every particle, kg m^2.
    particle_inertia: f64,
    num_particles: usize,
    init_height: f64,
    proxies: Vec<usize>,
    mesh_proxies: Vec<MeshProxy>,
}

/// The proxy bodies of one meshed object (`ProxyBodySet`).
#[derive(Clone, Debug)]
struct MeshProxy {
    /// Body of the first face; the others follow.
    first: usize,
    /// Vertex indices of each face.
    faces: Vec<[usize; 3]>,
    vertices: usize,
}

impl GranularOmpTerrain {
    /// `ChVehicleCosimTerrainNodeGranularOMP(length, width, SMC)` with its
    /// defaults: radius 0.01 m, density 2000 kg/m^3, Poisson-disk sampling of
    /// a 0.2 m volume, walls 0.2 m, settling for 0.4 s, envelope 0.
    pub fn new(length: f64, width: f64) -> Option<Self> {
        Self::with_method(length, width, ContactMethod::Smc)
    }

    /// [Self::new] for the contact method `method`. The NSC node starts with
    /// an envelope of 1 mm.
    pub fn with_method(length: f64, width: f64, method: ContactMethod) -> Option<Self> {
        let envelope = match method {
            ContactMethod::Smc => 0.,
            ContactMethod::Nsc => 0.001,
        };
        (positive(length) && positive(width)).then(|| Self {
            method,
            length,
            width,
            wall_thickness: 0.2,
            radius: 0.01,
            density: 2000.,
            envelope,
            material: ContactMaterialSmc::default(),
            model: ForceModel::Hertz,
            tangential: Displacement::OneStep,
            use_material_properties: true,
            sampling: Sampling::PoissonDisk,
            init_depth: 0.2,
            separation_factor: 1.001,
            in_layers: false,
            seed: 0,
            proxy_radius: 5e-3,
            fixed_proxies: false,
            step_size: 1e-4,
            settling_time: 0.4,
            settling_energy: None,
            settling_output: false,
            settling_fps: 100.,
            compiled_quirks: false,
            settling_files: Vec::new(),
            settled: None,
            checkpoint: None,
            limits: [MAX_PARTICLES, MAX_CONTACTS],
            system: None,
            tags: Vec::new(),
            particle_inertia: 0.,
            num_particles: 0,
            init_height: 0.,
            proxies: Vec::new(),
            mesh_proxies: Vec::new(),
        })
    }

    /// `ChVehicleCosimTerrainNodeGranularOMP(SMC, specfile)`: the text of a
    /// GRANULAR_OMP specification such as
    /// `data/vehicle/cosim/terrain/granular_omp.json`. The envelope becomes a
    /// tenth of the radius and the adhesion of the material the cohesion
    /// pressure times the particle's cross-section, in single precision.
    /// Rejects texts above [super::MAX_SPEC_BYTES], missing or invalid
    /// entries. Unknown model and sampling names keep the previous choice,
    /// as in the C++. The C++ constructor leaves the settling duration
    /// unset; here it is that of [Self::new].
    pub fn from_json(text: &str, compiled_quirks: bool) -> Result<Self, CosimError> {
        Self::from_json_with(text, ContactMethod::Smc, compiled_quirks)
    }

    /// [Self::from_json] for the contact method `method`. The contact models
    /// of the file have no effect under NSC.
    pub fn from_json_with(
        text: &str,
        method: ContactMethod,
        compiled_quirks: bool,
    ) -> Result<Self, CosimError> {
        let (d, [length, width]) = typed_spec(text, ChronoTerrainType::GranularOmp)?;
        let mut t = Self::with_method(length, width, method).ok_or_else(spec_error)?;
        t.compiled_quirks = compiled_quirks;
        let c = common_spec(&d)?;
        if !t.set_granular_material(c.radius, c.density) {
            return Err(spec_error());
        }
        t.material = c.material;
        if let Some(sampling) = c.sampling {
            t.sampling = sampling;
        }
        t.init_depth = c.init_depth;
        t.separation_factor = c.separation_factor;
        t.in_layers = c.in_layers;
        let s = d.object("Simulation settings").ok_or_else(spec_error)?;
        match s.string("Normal contact model").ok_or_else(spec_error)? {
            "Hertz" => t.model = ForceModel::Hertz,
            "Hooke" => t.model = ForceModel::Hooke,
            "Flores" => t.model = ForceModel::Flores,
            "PlainCoulomb" if !compiled_quirks => t.model = ForceModel::PlainCoulomb,
            _ => {}
        }
        match s
            .string("Tangential displacement model")
            .ok_or_else(spec_error)?
        {
            "MultiStep" => t.tangential = Displacement::MultiStep,
            "OneStep" => t.tangential = Displacement::OneStep,
            "None" => t.tangential = Displacement::None,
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

    /// `SetGranularMaterial`: radius (m) and density (kg/m^3), and the
    /// collision envelope of a tenth of the radius. False, unchanged, unless
    /// both are finite and positive.
    pub fn set_granular_material(&mut self, radius: f64, density: f64) -> bool {
        let ok = positive(radius) && positive(density) && positive(0.1 * radius);
        if ok {
            self.radius = radius;
            self.density = density;
            self.envelope = 0.1 * radius;
        }
        ok
    }

    /// Lower the number of particles that construction accepts (at most
    /// [MAX_PARTICLES]) and the number of contacts that a step accepts (at
    /// most [MAX_CONTACTS]): the memory of a step grows with both. The faces
    /// of mesh proxies beyond the first 383 count as particles. A bed or
    /// step above them is refused. False, unchanged, for larger values or a
    /// constructed bed.
    pub fn set_limits(&mut self, particles: usize, contacts: usize) -> bool {
        let ok = particles <= MAX_PARTICLES && contacts <= MAX_CONTACTS && self.system.is_none();
        if ok {
            self.limits = [particles, contacts];
        }
        ok
    }

    /// `GetType` of the Chrono terrain nodes.
    pub fn terrain_type(&self) -> ChronoTerrainType {
        ChronoTerrainType::GranularOmp
    }

    /// `SetInputFromCheckpoint`: the text of a file that
    /// [Self::write_checkpoint] wrote, read at construction. False,
    /// unchanged, for a text above [MAX_CHECKPOINT_BYTES].
    pub fn set_checkpoint(&mut self, text: &str) -> bool {
        let ok = text.len() <= MAX_CHECKPOINT_BYTES;
        if ok {
            self.checkpoint = Some(text.to_owned());
        }
        ok
    }

    fn validate(&self) -> Result<(), CosimError> {
        let ok = positive(self.length)
            && positive(self.width)
            && self.wall_thickness.is_finite()
            && self.wall_thickness >= 0.
            && positive(self.radius)
            && positive(self.density)
            && self.envelope.is_finite()
            && self.envelope >= 0.
            && self.material.valid()
            && positive(self.init_depth)
            && positive(self.separation_factor)
            && self.proxy_radius.is_finite()
            && self.proxy_radius >= 0.
            && positive(self.step_size)
            && self.settling_time.is_finite()
            && self.settling_time >= 0.
            && positive(self.settling_fps)
            && self
                .settling_energy
                .is_none_or(|e| e.is_finite() && e >= 0.);
        if ok {
            Ok(())
        } else {
            Err(spec_error())
        }
    }

    /// `GetContactMethod` of the system.
    pub fn method(&self) -> ContactMethod {
        self.method
    }

    /// `m_material_terrain`: [Self::material] for the contact method.
    fn surface(&self) -> ContactMaterial {
        match self.method {
            ContactMethod::Smc => ContactMaterial::Smc(self.material),
            ContactMethod::Nsc => ContactMaterial::Nsc(ContactMaterialNsc {
                friction: self.material.friction,
                cohesion: self.material.constant_adhesion,
                ..ContactMaterialNsc::default()
            }),
        }
    }

    /// The multicore system of the terrain once constructed.
    pub fn system(&self) -> Option<&GranularSystem> {
        self.system.as_ref()
    }

    /// `GetTag` of body `i` of [Self::system]: -1 for the container, 0 for
    /// a proxy, [TAG_PARTICLES] onward for the particles.
    pub fn tag(&self, i: usize) -> Option<i32> {
        self.tags.get(i).copied()
    }

    /// Number of particles of the bed (0 before construction).
    pub fn num_particles(&self) -> usize {
        self.num_particles
    }

    /// Number of mesh vertices of object `i` with the MESH interface.
    pub fn mesh_vertices(&self, i: usize) -> Option<usize> {
        self.mesh_proxies.get(i).map(|p| p.vertices)
    }

    /// Proxy body of object `i` in [Self::system].
    pub fn proxy(&self, i: usize) -> Option<usize> {
        self.proxies.get(i).copied()
    }

    /// Separation of the particle centers: twice the inflated radius, at
    /// least the diameter (`ChGenerator::CalcMinSeparation` for SMC).
    fn delta(&self) -> f64 {
        let r = self.separation_factor * self.radius;
        let delta = 2.0 * r;
        delta.max(2. * self.radius)
    }

    /// The particle centers of `Construct`, after an upper estimate of their
    /// number against [MAX_PARTICLES] or the limit of [Self::set_limits].
    fn sample(&self) -> Result<Vec<Vec3>, CosimError> {
        self.validate()?;
        let r = self.separation_factor * self.radius;
        let (hx, hy) = (self.length / 2., self.width / 2.);
        let layout = if self.in_layers {
            Layout::Layers {
                first: r,
                depth: self.init_depth,
                offset: 0.,
            }
        } else {
            Layout::Block {
                center: self.init_depth / 2.,
                half: self.init_depth / 2. - r,
            }
        };
        sample_bed(
            self.sampling,
            false,
            self.seed,
            self.delta(),
            [hx, 0.],
            [hx - r, hy - r],
            layout,
            self.limits[0],
        )
    }

    /// `Construct`: the system, the container and the particles, with the
    /// state of a checkpoint if one was set. Does nothing once constructed.
    pub fn construct(&mut self) -> Result<(), CosimError> {
        if self.system.is_some() {
            return Ok(());
        }
        let points = self.sample()?;
        // Broadphase bins: integer halves of the diameters along X and Y.
        let bins = |d: f64| ((d / (2. * self.radius)).ceil() as i64 / 2).clamp(0, 1 << 20) as u32;
        let (mut bx, mut by) = (bins(self.length), bins(self.width));
        if bx == 0 || by == 0 {
            if self.compiled_quirks {
                return Err(CosimError::Invalid(
                    "zero broadphase bins along a patch side shorter than four radii",
                ));
            }
            bx = bx.max(1);
            by = by.max(1);
        }
        let mut collision = CollisionSystem::new(self.compiled_quirks);
        // ChSystemMulticoreSMC::Setup: no envelope.
        let envelope = match self.method {
            ContactMethod::Smc => 0.,
            ContactMethod::Nsc => self.envelope,
        };
        collision.set_envelope(envelope).ok_or_else(spec_error)?;
        collision.set_narrowphase(Narrowphase::Hybrid);
        collision
            .set_grid_resolution([bx, by, 1])
            .ok_or_else(spec_error)?;
        let (hx, hy, hz) = (self.length / 2., self.width / 2., 0.5 * self.init_depth);
        let ht = self.wall_thickness / 2.;
        collision
            .enable_active_box(
                Vec3::new(-ht, -hy - ht, -ht),
                Vec3::new(self.length + ht, hy + ht, 2. * hz + 2.),
            )
            .ok_or_else(spec_error)?;
        let sys = match self.method {
            ContactMethod::Smc => GranularSystem::smc(
                collision,
                SmcSettings {
                    model: self.model,
                    displacement: self.tangential,
                    use_material_properties: self.use_material_properties,
                    step: self.step_size,
                    ..SmcSettings::default()
                },
            ),
            ContactMethod::Nsc => GranularSystem::nsc(collision),
        };
        let mut sys = sys.ok_or_else(spec_error)?;
        sys.set_contact_limit(self.limits[1]);
        let surface = self.surface();
        // Family 0, colliding with every family.
        let family = (1, 0x7fff);
        let mut tags = Vec::with_capacity(points.len() + 1);
        // The container: tag -1, mass 1 kg, unit inertia, fixed, five boxes.
        let (l, w, t, d) = (
            self.length,
            self.width,
            self.wall_thickness,
            self.init_depth,
        );
        let boxes = [
            (Vec3::new(l, w, t), Vec3::new(hx, 0., -ht)),
            (Vec3::new(t, w, d + t), Vec3::new(l + ht, 0., hz - ht)),
            (Vec3::new(t, w, d + t), Vec3::new(-ht, 0., hz - ht)),
            (Vec3::new(l, t, d + t), Vec3::new(hx, hy + ht, hz - ht)),
            (Vec3::new(l, t, d + t), Vec3::new(hx, -hy - ht, hz - ht)),
        ];
        let walls: Vec<ShapeInstance> = boxes
            .iter()
            .map(|&(size, position)| ShapeInstance {
                shape: ModelShape::Box { half: size * 0.5 },
                position,
                rotation: Quat::new(1., 0., 0., 0.),
            })
            .collect();
        let walls: Vec<_> = walls.into_iter().map(|s| (s, surface)).collect();
        let unit = Vec3::new(1., 1., 1.);
        let mut container = body(1., unit, Vec3::ZERO)?;
        container.set_fixed(true);
        sys.add_body(container, family, &walls)
            .ok_or_else(spec_error)?;
        tags.push(-1);
        // Particles: ChSphere volume and gyration, tags from 200.
        let r = self.radius;
        let volume = 4.0 / 3.0 * std::f64::consts::PI * r * r * r;
        let mass = self.density * volume;
        let j = mass * (2. / 5.0 * r * r);
        let sphere = [(
            ShapeInstance {
                shape: ModelShape::Sphere { radius: r },
                position: Vec3::ZERO,
                rotation: Quat::new(1., 0., 0., 0.),
            },
            surface,
        )];
        for (k, p) in points.iter().enumerate() {
            let particle = body(mass, Vec3::new(j, j, j), *p)?;
            sys.add_body(particle, family, &sphere)
                .ok_or_else(spec_error)?;
            tags.push(TAG_PARTICLES + k as i32);
        }
        if let Some(text) = &self.checkpoint {
            read_checkpoint(text, &mut sys, &tags, points.len())?;
        }
        self.num_particles = points.len();
        self.init_height = current_height(&sys, &tags, TAG_PARTICLES) + self.radius;
        self.particle_inertia = j;
        self.system = Some(sys);
        self.tags = tags;
        Ok(())
    }

    /// `CalcCurrentHeight`: the largest Z of a particle center, m (with
    /// `compiled_quirks` also of a mesh proxy).
    pub fn current_height(&self) -> Option<f64> {
        Some(current_height(
            self.system.as_ref()?,
            &self.tags,
            self.first_tag(),
        ))
    }

    /// The least tag of the bodies that the height and the kinetic energy of
    /// the bed count: the particles. The compiled node counts every positive
    /// tag, so also the faces of a mesh proxy but the first.
    fn first_tag(&self) -> i32 {
        if self.compiled_quirks {
            1
        } else {
            TAG_PARTICLES
        }
    }

    /// `CalcTotalKineticEnergy` of the particles, J (with `compiled_quirks`
    /// also of the mesh proxies).
    pub fn kinetic_energy(&self) -> Option<f64> {
        Some(kinetic_energy(
            self.system.as_ref()?,
            &self.tags,
            self.first_tag(),
            self.particle_inertia,
        ))
    }

    /// `CalculatePackingDensity`: the packing density and the depth (m) of
    /// the material, from the highest particle center down to z = 0.
    pub fn packing_density(&self) -> Option<(f64, f64)> {
        let depth = self.current_height()?;
        let vt = self.length * self.width * depth;
        let r = self.radius;
        let vs = self.num_particles as f64 * (4.0 / 3.0) * std::f64::consts::PI * r.powi(3);
        Some((vs / vt, depth))
    }

    /// `Settle`: construct, then step until the settling time or energy is
    /// reached (at least one step), and take the new height of the bed.
    /// Rejects the settings that construction rejects (checked again on a
    /// built bed), more than [MAX_SETTLING_STEPS] steps and settling files of
    /// more than [MAX_SETTLING_OUTPUT_BYTES] together, the system unchanged.
    pub fn settle(&mut self) -> Result<SettleStats, CosimError> {
        // A built bed skips the checks of construction: the settings may
        // have changed since.
        self.validate()?;
        self.construct()?;
        let Some(mut sys) = self.system.clone() else {
            return Err(CosimError::Phase("granular terrain not constructed"));
        };
        let (eta0, depth0) = self.packing_density().ok_or_else(spec_error)?;
        let (tags, j) = (&self.tags, self.particle_inertia);
        let first = self.first_tag();
        // The steps between two files, above any step count when it overflows
        // the `int` of the C++.
        let every = (1. / (self.settling_fps * self.step_size)).ceil().max(1.);
        let every = every.min(MAX_SETTLING_STEPS as f64 + 1.) as usize;
        let (mut files, mut bytes, mut count) = (Vec::new(), 0usize, 0usize);
        let (steps, time, ke, max_contacts, cum_contacts) = settle_loop(
            &mut sys,
            self.step_size,
            self.settling_time,
            self.settling_energy,
            |sys, h| {
                let contacts = sys.step(h)?;
                if self.settling_output && count.is_multiple_of(every) {
                    let text = particle_file(sys, tags).ok_or_else(spec_error)?;
                    bytes += text.len();
                    if bytes > MAX_SETTLING_OUTPUT_BYTES {
                        return Err(CosimError::Invalid(
                            "settling files above MAX_SETTLING_OUTPUT_BYTES",
                        ));
                    }
                    files.push(text);
                }
                count += 1;
                Ok(contacts)
            },
            |sys| kinetic_energy(sys, tags, first, j),
        )?;
        self.system = Some(sys);
        self.settling_files = files;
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

    /// `WriteCheckpoint`: time, number of particles, then tag, position,
    /// rotation, velocity and quaternion derivative of each particle, one per
    /// line (`ChWriterCSV(" ")`: 6 significant digits, a space after each
    /// value). None before construction.
    pub fn write_checkpoint(&self) -> Option<String> {
        let sys = self.system.as_ref()?;
        let mut csv = CsvWriter::new(" ")?;
        csv.real(sys.time())?.endl()?;
        csv.int(i64::try_from(self.num_particles).ok()?)?.endl()?;
        for (b, &tag) in particles(sys, &self.tags) {
            csv.int(i64::from(tag))?
                .vec3(b.position())?
                .quat(b.rotation())?
                .vec3(b.velocity())?
                .quat(b.rotation_dt())?
                .endl()?;
        }
        Some(csv.file_text(""))
    }

    /// `OnOutputData` (`simulation/simulation_N.dat`): the lines of
    /// `WriteParticleInformation`, position (m) and velocity (m/s) of each
    /// particle. None before construction.
    pub fn particle_file(&self) -> Option<String> {
        particle_file(self.system.as_ref()?, &self.tags)
    }

    /// The files `settling/settling_N.dat` of the last [Self::settle], from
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
}

impl GranularOmpTerrain {
    /// `UpdateMeshProxy`: move the faces of object `i`. False, with every
    /// proxy where it was, for no such object, another number of vertices or a
    /// state without finite centroids, velocities and edges.
    pub fn move_mesh(&mut self, i: usize, state: &MeshState) -> bool {
        let (Some(sys), Some(proxy)) = (&mut self.system, self.mesh_proxies.get(i)) else {
            return false;
        };
        let (p, v) = (&state.vpos, &state.vvel);
        let finite = |a: &[Vec3]| a.len() == proxy.vertices && a.iter().all(|x| x.is_finite());
        if !finite(p) || !finite(v) {
            return false;
        }
        // The body whose triangle the C++ writes for face `it`.
        let quirk = self.compiled_quirks;
        let target = |it: usize| {
            if !quirk {
                return Some(proxy.first + it);
            }
            let mut it = it;
            for q in &self.mesh_proxies {
                if it < q.faces.len() {
                    return Some(q.first + it);
                }
                it -= q.faces.len();
            }
            None
        };
        const THIRD: f64 = 1. / 3.;
        // Every face first: finite vertices of 1e308 m have no finite centroid.
        let mut next = Vec::with_capacity(proxy.faces.len());
        for (it, &[a, b, c]) in proxy.faces.iter().enumerate() {
            let position = (p[a] + p[b] + p[c]) * THIRD;
            let velocity = (v[a] + v[b] + v[c]) * THIRD;
            let local = [p[a] - position, p[b] - position, p[c] - position];
            let Some(mut body) = sys.bodies().get(proxy.first + it).cloned() else {
                return false;
            };
            let ok = body.set_position(position)
                && body.set_rotation(Quat::IDENTITY)
                && body.set_velocity(velocity)
                && body.set_angular_velocity_local(Vec3::ZERO)
                && local.iter().all(|x| x.is_finite());
            if !ok {
                return false;
            }
            next.push((body, local));
        }
        for (it, (body, local)) in next.into_iter().enumerate() {
            if let Some(slot) = sys.body_mut(proxy.first + it) {
                *slot = body;
            }
            if let Some(body) = target(it) {
                sys.set_triangle(body, local);
            }
        }
        true
    }

    /// `CreateMeshProxy`: a body per face of the only mesh of object `i`, with
    /// an equal part of its load mass and a triangle that the first exchange
    /// replaces.
    fn add_mesh_proxy(
        &self,
        setup: &TerrainSetup,
        i: usize,
        sys: &mut GranularSystem,
        family: (i16, i16),
    ) -> Result<MeshProxy, CosimError> {
        let bad = || CosimError::Invalid("unsupported proxy geometry");
        let shape = *setup.object_map.get(i).ok_or_else(bad)?;
        let geometry = setup.geometry.get(shape).ok_or_else(bad)?;
        let [mesh] = &geometry.meshes[..] else {
            return Err(bad());
        };
        let vertices = mesh.vertices.len();
        let index = |k: i32| usize::try_from(k).ok().filter(|&k| k < vertices);
        let faces: Vec<[usize; 3]> = mesh
            .face_vertices
            .iter()
            .map(|&[a, b, c]| Some([index(a)?, index(b)?, index(c)?]))
            .collect::<Option<_>>()
            .ok_or_else(bad)?;
        let first = sys.bodies().len();
        // Checked before any body is built.
        let most = self.limits[0] + (MAX_BODIES - MAX_PARTICLES);
        if faces.is_empty() || first + faces.len() > most {
            return Err(CosimError::Invalid("too many or no faces of a mesh proxy"));
        }
        let load = *setup.load_mass.get(shape).ok_or_else(bad)?;
        let mass = load / faces.len() as f64;
        let inertia = 1e-3 * mass * 0.1;
        let material = object_contact_material(setup, i, mesh.material, self.method)?;
        const LEN: f64 = 0.1;
        let triangle = ShapeInstance {
            shape: ModelShape::Triangle([
                Vec3::new(LEN, 0., 0.),
                Vec3::new(0., LEN, 0.),
                Vec3::new(0., 0., LEN),
            ]),
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        let shapes = [(triangle, material)];
        let mut proxy = body(mass, Vec3::new(inertia, inertia, inertia), Vec3::ZERO)?;
        proxy.set_fixed(self.fixed_proxies);
        for _ in &faces {
            sys.add_body(proxy.clone(), family, &shapes)
                .ok_or_else(bad)?;
        }
        Ok(MeshProxy {
            first,
            faces,
            vertices,
        })
    }
}

/// The particles (tag of at least [TAG_PARTICLES]) with their tags.
fn particles<'a>(
    sys: &'a GranularSystem,
    tags: &'a [i32],
) -> impl Iterator<Item = (&'a RigidBody, &'a i32)> {
    let bodies = sys.bodies().iter().zip(tags);
    bodies.filter(|(_, &t)| t >= TAG_PARTICLES)
}

/// `WriteParticleInformation` in a file of its own.
fn particle_file(sys: &GranularSystem, tags: &[i32]) -> Option<String> {
    let mut csv = CsvWriter::new(" ")?;
    for (b, _) in particles(sys, tags) {
        csv.vec3(b.position())?.vec3(b.velocity())?.endl()?;
    }
    Some(csv.file_text(""))
}

/// A body at rest at `position`, unrotated: mass (kg) and the diagonal of
/// the inertia (kg m^2).
fn body(mass: f64, inertia: Vec3, position: Vec3) -> Result<RigidBody, CosimError> {
    RigidBody::new(
        mass,
        inertia,
        Vec3::ZERO,
        position,
        Quat::new(1., 0., 0., 0.),
    )
    .ok_or_else(spec_error)
}

/// The highest center of the bodies with a tag of at least `first`, m.
fn current_height(sys: &GranularSystem, tags: &[i32], first: i32) -> f64 {
    sys.bodies()
        .iter()
        .zip(tags)
        .filter(|(_, &t)| t >= first)
        .map(|(b, _)| b.position().z)
        .fold(-f64::MAX, f64::max)
}

/// `CalcTotalKineticEnergy` of the bodies with a tag of at least `first`: the
/// particles have the moment of inertia `j`, a face of a mesh proxy the one
/// that `CreateMeshProxy` gives it.
fn kinetic_energy(sys: &GranularSystem, tags: &[i32], first: i32, j: f64) -> f64 {
    let mut ke = 0.;
    for (b, &tag) in sys.bodies().iter().zip(tags).filter(|(_, &t)| t >= first) {
        let j = if tag >= TAG_PARTICLES {
            j
        } else {
            1e-3 * b.mass() * 0.1
        };
        let w = b.angular_velocity_parent();
        let v = b.velocity();
        let jw = Vec3::new(j * w.x, j * w.y, j * w.z);
        ke +=
            b.mass() * (v.x * v.x + v.y * v.y + v.z * v.z) + (w.x * jw.x + w.y * jw.y + w.z * jw.z);
    }
    0.5 * ke
}

/// The particle states of a checkpoint text, each rotation scaled to unit
/// length; rejects a count other than `particles`, a missing or non-finite
/// value, a rotation norm outside 0.5 to 1.5 and a tag that differs.
fn read_checkpoint(
    text: &str,
    sys: &mut GranularSystem,
    tags: &[i32],
    particles: usize,
) -> Result<(), CosimError> {
    let bad = || CosimError::Invalid("granular checkpoint");
    let mut lines = text.lines();
    lines.next().ok_or_else(bad)?;
    let count: usize = lines
        .next()
        .and_then(|l| l.split_whitespace().next())
        .and_then(|v| v.parse().ok())
        .ok_or_else(bad)?;
    if count != particles {
        return Err(CosimError::Invalid(
            "inconsistent number of particles in checkpoint",
        ));
    }
    let start = tags.len() - particles;
    let mut states = Vec::with_capacity(particles);
    for want in &tags[start..] {
        let line = lines.next().ok_or_else(bad)?;
        let mut it = line.split_whitespace();
        let tag: i32 = it.next().and_then(|v| v.parse().ok()).ok_or_else(bad)?;
        let mut v = [0f64; 14];
        for x in v.iter_mut() {
            *x = it.next().and_then(|t| t.parse().ok()).ok_or_else(bad)?;
        }
        if tag != *want || v.iter().any(|x| !x.is_finite()) {
            return Err(bad());
        }
        let q = Quat::new(v[3], v[4], v[5], v[6]);
        let n = (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
        if !(n > 0.5 && n < 1.5) {
            return Err(bad());
        }
        states.push(v);
    }
    for (k, v) in states.into_iter().enumerate() {
        let b = sys.body_mut(start + k).ok_or_else(bad)?;
        // Six digits leave the norm up to about 1e-6 from 1, which the step
        // refuses; the C++ keeps the quaternion as read (SetRot).
        let q = Quat::new(v[3], v[4], v[5], v[6]);
        let inv = 1. / (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
        let q = Quat::new(q.w * inv, q.x * inv, q.y * inv, q.z * inv);
        let ok = b.set_position(Vec3::new(v[0], v[1], v[2]))
            && b.set_rotation(q)
            && b.set_velocity(Vec3::new(v[7], v[8], v[9]))
            && b.set_rotation_dt(Quat::new(v[10], v[11], v[12], v[13]));
        if !ok {
            return Err(bad());
        }
    }
    Ok(())
}

/// The collision shapes of one tire or shoe geometry, in the body frame:
/// boxes, spheres, cylinders and triangle meshes (`CreateCollisionShapes`),
/// each with the SMC material of its index.
fn proxy_shapes(
    setup: &TerrainSetup,
    i: usize,
    method: ContactMethod,
) -> Result<Vec<(ShapeInstance, ContactMaterial)>, CosimError> {
    let bad = || CosimError::Invalid("unsupported proxy geometry");
    let shape = *setup.object_map.get(i).ok_or_else(bad)?;
    let g = setup.geometry.get(shape).ok_or_else(bad)?;
    if g.hulls != 0 {
        return Err(bad());
    }
    let material = |k: i32| object_contact_material(setup, i, k, method);
    let unit = Quat::new(1., 0., 0., 0.);
    let mut out = Vec::new();
    for b in &g.boxes {
        let shape = ModelShape::Box { half: b.dims * 0.5 };
        out.push((
            ShapeInstance {
                shape,
                position: b.pos,
                rotation: b.rot,
            },
            material(b.material)?,
        ));
    }
    for s in &g.spheres {
        let shape = ModelShape::Sphere { radius: s.radius };
        out.push((
            ShapeInstance {
                shape,
                position: s.pos,
                rotation: unit,
            },
            material(s.material)?,
        ));
    }
    for c in &g.cylinders {
        let shape = ModelShape::Cylinder {
            radius: c.radius,
            height: c.length,
        };
        out.push((
            ShapeInstance {
                shape,
                position: c.pos,
                rotation: c.rot,
            },
            material(c.material)?,
        ));
    }
    for m in &g.meshes {
        let faces = mesh_triangles(m)?;
        let shape = ModelShape::TriangleMesh(faces);
        out.push((
            ShapeInstance {
                shape,
                position: Vec3::ZERO,
                rotation: unit,
            },
            material(m.material)?,
        ));
    }
    if out.is_empty() {
        return Err(bad());
    }
    Ok(out)
}

impl Terrain for GranularOmpTerrain {
    /// The height of the bed: constructed, the highest particle center plus
    /// the radius. Before construction the C++ node sends its initial value
    /// 0 (with `compiled_quirks`); here it is the height that the bed will
    /// have.
    fn init_height(&self) -> f64 {
        if self.system.is_some() || self.compiled_quirks {
            return self.init_height;
        }
        self.sample()
            .ok()
            .and_then(|p| p.iter().map(|p| p.z).reduce(f64::max))
            .map_or(0., |z| z + self.radius)
    }

    fn supports_mesh(&self) -> bool {
        true
    }

    /// `OnInitialize`: construct the bed if needed, reset the time and add
    /// the proxies of each object: one rigid body, or one per mesh face.
    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
        self.construct()?;
        let Some(before) = self.system.clone() else {
            return Err(CosimError::Phase("granular terrain not constructed"));
        };
        let mut sys = before;
        let mut tags = self.tags.clone();
        let mut proxies = Vec::with_capacity(setup.locations.len());
        let mut mesh_proxies = Vec::new();
        // Family 1, not colliding with family 1.
        let group: i16 = 1 << 1;
        let family = (group, 0x7fff & !group);
        let mesh = setup.interface == Some(InterfaceType::Mesh);
        for i in 0..setup.locations.len() {
            if mesh {
                let proxy = self.add_mesh_proxy(setup, i, &mut sys, family)?;
                tags.extend((0..proxy.faces.len()).map(|it| it as i32));
                mesh_proxies.push(proxy);
                continue;
            }
            let shapes = proxy_shapes(setup, i, self.method)?;
            // The load of the object's shape (the C++ reads m_load_mass[i],
            // past the single shoe mass for shoe 1 on).
            let shape = setup.object_map.get(i).copied().unwrap_or(0);
            let mass = *setup
                .load_mass
                .get(shape)
                .ok_or(CosimError::Invalid("no load mass"))?;
            let mut proxy = body(mass, Vec3::new(1., 1., 1.), Vec3::ZERO)?;
            proxy.set_fixed(self.fixed_proxies);
            let id = sys
                .add_body(proxy, family, &shapes)
                .ok_or(CosimError::Invalid("unsupported proxy geometry"))?;
            proxies.push(id);
            tags.push(0);
        }
        sys.reset_time();
        self.system = Some(sys);
        self.tags = tags;
        self.proxies = proxies;
        self.mesh_proxies = mesh_proxies;
        Ok(())
    }

    /// `UpdateRigidProxy`: position, velocity, rotation, then the angular
    /// velocity in the absolute frame.
    fn update_rigid_proxy(&mut self, i: usize, state: &BodyState) {
        let body = match (&mut self.system, self.proxies.get(i)) {
            (Some(sys), Some(&id)) => sys.body_mut(id),
            _ => None,
        };
        if let Some(b) = body {
            // A non-finite state leaves the proxy where it was.
            let mut next = b.clone();
            if next.set_position(state.pos)
                && next.set_velocity(state.lin_vel)
                && next.set_rotation(state.rot)
                && next.set_angular_velocity_parent(state.ang_vel)
            {
                *b = next;
            }
        }
    }

    /// `GetForceRigidProxy`: the contact force (absolute frame) and torque
    /// (proxy frame) of the last step, at the origin.
    fn rigid_force(&mut self, i: usize) -> TerrainForce {
        match (&self.system, self.proxies.get(i)) {
            (Some(sys), Some(&id)) => {
                let (force, moment) = sys.contact_load(id);
                TerrainForce {
                    point: Vec3::ZERO,
                    force,
                    moment,
                }
            }
            _ => TerrainForce::default(),
        }
    }

    /// [Self::move_mesh]; a refused state leaves the proxies where they were.
    fn update_mesh_proxy(&mut self, i: usize, state: &MeshState) {
        self.move_mesh(i, state);
    }

    /// `GetForceMeshProxy`: the vertices of the faces in contact, in
    /// ascending order (the C++ lists them in the order of a hash map), with
    /// a third of the force of each of their faces.
    fn mesh_force(&mut self, i: usize) -> MeshContact {
        let (Some(sys), Some(proxy)) = (&self.system, self.mesh_proxies.get(i)) else {
            return MeshContact::default();
        };
        const THIRD: f64 = 1. / 3.;
        let mut map = std::collections::BTreeMap::new();
        for (it, face) in proxy.faces.iter().enumerate() {
            let (f, _) = sys.contact_load(proxy.first + it);
            // IsZero(real3).
            if [f.x, f.y, f.z].iter().all(|c| c.abs() < f64::EPSILON) {
                continue;
            }
            for &k in face {
                *map.entry(k as i32).or_insert(Vec3::ZERO) += f * THIRD;
            }
        }
        let (vidx, vforce) = map.into_iter().unzip();
        MeshContact { vidx, vforce }
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        let Some(sys) = &mut self.system else {
            return Err(CosimError::Phase("granular terrain not initialized"));
        };
        for h in substeps(step_size, self.step_size)? {
            sys.step(h)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn small() -> GranularOmpTerrain {
        let mut t = GranularOmpTerrain::new(0.3, 0.14).unwrap();
        assert!(t.set_granular_material(0.02, 2000.));
        t.sampling = Sampling::RegularGrid;
        t.init_depth = 0.1;
        t.step_size = 5e-4;
        t.settling_time = 5e-4;
        t
    }

    #[test]
    fn defaults_and_refused_values() {
        let t = GranularOmpTerrain::new(2., 1.).unwrap();
        assert_eq!((t.radius, t.density, t.wall_thickness), (0.01, 2000., 0.2));
        assert_eq!(
            (t.init_depth, t.separation_factor, t.settling_time),
            (0.2, 1.001, 0.4)
        );
        assert_eq!(
            (t.sampling, t.envelope, t.proxy_radius),
            (Sampling::PoissonDisk, 0., 5e-3)
        );
        for (l, w) in [(0., 1.), (1., -1.), (f64::NAN, 1.), (1., f64::INFINITY)] {
            assert!(GranularOmpTerrain::new(l, w).is_none());
        }
        let mut t = small();
        for (r, d) in [(0., 1.), (0.01, 0.), (f64::NAN, 1.), (-1., 1.)] {
            assert!(!t.set_granular_material(r, d));
            assert_eq!((t.radius, t.density, t.envelope), (0.02, 2000., 0.002));
        }
        let spec = include_str!("../../../data/vehicle/cosim/terrain/granular_omp.json");
        let t = GranularOmpTerrain::from_json(spec, false).unwrap();
        assert_eq!((t.length, t.width, t.radius), (8., 3., 0.02));
        assert_eq!(
            (t.tangential, t.fixed_proxies, t.in_layers),
            (Displacement::MultiStep, true, true)
        );
        let cohesion = (std::f64::consts::PI * 0.02 * 0.02 * 20.) as f32;
        assert_eq!(t.material.constant_adhesion, cohesion);
        for bad in [
            spec.replace("GRANULAR_OMP", "SCM"),
            spec.replace("\"Radius\": 0.02", "\"Radius\": 0"),
            spec.replace("\"Poisson ratio\": 0.3", "\"Poisson ratio\": 0.7"),
            spec.replace(
                "\"Initialize in layers\": true",
                "\"Initialize in layers\": 1",
            ),
            spec.replace("\"Kn\": 1e7", "\"Kn\": -1"),
            spec.replace("\"Proxy contact radius\": 0.002,", ""),
            spec.to_owned() + &" ".repeat(super::super::MAX_SPEC_BYTES),
        ] {
            assert!(GranularOmpTerrain::from_json(&bad, false).is_err());
        }
        // An unknown sampling name keeps the Poisson disk of the constructor.
        let t =
            GranularOmpTerrain::from_json(&spec.replace("POISSON_DISK", "OTHER"), false).unwrap();
        assert_eq!(t.sampling, Sampling::PoissonDisk);
        let t =
            GranularOmpTerrain::from_json(&spec.replace("\"Hertz\"", "\"PlainCoulomb\""), false)
                .unwrap();
        assert_eq!(t.model, ForceModel::PlainCoulomb);
        let t = GranularOmpTerrain::from_json(&spec.replace("\"Hertz\"", "\"PlainCoulomb\""), true)
            .unwrap();
        assert_eq!(t.model, ForceModel::Hertz);
    }

    #[test]
    fn particle_limit_is_checked_before_sampling() {
        // A grid in two layers of 100 x 80 columns: exactly MAX_PARTICLES.
        let mut t = small();
        t.in_layers = true;
        (t.length, t.width) = (4., 3.2);
        t.construct().unwrap();
        assert_eq!(t.num_particles(), MAX_PARTICLES);
        // 100 x 81 columns (estimate 100 x 82) is refused.
        let mut t = small();
        t.in_layers = true;
        (t.length, t.width) = (4., 3.25);
        assert!(t.construct().is_err());
        assert!(t.system().is_none() && t.num_particles() == 0);
        // Lower limits, for construction and for the contacts of a step.
        let mut t = small();
        t.construct().unwrap();
        let n = t.num_particles();
        assert!(!t.set_limits(n, MAX_CONTACTS));
        let mut t = small();
        assert!(!t.set_limits(MAX_PARTICLES + 1, 1) && !t.set_limits(1, MAX_CONTACTS + 1));
        assert!(t.set_limits(n - 1, MAX_CONTACTS));
        assert!(t.construct().is_err() && t.system().is_none());
        for method in [ContactMethod::Smc, ContactMethod::Nsc] {
            // Both start with one contact per grain of the lower layer.
            let mut t = small();
            t.method = method;
            t.envelope = 0.002;
            t.settle().unwrap();
            t.advance(5e-3).unwrap();
            let contacts = t.system().unwrap().contacts().len();
            assert!(contacts > 1);
            let mut u = small();
            u.method = method;
            u.envelope = 0.002;
            assert!(u.set_limits(MAX_PARTICLES, 0));
            u.construct().unwrap();
            let before = format!("{:?}", u.system());
            u.settling_time = 5e-3;
            assert!(u.settle().is_err());
            assert_eq!(format!("{:?}", u.system()), before);
        }
    }

    #[test]
    fn nsc_bed_starts_with_its_own_defaults_and_clock() {
        use crate::mbs_yaml::utils::{ContactMaterial as MaterialData, SphereShape};
        use crate::vehicle_cosim::CosimGeometry;
        let nsc = ContactMethod::Nsc;
        assert!(GranularOmpTerrain::with_method(0., 1., nsc).is_none());
        let mut t = GranularOmpTerrain::with_method(0.3, 0.14, nsc).unwrap();
        assert_eq!((t.method(), t.envelope), (nsc, 0.001));
        assert!(t.set_granular_material(0.02, 2000.));
        assert_eq!(t.envelope, 0.1 * 0.02);
        t.sampling = Sampling::RegularGrid;
        t.init_depth = 0.1;
        (t.step_size, t.settling_time) = (1e-3, 3e-3);
        t.settle().unwrap();
        let sys = t.system().unwrap();
        assert!(sys.as_smc().is_none() && sys.time() > 2e-3);
        // The floor carries the bed: a downward force on the container.
        assert!(sys.contact_load(0).0.z < 0.);
        assert_eq!(sys.contact_load(usize::MAX), (Vec3::ZERO, Vec3::ZERO));
        // The exchange starts at time zero with one proxy over the bed.
        let setup = TerrainSetup {
            geometry: vec![CosimGeometry {
                materials: vec![MaterialData::default()],
                spheres: vec![SphereShape {
                    pos: Vec3::ZERO,
                    radius: 0.05,
                    material: 0,
                    color: Default::default(),
                }],
                ..CosimGeometry::default()
            }],
            object_map: vec![0],
            load_mass: vec![5.],
            locations: vec![Vec3::ZERO],
            ..TerrainSetup::default()
        };
        t.on_initialize(&setup).unwrap();
        let bodies = t.system().unwrap().bodies().len();
        assert_eq!((t.proxy(0), t.tag(bodies - 1)), (Some(bodies - 1), Some(0)));
        assert_eq!(t.system().unwrap().time(), 0.);
        t.update_rigid_proxy(
            0,
            &BodyState {
                pos: Vec3::new(0.15, 0., 0.1),
                ..BodyState::default()
            },
        );
        t.advance(1e-3).unwrap();
        // The grains push the overlapping ball up and away in one step.
        assert!(t.rigid_force(0).force.z > 0.);
        t.advance(1e-3).unwrap();
        assert!((t.system().unwrap().time() - 2e-3).abs() < 1e-15);
        // A surface of the other contact method is refused, nothing added.
        let mut sys = t.system().unwrap().clone();
        let ball = ShapeInstance {
            shape: ModelShape::Sphere { radius: 0.1 },
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        let smc = ContactMaterial::Smc(ContactMaterialSmc::default());
        let unit = Vec3::new(1., 1., 1.);
        let one = body(1., unit, Vec3::ZERO).unwrap();
        assert_eq!(sys.add_body(one.clone(), (1, 0x7fff), &[(ball, smc)]), None);
        assert_eq!(sys.add_body(one, (1, 0x7fff), &[]), None);
        assert_eq!(sys.bodies().len(), bodies);
    }

    #[test]
    fn checkpoint_round_trip_and_rejections() {
        let mut t = small();
        t.settling_time = 5e-3;
        t.settle().unwrap();
        let text = t.write_checkpoint().unwrap();
        let mut u = small();
        assert!(u.set_checkpoint(&text));
        u.construct().unwrap();
        let (a, b) = (t.system().unwrap(), u.system().unwrap());
        for (i, (x, y)) in a.bodies().iter().zip(b.bodies()).enumerate().skip(1) {
            // Six significant digits.
            let (p, q) = (x.position(), y.position());
            assert!((p - q).norm() <= 1e-5 * p.norm().max(1e-3));
            assert_eq!(t.tag(i), u.tag(i));
        }
        let n = t.num_particles();
        let wrong = text.replacen(&format!("\n{n} \n"), &format!("\n{} \n", n + 1), 1);
        assert_ne!(wrong, text);
        let mut v = small();
        assert!(v.set_checkpoint(&wrong));
        assert!(v.construct().is_err() && v.system().is_none());
        let mut v = small();
        assert!(v.set_checkpoint(&text.replacen("\n200 ", "\n201 ", 1)));
        assert!(v.construct().is_err());
        let mut v = small();
        assert!(!v.set_checkpoint(&" ".repeat(MAX_CHECKPOINT_BYTES + 1)));
        assert!(v.set_checkpoint(&" ".repeat(MAX_CHECKPOINT_BYTES)));
    }

    #[test]
    fn proxies_heights_and_interfaces() {
        use crate::mbs_yaml::utils::{ContactMaterial as MaterialData, SphereShape};
        use crate::vehicle_cosim::{BodyState, CosimGeometry};
        // SupportsMeshInterface of the C++ node; the mesh proxies are compared
        // with the compiled node in tests/vehicle_cosim_granular_omp.rs.
        let mut t = small();
        assert!(t.supports_mesh());
        // Before construction: the highest center of the bed plus the radius.
        let top = t
            .sample()
            .unwrap()
            .iter()
            .map(|p| p.z)
            .fold(f64::MIN, f64::max);
        assert_eq!(t.init_height(), top + 0.02);
        // Two free proxies overlapping by half a radius, above the bed:
        // proxies do not collide with each other.
        t.fixed_proxies = false;
        let sphere = SphereShape {
            pos: Vec3::ZERO,
            radius: 0.05,
            material: 0,
            color: None,
        };
        let geometry = CosimGeometry {
            materials: vec![MaterialData::default()],
            spheres: vec![sphere],
            ..CosimGeometry::default()
        };
        let setup = TerrainSetup {
            locations: vec![Vec3::ZERO; 2],
            geometry: vec![geometry.clone()],
            object_map: vec![0, 0],
            load_mass: vec![10.],
            ..TerrainSetup::default()
        };
        t.on_initialize(&setup).unwrap();
        let high = BodyState {
            pos: Vec3::new(0., 0., top + 0.1),
            rot: Quat::new(1., 0., 0., 0.),
            ..BodyState::default()
        };
        for i in 0..2 {
            let pos = high.pos + Vec3::new(0.075 * i as f64, 0., 0.);
            t.update_rigid_proxy(i, &BodyState { pos, ..high });
        }
        t.advance(t.step_size).unwrap();
        assert!(t.system().unwrap().contacts().is_empty());
        // A non-finite state leaves the proxy where it was, and the bed steps.
        let id = t.proxy(0).unwrap();
        let before = t.system().unwrap().bodies()[id].clone();
        for bad in [
            BodyState {
                pos: Vec3::new(f64::NAN, 0., 0.),
                ..high
            },
            BodyState {
                rot: Quat::new(f64::INFINITY, 0., 0., 0.),
                ..high
            },
            BodyState {
                ang_vel: Vec3::new(0., f64::NAN, 0.),
                ..high
            },
        ] {
            t.update_rigid_proxy(0, &bad);
            assert_eq!(t.system().unwrap().bodies()[id], before);
        }
        t.advance(t.step_size).unwrap();
        // Convex hulls are refused.
        let hulls = TerrainSetup {
            geometry: vec![CosimGeometry {
                hulls: 1,
                ..geometry
            }],
            ..setup
        };
        assert!(small().on_initialize(&hulls).is_err());
        // A checkpoint whose quaternion is far from unit length is refused.
        let mut t = small();
        t.construct().unwrap();
        let mut lines: Vec<String> = t
            .write_checkpoint()
            .unwrap()
            .lines()
            .map(str::to_owned)
            .collect();
        // The first particle: tag, position, then w of the rotation.
        let mut tokens: Vec<&str> = lines[2].split(' ').collect();
        tokens[4] = "2";
        lines[2] = tokens.join(" ");
        let text = lines.join("\n");
        let mut u = small();
        assert!(u.set_checkpoint(&text));
        assert!(u.construct().is_err());
    }

    #[test]
    fn a_bed_read_from_a_checkpoint_steps() {
        // The checkpoint keeps six digits, so a turned grain comes back with
        // a quaternion whose norm differs from 1 by up to about 1e-6.
        let mut t = small();
        t.settle().unwrap();
        // The first particle turned by 90 degrees about X, in six digits.
        let mut lines: Vec<String> = t
            .write_checkpoint()
            .unwrap()
            .lines()
            .map(str::to_owned)
            .collect();
        let mut tokens: Vec<&str> = lines[2].split(' ').collect();
        tokens[4..8].copy_from_slice(&["0.707107", "0.707107", "0", "0"]);
        lines[2] = tokens.join(" ");
        let mut u = small();
        assert!(u.set_checkpoint(&lines.join("\n")));
        u.construct().unwrap();
        let q = u.system().unwrap().bodies()[1].rotation();
        let n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        assert!((n - 1.).abs() <= 1e-15, "norm squared {n}");
        assert!((q.w - 0.5f64.sqrt()).abs() < 1e-6 && (q.x - q.w).abs() < 1e-15);
        u.settle().unwrap();
    }

    #[test]
    fn tracked_shoes_take_the_load_mass_of_their_shape() {
        use crate::mbs_yaml::utils::{ContactMaterial as MaterialData, SphereShape};
        use crate::vehicle_cosim::CosimGeometry;
        // A tracked vehicle sends one load mass for all shoes
        // (ChVehicleCosimTerrainNode.cpp:208); CreateRigidProxy reads
        // m_load_mass[i] (GranularOMP.cpp:801), past the vector from shoe 1
        // on. Each shoe proxy takes the mass of its shape here.
        let sphere = SphereShape {
            pos: Vec3::ZERO,
            radius: 0.03,
            material: 0,
            color: None,
        };
        let geometry = CosimGeometry {
            materials: vec![MaterialData::default()],
            spheres: vec![sphere],
            ..CosimGeometry::default()
        };
        let mut shoes = TerrainSetup {
            wheeled: false,
            locations: vec![Vec3::ZERO; 5],
            geometry: vec![geometry.clone()],
            object_map: vec![0; 5],
            load_mass: vec![7.25],
            ..TerrainSetup::default()
        };
        let mut t = small();
        t.on_initialize(&shoes).unwrap();
        for i in 0..5 {
            let id = t.proxy(i).unwrap();
            assert_eq!(t.system().unwrap().bodies()[id].mass(), 7.25);
            assert_eq!(t.tag(id), Some(0));
        }
        // A second shape without a load mass is refused, the bed unchanged.
        shoes.geometry.push(geometry);
        shoes.object_map[3] = 1;
        let mut t = small();
        t.construct().unwrap();
        let before = t.system().unwrap().bodies().len();
        assert!(t.on_initialize(&shoes).is_err());
        assert_eq!(t.system().unwrap().bodies().len(), before);
        assert!(t.proxy(0).is_none());
    }

    #[test]
    fn separation_and_step_checks() {
        // CalcMinSeparation: the centers are at least a diameter apart.
        let mut t = small();
        t.separation_factor = 0.5;
        assert_eq!(t.delta(), 0.04);
        t.separation_factor = 1.5;
        assert!((t.delta() - 0.06).abs() < 1e-17);
        let mut t = small();
        t.step_size = 0.;
        assert!(t.construct().is_err() && t.system().is_none());
    }

    #[test]
    fn settling_by_energy_and_its_limits() {
        let mut t = small();
        t.settling_energy = Some(f64::MAX);
        let s = t.settle().unwrap();
        // The energy test starts once the sum of the steps passes 0.1 s.
        assert_eq!(s.steps, 200);
        assert!(s.duration > 0.1 && s.packing_density[1] > 0.);
        let mut t = small();
        t.settling_time = 1e3;
        t.construct().unwrap();
        let before = t.system().unwrap().bodies().to_vec();
        assert!(t.settle().is_err());
        assert_eq!(t.system().unwrap().bodies(), before);
        assert!(small().advance(1e-3).is_err());
    }
}
