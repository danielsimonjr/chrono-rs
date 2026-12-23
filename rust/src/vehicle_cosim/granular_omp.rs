//! `ChVehicleCosimTerrainNodeGranularOMP` with the SMC contact method: a
//! container open at the top (`length` x `width`, walls `wall_thickness`
//! thick, the floor's top face at z = 0) filled with spheres of one radius and
//! density, generated on a grid, a hexagonal close packing or a Poisson-disk
//! sampling, in one volume or layer by layer. The bed settles under gravity
//! ([GranularOmpTerrain::settle]); one rigid proxy body per tire or track
//! shoe (BODY interface) carries the contact geometry of the object, follows
//! the state received at each exchange and returns the contact force and
//! torque of the last step. The system is the `ChSystemMulticoreSMC` step of
//! [super::multicore_smc] with the multicore collision system.
//!
//! The C++ node keeps the rigid proxy at the origin until the first exchange,
//! gives it unit inertia and the mass `m_load_mass[i]`, and ignores the proxy
//! contact radius (the multicore collision system has no sweep radius for
//! triangles). The torque it returns is in the frame of the proxy body
//! (`GetBodyContactTorque` of Chrono::Multicore), as here.
//!
//! The mesh interface (one proxy body per mesh face) and the NSC method are
//! not ported. Units are SI.

use super::chrono_terrain::{typed_spec, ChronoTerrainType};
use super::multicore_smc::{McBody, MulticoreSmc, MAX_BODIES};
use super::nodes::{substeps, Terrain, TerrainSetup};
use super::{BodyState, CosimError, TerrainForce, GRAVITY};
use crate::collision::system::{CollisionSystem, ModelShape, Narrowphase, ShapeInstance};
use crate::math::{Quat, Vec3};
use crate::multicore_contact::smc::{Displacement, ForceModel, Settings as SmcSettings};
use crate::physics::contact_material::{ContactMaterial, ContactMaterialSmc, ContactMethod};
use crate::sampling::{self, Volume};

/// Tag of every rigid obstacle body (`tag_obstacles`).
pub const TAG_OBSTACLES: i32 = 100;
/// Tag of the first particle; the others follow (`tag_particles`).
pub const TAG_PARTICLES: i32 = 200;
/// Most particles of one bed, checked on an upper estimate before sampling.
pub const MAX_PARTICLES: usize = 16_000;
/// Most settling steps of one [GranularOmpTerrain::settle].
pub const MAX_SETTLING_STEPS: usize = 1 << 20;
/// Largest checkpoint text accepted, in bytes.
pub const MAX_CHECKPOINT_BYTES: usize = 1 << 24;

/// `utils::SamplingType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sampling {
    /// `POISSON_DISK`. The C++ sampler draws from an unseeded engine; this one
    /// draws from [GranularOmpTerrain::seed].
    PoissonDisk,
    /// `HCP_PACK`.
    HcpPack,
    /// `REGULAR_GRID`.
    RegularGrid,
}

/// Settling statistics (`settling_stats.info`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SettleStats {
    /// Steps taken and the settling duration (the sum of the steps), s.
    pub steps: usize,
    pub duration: f64,
    /// Kinetic energy at the end (a `float` in C++, rounded likewise), J.
    pub kinetic_energy: f64,
    /// Material depth (m) and packing density before and after settling.
    pub depth: [f64; 2],
    pub packing_density: [f64; 2],
    /// Largest and average number of contacts of a step.
    pub max_contacts: usize,
    pub average_contacts: f64,
}

/// `ChVehicleCosimTerrainNodeGranularOMP` (SMC).
#[derive(Clone, Debug)]
pub struct GranularOmpTerrain {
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
    /// Surface of the container and of every particle.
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
    /// Reproduce the compiled C++: "PlainCoulomb" in a specification file
    /// selects nothing (the reader tests "Hertz" twice); the initial height
    /// sent before the bed exists is 0; zero broadphase bins are rejected.
    pub compiled_quirks: bool,
    checkpoint: Option<String>,
    system: Option<MulticoreSmc>,
    num_particles: usize,
    init_height: f64,
    proxies: Vec<usize>,
}

fn spec_error() -> CosimError {
    CosimError::Invalid("granular OMP terrain specification")
}

fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.
}

impl GranularOmpTerrain {
    /// `ChVehicleCosimTerrainNodeGranularOMP(length, width, SMC)` with its
    /// defaults: radius 0.01 m, density 2000 kg/m^3, Poisson-disk sampling of
    /// a 0.2 m volume, walls 0.2 m, settling for 0.4 s, envelope 0.
    pub fn new(length: f64, width: f64) -> Option<Self> {
        (positive(length) && positive(width)).then(|| Self {
            length,
            width,
            wall_thickness: 0.2,
            radius: 0.01,
            density: 2000.,
            envelope: 0.,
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
            compiled_quirks: false,
            checkpoint: None,
            system: None,
            num_particles: 0,
            init_height: 0.,
            proxies: Vec::new(),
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
        let (d, [length, width]) = typed_spec(text, ChronoTerrainType::GranularOmp)?;
        let mut t = Self::new(length, width).ok_or_else(spec_error)?;
        t.compiled_quirks = compiled_quirks;
        let g = d.object("Granular material").ok_or_else(spec_error)?;
        let radius = g.number("Radius").ok_or_else(spec_error)?;
        let density = g.number("Density").ok_or_else(spec_error)?;
        if !t.set_granular_material(radius, density) {
            return Err(spec_error());
        }
        let m = d.object("Material properties").ok_or_else(spec_error)?;
        let n = |k: &str| m.number(k).ok_or_else(spec_error);
        let cohesion = n("Cohesion pressure")?;
        let coh_force = std::f64::consts::PI * t.radius * t.radius * cohesion;
        let mut mat = ContactMaterialSmc::default();
        if !mat
            .friction
            .set_friction(n("Coefficient of friction")? as f32)
        {
            return Err(spec_error());
        }
        mat.friction.restitution = n("Coefficient of restitution")? as f32;
        mat.young_modulus = n("Young modulus")? as f32;
        mat.poisson_ratio = n("Poisson ratio")? as f32;
        mat.constant_adhesion = coh_force as f32;
        mat.kn = n("Kn")? as f32;
        mat.gn = n("Gn")? as f32;
        mat.kt = n("Kt")? as f32;
        mat.gt = n("Gt")? as f32;
        t.material = mat;
        let p = d.object("Particle generation").ok_or_else(spec_error)?;
        match p.string("Sampling method").ok_or_else(spec_error)? {
            "POISSON_DISK" => t.sampling = Sampling::PoissonDisk,
            "HCP_PACK" => t.sampling = Sampling::HcpPack,
            "REGULAR_GRID" => t.sampling = Sampling::RegularGrid,
            _ => {}
        }
        t.init_depth = p.number("Initial height").ok_or_else(spec_error)?;
        t.separation_factor = p.number("Separation factor").ok_or_else(spec_error)?;
        t.in_layers = p.boolean("Initialize in layers").ok_or_else(spec_error)?;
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
            && self
                .settling_energy
                .is_none_or(|e| e.is_finite() && e >= 0.);
        if ok {
            Ok(())
        } else {
            Err(spec_error())
        }
    }

    /// `ChSystemMulticore` bodies of the terrain once constructed.
    pub fn system(&self) -> Option<&MulticoreSmc> {
        self.system.as_ref()
    }

    /// Number of particles of the bed (0 before construction).
    pub fn num_particles(&self) -> usize {
        self.num_particles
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
    /// number against [MAX_PARTICLES].
    fn sample(&self) -> Result<Vec<Vec3>, CosimError> {
        self.validate()?;
        let too_many = CosimError::Invalid("more granular particles than MAX_PARTICLES");
        let r = self.separation_factor * self.radius;
        let delta = self.delta();
        let (hx, hy) = (self.length / 2., self.width / 2.);
        // Upper bounds of the points per axis: a grid sampler places at most
        // extent / delta + 2 along each axis; a close packing (and a Poisson
        // disk, which is sparser) rows at delta, delta sqrt(3)/2 and
        // delta sqrt(2/3) along X, Y and Z.
        let (fy, fz) = match self.sampling {
            Sampling::RegularGrid => (1., 1.),
            _ => (3f64.sqrt() / 2., (2. / 3f64).sqrt()),
        };
        let per = |extent: f64, f: f64| (extent.max(0.) / (f * delta) + 2.).floor();
        let columns = per(2. * (hx - r), 1.) * per(2. * (hy - r), fy);
        let layers = if self.in_layers {
            ((self.init_depth - r) / delta).max(0.).floor() + 1.
        } else {
            per(self.init_depth - 2. * r, fz)
        };
        let estimate = columns * layers;
        if estimate.is_nan() || estimate > MAX_PARTICLES as f64 {
            return Err(too_many);
        }
        let box_sample = |center: Vec3, half: Vec3| -> Result<Vec<Vec3>, CosimError> {
            let volume = Volume::Box(half);
            match self.sampling {
                Sampling::PoissonDisk => sampling::poisson(center, volume, delta, self.seed),
                Sampling::HcpPack => sampling::hcp(center, volume, delta),
                Sampling::RegularGrid => {
                    sampling::grid(center, volume, Vec3::new(delta, delta, delta))
                }
            }
            .ok_or_else(spec_error)
        };
        let mut points = Vec::new();
        if self.in_layers {
            let half = Vec3::new(hx - r, hy - r, 0.);
            let mut z = r;
            while z < self.init_depth {
                points.extend(box_sample(Vec3::new(hx, 0., z), half)?);
                if points.len() > MAX_PARTICLES {
                    return Err(too_many);
                }
                z += delta;
            }
        } else {
            let half = Vec3::new(hx - r, hy - r, self.init_depth / 2. - r);
            points = box_sample(Vec3::new(hx, 0., self.init_depth / 2.), half)?;
        }
        if points.len() > MAX_PARTICLES {
            return Err(too_many);
        }
        Ok(points)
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
        collision.set_envelope(0.).ok_or_else(spec_error)?;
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
        let settings = SmcSettings {
            model: self.model,
            displacement: self.tangential,
            use_material_properties: self.use_material_properties,
            step: self.step_size,
            ..SmcSettings::default()
        };
        let mut sys = MulticoreSmc::new(Vec3::new(0., 0., GRAVITY), collision, settings);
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
        let walls: Vec<_> = walls.into_iter().map(|s| (s, self.material)).collect();
        let mut container = McBody::new(-1, 1., Vec3::new(1., 1., 1.), Vec3::ZERO);
        container.fixed = true;
        sys.add_body(container, 1, 0x7fff, &walls)
            .ok_or_else(spec_error)?;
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
            self.material,
        )];
        if points.len() + 1 > MAX_BODIES {
            return Err(CosimError::Invalid(
                "more granular particles than MAX_PARTICLES",
            ));
        }
        for (k, p) in points.iter().enumerate() {
            let tag = TAG_PARTICLES + k as i32;
            let body = McBody::new(tag, mass, Vec3::new(j, j, j), *p);
            sys.add_body(body, 1, 0x7fff, &sphere)
                .ok_or_else(spec_error)?;
        }
        if let Some(text) = &self.checkpoint {
            read_checkpoint(text, &mut sys, points.len())?;
        }
        self.num_particles = points.len();
        self.init_height = current_height(&sys) + self.radius;
        self.system = Some(sys);
        Ok(())
    }

    /// `CalcCurrentHeight`: the largest Z of a particle center (tag > 0), m.
    pub fn current_height(&self) -> Option<f64> {
        self.system.as_ref().map(current_height)
    }

    /// `CalcTotalKineticEnergy` of the bodies with a positive tag, J.
    pub fn kinetic_energy(&self) -> Option<f64> {
        self.system.as_ref().map(kinetic_energy)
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
    /// Rejects more than [MAX_SETTLING_STEPS] steps, the system unchanged.
    pub fn settle(&mut self) -> Result<SettleStats, CosimError> {
        self.construct()?;
        let h = self.step_size;
        let limit = CosimError::Invalid("more than MAX_SETTLING_STEPS settling steps");
        if self.settling_energy.is_none() && self.settling_time / h > MAX_SETTLING_STEPS as f64 {
            return Err(limit);
        }
        let Some(before) = self.system.clone() else {
            return Err(CosimError::Phase("granular terrain not constructed"));
        };
        let (eta0, depth0) = self.packing_density().ok_or_else(spec_error)?;
        let mut steps = 0usize;
        let mut time = 0.;
        let mut ke = 0.;
        let (mut max_contacts, mut cum_contacts) = (0usize, 0usize);
        let result = loop {
            let Some(sys) = self.system.as_mut() else {
                break Err(CosimError::Phase("granular terrain not constructed"));
            };
            if sys.step(h).is_none() {
                break Err(CosimError::Invalid("granular terrain step failed"));
            }
            let n = sys.num_contacts();
            cum_contacts += n;
            max_contacts = max_contacts.max(n);
            steps += 1;
            time += h;
            let energy = f64::from(kinetic_energy(sys) as f32);
            match self.settling_energy {
                None if time >= self.settling_time => {
                    ke = energy;
                    break Ok(());
                }
                Some(e) if time > 0.1 => {
                    ke = energy;
                    if ke <= e {
                        break Ok(());
                    }
                }
                _ => {}
            }
            if steps >= MAX_SETTLING_STEPS {
                break Err(limit.clone());
            }
        };
        if let Err(e) = result {
            self.system = Some(before);
            return Err(e);
        }
        self.init_height = self.current_height().ok_or_else(spec_error)? + self.radius;
        let (eta1, depth1) = self.packing_density().ok_or_else(spec_error)?;
        Ok(SettleStats {
            steps,
            duration: time,
            kinetic_energy: ke,
            depth: [depth0, depth1],
            packing_density: [eta0, eta1],
            max_contacts,
            average_contacts: cum_contacts as f64 / steps as f64,
        })
    }

    /// `WriteCheckpoint`: time, number of particles, then tag, position,
    /// rotation, velocity and quaternion derivative of each particle, one per
    /// line, separated by spaces (`ChWriterCSV(" ")`, 6 significant digits).
    pub fn write_checkpoint(&self) -> Option<String> {
        let sys = self.system.as_ref()?;
        let mut out = format!(
            "{}\n{}\n",
            crate::cxx_text::stream(sys.time()),
            self.num_particles
        );
        for b in sys.bodies.iter().filter(|b| b.tag >= TAG_PARTICLES) {
            let (p, q, v, d) = (b.position, b.rotation, b.velocity, b.rot_dt);
            let values = [
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, d.w, d.x, d.y, d.z,
            ];
            out.push_str(&b.tag.to_string());
            for x in values {
                out.push(' ');
                out.push_str(&crate::cxx_text::stream(x));
            }
            out.push('\n');
        }
        Some(out)
    }
}

fn current_height(sys: &MulticoreSmc) -> f64 {
    sys.bodies
        .iter()
        .filter(|b| b.tag > 0)
        .map(|b| b.position.z)
        .fold(-f64::MAX, f64::max)
}

fn kinetic_energy(sys: &MulticoreSmc) -> f64 {
    let mut ke = 0.;
    for b in sys.bodies.iter().filter(|b| b.tag > 0) {
        let w = b.angular_velocity_parent();
        let j = b.inertia;
        let v = b.velocity;
        let jw = Vec3::new(j.x * w.x, j.y * w.y, j.z * w.z);
        ke += b.mass * (v.x * v.x + v.y * v.y + v.z * v.z) + (w.x * jw.x + w.y * jw.y + w.z * jw.z);
    }
    0.5 * ke
}

/// The particle states of a checkpoint text; rejects a count other than
/// `particles`, a missing or non-finite value and a tag that differs.
fn read_checkpoint(text: &str, sys: &mut MulticoreSmc, particles: usize) -> Result<(), CosimError> {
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
    let start = sys.bodies.len() - particles;
    let mut states = Vec::with_capacity(particles);
    for b in &sys.bodies[start..] {
        let line = lines.next().ok_or_else(bad)?;
        let mut it = line.split_whitespace();
        let tag: i32 = it.next().and_then(|v| v.parse().ok()).ok_or_else(bad)?;
        let mut v = [0f64; 14];
        for x in v.iter_mut() {
            *x = it.next().and_then(|t| t.parse().ok()).ok_or_else(bad)?;
        }
        if tag != b.tag || v.iter().any(|x| !x.is_finite()) {
            return Err(bad());
        }
        let q = Quat::new(v[3], v[4], v[5], v[6]);
        let n = (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
        if !(n > 0.5 && n < 1.5) {
            return Err(bad());
        }
        states.push(v);
    }
    for (b, v) in sys.bodies[start..].iter_mut().zip(states) {
        b.position = Vec3::new(v[0], v[1], v[2]);
        b.rotation = Quat::new(v[3], v[4], v[5], v[6]);
        b.velocity = Vec3::new(v[7], v[8], v[9]);
        b.rot_dt = Quat::new(v[10], v[11], v[12], v[13]);
    }
    Ok(())
}

/// The collision shapes of one tire or shoe geometry, in the body frame:
/// boxes, spheres, cylinders and triangle meshes (`CreateCollisionShapes`),
/// each with the SMC material of its index.
fn proxy_shapes(
    setup: &TerrainSetup,
    i: usize,
) -> Result<Vec<(ShapeInstance, ContactMaterialSmc)>, CosimError> {
    let bad = || CosimError::Invalid("unsupported proxy geometry");
    let shape = *setup.object_map.get(i).ok_or_else(bad)?;
    let g = setup.geometry.get(shape).ok_or_else(bad)?;
    if g.hulls != 0 {
        return Err(bad());
    }
    let material = |k: i32| -> Result<ContactMaterialSmc, CosimError> {
        let m = usize::try_from(k)
            .ok()
            .and_then(|k| g.materials.get(k))
            .ok_or_else(bad)?;
        match m.create_material(ContactMethod::Smc) {
            Some(ContactMaterial::Smc(m)) => Ok(m),
            _ => Err(bad()),
        }
    };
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
        let vertex = |k: i32| {
            usize::try_from(k)
                .ok()
                .and_then(|k| m.vertices.get(k))
                .copied()
        };
        let faces = m
            .face_vertices
            .iter()
            .map(|f| Some([vertex(f[0])?, vertex(f[1])?, vertex(f[2])?]))
            .collect::<Option<Vec<_>>>()
            .ok_or_else(bad)?;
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
    /// one rigid proxy per object. The mesh interface is rejected.
    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
        if setup.interface == Some(super::InterfaceType::Mesh) {
            return Err(CosimError::Invalid(
                "the mesh interface of the granular OMP terrain is not ported",
            ));
        }
        self.construct()?;
        let Some(before) = self.system.clone() else {
            return Err(CosimError::Phase("granular terrain not constructed"));
        };
        let mut sys = before;
        let mut proxies = Vec::with_capacity(setup.locations.len());
        for i in 0..setup.locations.len() {
            let shapes = proxy_shapes(setup, i)?;
            // The load of the object's shape (the C++ reads m_load_mass[i],
            // past the single shoe mass for shoe 1 on).
            let shape = setup.object_map.get(i).copied().unwrap_or(0);
            let mass = *setup
                .load_mass
                .get(shape)
                .ok_or(CosimError::Invalid("no load mass"))?;
            let mut body = McBody::new(0, mass, Vec3::new(1., 1., 1.), Vec3::ZERO);
            body.fixed = self.fixed_proxies;
            // Family 1, not colliding with family 1.
            let group: i16 = 1 << 1;
            let mask: i16 = 0x7fff & !group;
            let id = sys
                .add_body(body, group, mask, &shapes)
                .ok_or(CosimError::Invalid("unsupported proxy geometry"))?;
            proxies.push(id);
        }
        sys.set_time(0.);
        self.system = Some(sys);
        self.proxies = proxies;
        Ok(())
    }

    /// `UpdateRigidProxy`: position, velocity, rotation, then the angular
    /// velocity in the absolute frame.
    fn update_rigid_proxy(&mut self, i: usize, state: &BodyState) {
        if let (Some(sys), Some(&id)) = (&mut self.system, self.proxies.get(i)) {
            let b = &mut sys.bodies[id];
            b.position = state.pos;
            b.velocity = state.lin_vel;
            b.rotation = state.rot;
            b.set_angular_velocity_parent(state.ang_vel);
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

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        let Some(sys) = &mut self.system else {
            return Err(CosimError::Phase("granular terrain not initialized"));
        };
        for h in substeps(step_size, self.step_size)? {
            sys.step(h)
                .ok_or(CosimError::Invalid("granular terrain step failed"))?;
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
        (t.length, t.width) = (4.0, 3.2);
        t.construct().unwrap();
        assert_eq!(t.num_particles(), MAX_PARTICLES);
        // 100 x 81 columns (estimate 100 x 82) is refused.
        let mut t = small();
        t.in_layers = true;
        (t.length, t.width) = (4.0, 3.25);
        assert!(t.construct().is_err());
        assert!(t.system().is_none() && t.num_particles() == 0);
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
        for (x, y) in a.bodies.iter().zip(&b.bodies).skip(1) {
            // Six significant digits.
            assert!((x.position - y.position).norm() <= 1e-5 * x.position.norm().max(1e-3));
            assert_eq!(x.tag, y.tag);
        }
        let n = t.num_particles();
        let wrong = text.replacen(&format!("\n{n}\n"), &format!("\n{}\n", n + 1), 1);
        let mut v = small();
        assert!(v.set_checkpoint(&wrong));
        assert!(v.construct().is_err() && v.system().is_none());
        let mut v = small();
        assert!(v.set_checkpoint(&text.replacen("\n200 ", "\n201 ", 1)));
        assert!(v.construct().is_err());
        let mut v = small();
        assert!(!v.set_checkpoint(&" ".repeat(MAX_CHECKPOINT_BYTES + 1)));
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
        let before = t.system().unwrap().bodies.clone();
        assert!(t.settle().is_err());
        assert_eq!(t.system().unwrap().bodies, before);
        assert!(small().advance(1e-3).is_err());
    }
}
