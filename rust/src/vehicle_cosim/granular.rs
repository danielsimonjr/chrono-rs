//! Parts shared by the granular terrain nodes
//! (`ChVehicleCosimTerrainNodeGranularOMP` and
//! `ChVehicleCosimTerrainNodeGranularDEM`): the sampling of the particle bed,
//! the reads of a specification file that both constructors make, the
//! settling loop and the mesh of a proxy geometry. Units are SI.

use super::nodes::TerrainSetup;
use super::CosimError;
use crate::math::Vec3;
use crate::physics::contact_material::{ContactMaterial, ContactMaterialSmc, ContactMethod};
use crate::sampling::{RandomEngine, Sampler, Volume};
use crate::surface::TriangleMesh;
use crate::vehicle_json::Object;

/// Most particles of one bed, checked on an upper estimate before sampling.
pub const MAX_PARTICLES: usize = 16_000;
/// Most settling steps of one settling run.
pub const MAX_SETTLING_STEPS: usize = 1 << 20;
/// Largest checkpoint text accepted, in bytes.
pub const MAX_CHECKPOINT_BYTES: usize = 1 << 24;
/// Most bytes of the settling files of one bed together.
pub const MAX_SETTLING_OUTPUT_BYTES: usize = 1 << 23;

/// `utils::SamplingType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sampling {
    /// `POISSON_DISK`. The engine starts from the `seed` of the terrain; the
    /// C++ sampler always starts from 0.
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

/// The settings that `settling_stats.info` lists after the statistics.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SettleReport {
    /// Number of particles of the bed.
    pub particles: usize,
    /// `EnableSettlingOutput`: files written, and their frequency (1/s).
    pub output: bool,
    pub output_fps: f64,
    /// Wall-clock time of the settling steps, s.
    pub simulation_time: f64,
}

impl SettleStats {
    /// The text of `settling_stats.info` as `Settle` writes it (stream
    /// numbers with six digits). None for a non-finite value.
    pub fn info(&self, r: &SettleReport) -> Option<String> {
        let real = |x: f64| x.is_finite().then(|| crate::cxx_text::stream(x));
        let lines = [
            ("Number particles:", r.particles.to_string()),
            ("Initial material depth:", real(self.depth[0])?),
            ("Initial packing density:", real(self.packing_density[0])?),
            ("Final material depth:", real(self.depth[1])?),
            ("Final packing density:", real(self.packing_density[1])?),
            ("Final kinetic energy:", real(self.kinetic_energy)?),
            ("Average number of contacts:", real(self.average_contacts)?),
            ("Maximum number contacts:", self.max_contacts.to_string()),
            ("Output?", if r.output { "YES" } else { "NO" }.to_owned()),
            ("Output frequency (FPS):", real(r.output_fps)?),
            ("Settling duration:", real(self.duration)?),
            ("Settling simulation time:", real(r.simulation_time)?),
        ];
        Some(lines.map(|(k, v)| format!("{k:<28}{v}\n")).concat())
    }
}

/// The particle files `settling/settling_N` that `Settle` writes with
/// `EnableSettlingOutput`.
pub(crate) struct SettlingFiles {
    // Steps between two files; none are kept for 0.
    every: usize,
    step: usize,
    bytes: usize,
    pub files: Vec<String>,
}

impl SettlingFiles {
    /// Files at `fps` per second for the step `h`, or none.
    pub fn new(output: bool, fps: f64, h: f64) -> Self {
        // Above any step count when it overflows the `int` of the C++.
        let every = (1. / (fps * h)).ceil().max(1.);
        Self {
            every: if output {
                every.min(MAX_SETTLING_STEPS as f64 + 1.) as usize
            } else {
                0
            },
            step: 0,
            bytes: 0,
            files: Vec::new(),
        }
    }

    /// Count a step and keep the file that `text` gives when one is due.
    /// Refuses more than [MAX_SETTLING_OUTPUT_BYTES] together.
    pub fn record(&mut self, text: impl FnOnce() -> Option<String>) -> Result<(), CosimError> {
        let due = self.every > 0 && self.step.is_multiple_of(self.every);
        self.step += 1;
        if !due {
            return Ok(());
        }
        let text = text().ok_or_else(spec_error)?;
        self.bytes += text.len();
        if self.bytes > MAX_SETTLING_OUTPUT_BYTES {
            return Err(CosimError::Invalid(
                "settling files above MAX_SETTLING_OUTPUT_BYTES",
            ));
        }
        self.files.push(text);
        Ok(())
    }
}

pub(crate) fn spec_error() -> CosimError {
    CosimError::Invalid("invalid granular terrain specification")
}

pub(crate) fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.
}

/// How the bed is generated along Z.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Layout {
    /// One flat sampling at each height `z` from `first`, while `z < depth`,
    /// in steps of the separation, centered at `z + offset`.
    Layers { first: f64, depth: f64, offset: f64 },
    /// One box of half height `half` centered at `center`.
    Block { center: f64, half: f64 },
}

/// The particle centers of a bed: a box of half extents `half` (X, Y)
/// around `center` (X, Y) sampled with separation `delta`, after an upper
/// estimate of their number against `limit`: a grid sampler places
/// at most extent / delta + 2 points along each axis; a close packing (and a
/// Poisson disk, which is sparser) rows at delta, delta sqrt(3)/2 and
/// delta sqrt(2/3) along X, Y and Z. A bed without particles is refused.
/// With `single` the sampler runs in `float` (`ChSampler<float>` of the DEM
/// node), otherwise in `double` and with the numbers that `ChGenerator` draws
/// between the layers (OMP node).
#[allow(clippy::too_many_arguments)]
pub(crate) fn sample_bed(
    sampling: Sampling,
    single: bool,
    seed: u64,
    delta: f64,
    center: [f64; 2],
    half: [f64; 2],
    layout: Layout,
    limit: usize,
) -> Result<Vec<Vec3>, CosimError> {
    let too_many = CosimError::Invalid("more granular particles than MAX_PARTICLES");
    if !positive(delta) {
        return Err(spec_error());
    }
    let (fy, fz) = match sampling {
        Sampling::RegularGrid => (1., 1.),
        _ => (3f64.sqrt() / 2., (2. / 3f64).sqrt()),
    };
    let per = |extent: f64, f: f64| (extent.max(0.) / (f * delta) + 2.).floor();
    let columns = per(2. * half[0], 1.) * per(2. * half[1], fy);
    let layers = match layout {
        Layout::Layers { first, depth, .. } => ((depth - first) / delta + 1.).max(0.).floor(),
        Layout::Block { half, .. } => per(2. * half, fz),
    };
    let estimate = columns * layers;
    if estimate.is_nan() || estimate > limit as f64 {
        return Err(too_many);
    }
    let mut sampler = match sampling {
        Sampling::PoissonDisk => Sampler::poisson_disk(delta, Sampler::POINTS_PER_ITERATION),
        Sampling::HcpPack => Sampler::hcp(delta),
        Sampling::RegularGrid => Sampler::grid(Vec3::new(delta, delta, delta)),
    }
    .ok_or_else(spec_error)?;
    if single {
        sampler = sampler.in_single_precision();
    }
    let mut engine = RandomEngine::new(seed as u32);
    let mut box_sample = |c: Vec3, h: Vec3| -> Result<Vec<Vec3>, CosimError> {
        let points = sampler
            .sample(&mut engine, c, Volume::Box(h))
            .ok_or_else(spec_error)?;
        if !single {
            for _ in &points {
                engine.canonical();
            }
        }
        Ok(points)
    };
    let mut points = Vec::new();
    match layout {
        Layout::Layers {
            first,
            depth,
            offset,
        } => {
            let h = Vec3::new(half[0], half[1], 0.);
            let mut z = first;
            while z < depth {
                points.extend(box_sample(Vec3::new(center[0], center[1], z + offset), h)?);
                if points.len() > limit {
                    return Err(too_many);
                }
                z += delta;
            }
        }
        Layout::Block {
            center: zc,
            half: hz,
        } => {
            let h = Vec3::new(half[0], half[1], hz);
            points = box_sample(Vec3::new(center[0], center[1], zc), h)?;
        }
    }
    if points.len() > limit {
        return Err(too_many);
    }
    // A bed without particles has no height (the C++ takes -FLT_MAX or
    // -DBL_MAX) and would size the domain of any patch for nothing.
    if points.is_empty() {
        return Err(CosimError::Invalid("a granular bed without particles"));
    }
    Ok(points)
}

/// The settling loop of `Settle`: step until the sum of the steps reaches
/// `time` or, with `energy` set, until the kinetic energy (rounded to a
/// `float`) is at most that after 0.1 s; at least one step. `step` advances
/// the system by `h` and returns its number of contacts; `kinetic` returns
/// its kinetic energy. Returns the steps, the duration, the final energy,
/// the largest and the summed contact counts. Rejects more than
/// [MAX_SETTLING_STEPS] steps before stepping when the duration is fixed, and
/// a step, duration or energy that is not finite (or a step that is not
/// positive) before stepping.
pub(crate) fn settle_loop<S>(
    sys: &mut S,
    h: f64,
    time: f64,
    energy: Option<f64>,
    mut step: impl FnMut(&mut S, f64) -> Result<usize, CosimError>,
    kinetic: impl Fn(&S) -> f64,
) -> Result<(usize, f64, f64, usize, usize), CosimError> {
    let limit = CosimError::Invalid("more than MAX_SETTLING_STEPS settling steps");
    let finite = h.is_finite() && h > 0. && time.is_finite() && time >= 0.;
    if !finite || energy.is_some_and(|e| !e.is_finite() || e < 0.) {
        return Err(spec_error());
    }
    if energy.is_none() && time / h > MAX_SETTLING_STEPS as f64 {
        return Err(limit);
    }
    let (mut steps, mut t) = (0usize, 0.);
    let (mut max_contacts, mut cum_contacts) = (0usize, 0usize);
    let ke = loop {
        let n = step(sys, h)?;
        cum_contacts += n;
        max_contacts = max_contacts.max(n);
        steps += 1;
        t += h;
        match energy {
            None if t >= time => break f64::from(kinetic(sys) as f32),
            Some(e) if t > 0.1 => {
                let ke = f64::from(kinetic(sys) as f32);
                if ke <= e {
                    break ke;
                }
            }
            _ => {}
        }
        if steps >= MAX_SETTLING_STEPS {
            return Err(limit);
        }
    };
    Ok((steps, t, ke, max_contacts, cum_contacts))
}

/// The entries that both granular specification readers take: radius,
/// density, the SMC material (adhesion: the cohesion pressure times the
/// particle cross-section, in single precision) and the particle generation
/// (sampling, initial height, separation factor, layers). An unknown
/// sampling name gives `None`, which keeps the previous choice, as in the C++.
pub(crate) struct CommonSpec {
    pub radius: f64,
    pub density: f64,
    pub material: ContactMaterialSmc,
    pub sampling: Option<Sampling>,
    pub init_depth: f64,
    pub separation_factor: f64,
    pub in_layers: bool,
}

pub(crate) fn common_spec(d: &Object) -> Result<CommonSpec, CosimError> {
    let g = d.object("Granular material").ok_or_else(spec_error)?;
    let radius = g.number("Radius").ok_or_else(spec_error)?;
    let density = g.number("Density").ok_or_else(spec_error)?;
    let m = d.object("Material properties").ok_or_else(spec_error)?;
    let n = |k: &str| m.number(k).ok_or_else(spec_error);
    let cohesion = n("Cohesion pressure")?;
    let coh_force = std::f64::consts::PI * radius * radius * cohesion;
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
    let p = d.object("Particle generation").ok_or_else(spec_error)?;
    let sampling = match p.string("Sampling method").ok_or_else(spec_error)? {
        "POISSON_DISK" => Some(Sampling::PoissonDisk),
        "HCP_PACK" => Some(Sampling::HcpPack),
        "REGULAR_GRID" => Some(Sampling::RegularGrid),
        _ => None,
    };
    Ok(CommonSpec {
        radius,
        density,
        material: mat,
        sampling,
        init_depth: p.number("Initial height").ok_or_else(spec_error)?,
        separation_factor: p.number("Separation factor").ok_or_else(spec_error)?,
        in_layers: p.boolean("Initialize in layers").ok_or_else(spec_error)?,
    })
}

/// The material of entry `k` of the geometry of object `i` for a contact
/// method.
pub(crate) fn object_contact_material(
    setup: &TerrainSetup,
    i: usize,
    k: i32,
    method: ContactMethod,
) -> Result<ContactMaterial, CosimError> {
    let bad = || CosimError::Invalid("unsupported proxy geometry");
    let shape = *setup.object_map.get(i).ok_or_else(bad)?;
    let g = setup.geometry.get(shape).ok_or_else(bad)?;
    let m = usize::try_from(k)
        .ok()
        .and_then(|k| g.materials.get(k))
        .ok_or_else(bad)?;
    m.create_material(method).ok_or_else(bad)
}

/// [object_contact_material] for SMC.
pub(crate) fn object_material(
    setup: &TerrainSetup,
    i: usize,
    k: i32,
) -> Result<ContactMaterialSmc, CosimError> {
    match object_contact_material(setup, i, k, ContactMethod::Smc)? {
        ContactMaterial::Smc(m) => Ok(m),
        ContactMaterial::Nsc(_) => Err(CosimError::Invalid("unsupported proxy geometry")),
    }
}

/// The triangles (body frame) of a proxy mesh; rejects a vertex index out
/// of range.
pub(crate) fn mesh_triangles(
    mesh: &super::geometry::CosimMesh,
) -> Result<Vec<[Vec3; 3]>, CosimError> {
    let vertex = |k: i32| {
        usize::try_from(k)
            .ok()
            .and_then(|k| mesh.vertices.get(k))
            .copied()
    };
    mesh.face_vertices
        .iter()
        .map(|f| Some([vertex(f[0])?, vertex(f[1])?, vertex(f[2])?]))
        .collect::<Option<Vec<_>>>()
        .ok_or(CosimError::Invalid("unsupported proxy geometry"))
}

/// A [TriangleMesh] of a proxy mesh: its vertices and faces as given.
pub(crate) fn proxy_surface(mesh: &super::geometry::CosimMesh) -> Result<TriangleMesh, CosimError> {
    let bad = || CosimError::Invalid("unsupported proxy geometry");
    let faces = mesh
        .face_vertices
        .iter()
        .map(|f| {
            let idx = |k: i32| usize::try_from(k).ok().filter(|&k| k < mesh.vertices.len());
            Some([idx(f[0])?, idx(f[1])?, idx(f[2])?])
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(bad)?;
    TriangleMesh::new(mesh.vertices.clone(), faces).map_err(|_| bad())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mbs_yaml::utils::ContactMaterial as MaterialData;
    use crate::vehicle_cosim::geometry::CosimGeometry;

    #[test]
    fn the_estimate_bounds_a_thin_column() {
        // One grid column of 5,000 layers: the estimate counts 2 x 2 columns
        // (20,004 particles) and refuses the bed before sampling it.
        let layout = Layout::Layers {
            first: 0.,
            depth: 50.,
            offset: 0.,
        };
        let r = sample_bed(
            Sampling::RegularGrid,
            false,
            0,
            0.01,
            [0., 0.],
            [0., 0.],
            layout,
            MAX_PARTICLES,
        );
        assert!(r.is_err());
    }

    #[test]
    fn a_bed_without_particles_is_refused() {
        // Layers that start above the generation height give no particle,
        // and the estimate is 0 for any patch size: a 1e6 m patch would
        // otherwise build an empty bed whose height is near -f64::MAX.
        let layout = Layout::Layers {
            first: 0.02,
            depth: 0.01,
            offset: 0.,
        };
        let half = [5e5, 5e5];
        let r = sample_bed(
            Sampling::HcpPack,
            false,
            0,
            0.04,
            [0., 0.],
            half,
            layout,
            MAX_PARTICLES,
        );
        assert!(r.is_err());
        let mut omp = super::super::GranularOmpTerrain::new(1e6, 1e6).unwrap();
        omp.in_layers = true;
        omp.init_depth = 0.01;
        assert!(omp.set_granular_material(0.02, 2000.));
        assert!(omp.construct().is_err() && omp.system().is_none());
        let mut dem = super::super::GranularDemTerrain::new(1e6, 1e6).unwrap();
        dem.in_layers = true;
        dem.init_depth = 0.01;
        dem.radius = 0.02;
        assert!(dem.construct().is_err() && dem.dem().is_none());
    }

    #[test]
    fn object_material_takes_the_entry_of_the_shape() {
        let soft = MaterialData {
            young: 1e6,
            ..MaterialData::default()
        };
        let stiff = MaterialData {
            young: 3e7,
            ..MaterialData::default()
        };
        let setup = TerrainSetup {
            geometry: vec![CosimGeometry {
                materials: vec![soft, stiff],
                ..CosimGeometry::default()
            }],
            object_map: vec![0],
            ..TerrainSetup::default()
        };
        assert_eq!(object_material(&setup, 0, 1).unwrap().young_modulus, 3e7);
        assert_eq!(object_material(&setup, 0, 0).unwrap().young_modulus, 1e6);
        assert!(object_material(&setup, 0, 2).is_err());
        assert!(object_material(&setup, 0, -1).is_err());
        assert!(object_material(&setup, 1, 0).is_err());
    }
}
