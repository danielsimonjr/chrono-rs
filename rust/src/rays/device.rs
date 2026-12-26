//! Host half of the ray tracer on a GPU, without any graphics API.
//!
//! `rust/gpu/shaders/rays.wgsl` is the device half. This module packs a
//! [Scene] and the rays of one image, and reads the image back. The native
//! driver in `rust/gpu/src/rays.rs` and the browser driver in
//! `rust/web/ray-tracer.mjs` only allocate buffers and record commands.
//!
//! A driver writes a [Setup] once. For each image it writes the parts of a
//! [Job], dispatches the entry point over the rays, and passes the image to
//! the function of the sensor. All positions are relative to the sensor at the
//! start of the exposure, so a scene can lie far from the origin of the world.
use super::{
    light::Lamp,
    sensors::Sight,
    tree::{Kind, Tree},
    Background, ColorCamera, ColorPixel, Geometry, Integrator, Light, Lighting, Material, Mesh,
    Reflectance, Scene, Shot, Texture,
};
use crate::{
    camera::{DepthCamera, SurfacePixel},
    geometry::Aabb,
    lidar::{self, Beam, Lidar},
    math::Vec3,
    radar::{self, Radar},
};
use std::{fmt, sync::Arc};

/// Invocations in a workgroup of every entry point.
pub const GROUP: usize = 64;

// Offsets of the parameters that a driver or a sensor changes, in words.
/// The first ray of a submission.
pub const FIRST: usize = 1;
/// Words of the state buffer before the state of the first ray. The first one
/// counts the rays that are complete, the second one the passes.
pub const HEADER: usize = 4;
const SAMPLES: usize = 3;

// Rows of the camera table before the lights, and rows of a light.
const HEAD: usize = 11;
const LIGHT: usize = 7;

// Levels of a hierarchy that fit the stacks of the shader.
const DEPTH: usize = 24;

// Rays in one submission. The operating system resets a GPU that works on a
// submission for some seconds.
const CHUNK: usize = 1 << 18;

// Words of a pixel in the state of the color camera: 14 rows, then a stack of 16 rays.
const WALK: usize = 4 * 14 + 16 * 16;
// Passes of the color camera in one submission.
const PASSES: usize = 16;

// Values of a ray in the image of `surfaces`.
const SIGHT: usize = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The named values have no usable f32 approximation.
    Range(&'static str),
    /// The named count is too large, or the length is wrong.
    Size(&'static str),
    /// The shot or the sensor is invalid.
    Input,
    /// The image holds a value that is not finite.
    NonFinite,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Range(what) => write!(f, "Invalid float32 {what}"),
            Self::Size(what) => write!(f, "Invalid {what}"),
            Self::Input => f.write_str("Invalid sensor exposure"),
            Self::NonFinite => f.write_str("Nonfinite ray result"),
        }
    }
}

impl std::error::Error for Error {}

/// A buffer of 32-bit words: f32 values, indices and flags.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Words(Vec<u32>);

impl Words {
    fn float(&mut self, value: f64, what: &'static str) -> Result<(), Error> {
        let single = value as f32;
        if !single.is_finite() || (single == 0.) != (value == 0.) && value.abs() > 1e-30 {
            return Err(Error::Range(what));
        }
        self.0.push(single.to_bits());
        Ok(())
    }

    fn floats<const N: usize>(&mut self, v: [f64; N], what: &'static str) -> Result<(), Error> {
        v.into_iter().try_for_each(|v| self.float(v, what))
    }

    // A small count as an f32 value.
    fn index_float(&mut self, i: usize) -> Result<(), Error> {
        if i > 1 << 24 {
            return Err(Error::Size("material count"));
        }
        self.float(i as f64, "material count")
    }

    // Three components, then a fourth word.
    fn vector(&mut self, v: Vec3, last: u32, what: &'static str) -> Result<(), Error> {
        self.floats([v.x, v.y, v.z], what)?;
        self.0.push(last);
        Ok(())
    }

    fn index(&mut self, i: usize, what: &'static str) -> Result<(), Error> {
        self.0
            .push(u32::try_from(i).map_err(|_| Error::Size(what))?);
        Ok(())
    }

    fn texels(&mut self, image: &Texture) {
        let texels = image.texels().iter();
        self.0.extend(texels.map(|&t| u32::from_le_bytes(t)));
    }

    pub fn len(&self) -> usize {
        self.0.len()
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    pub fn words(&self) -> &[u32] {
        &self.0
    }

    /// Little-endian bytes, the layout of a GPU buffer.
    pub fn bytes(&self) -> Vec<u8> {
        self.0.iter().flat_map(|w| w.to_le_bytes()).collect()
    }
}

/// The parts of a scene that do not move. Buffers without content have one
/// element of zeros, because a binding cannot be empty.
#[derive(Clone, Debug, Default)]
pub struct Setup {
    /// Nodes of the meshes, after room for the nodes of the scene.
    pub nodes: Words,
    pub triangles: Words,
    pub corners: Words,
    pub materials: Words,
    /// The images of the materials.
    pub texels: Words,
    /// Size of the object buffer in words.
    pub objects: usize,
    // Root node of each distinct mesh.
    roots: Vec<(Arc<Mesh>, usize)>,
}

// Distinct images, first their headers and then their texels.
#[derive(Default)]
struct Atlas(Vec<Arc<Texture>>);

impl Atlas {
    // The index of an image plus one, or zero.
    fn index(&mut self, image: &Option<Arc<Texture>>) -> u32 {
        let Some(image) = image else { return 0 };
        let found = self.0.iter().position(|t| Arc::ptr_eq(t, image));
        let index = found.unwrap_or_else(|| {
            self.0.push(image.clone());
            self.0.len() - 1
        });
        index as u32 + 1
    }

    fn words(&self) -> Result<Words, Error> {
        let mut words = Words::default();
        let mut start = 4 * self.0.len();
        for image in &self.0 {
            for value in [start, image.width(), image.height(), 0] {
                words.index(value, "image size")?;
            }
            start += image.texels().len();
        }
        for image in &self.0 {
            words.texels(image);
        }
        Ok(words)
    }
}

/// One image: the parts of the buffers that change, and the dispatch.
#[derive(Clone, Debug, Default)]
pub struct Job {
    /// Entry point of the shader. With a [Job::state], the driver runs `trace` and
    /// this entry point in turn until all rays of the chunk are complete.
    pub entry: &'static str,
    /// Bindings of the entry point: [Job::parameters], [Setup::nodes], objects,
    /// triangles, corners, materials, table, image and [Setup::texels] are 0 to 8.
    /// The state of the rays is 9. `trace` has only 0, 1, 2, 3, 6 and 9 in its
    /// automatic layout, and an entry point with a state has no nodes.
    pub parameters: Words,
    /// Nodes of the scene, for the start of the node buffer.
    pub nodes: Words,
    pub objects: Words,
    pub table: Words,
    /// Number of rays, and the f32 values that each one writes.
    pub rays: usize,
    pub stride: usize,
    /// Rays in one submission, a multiple of [GROUP]. Set the parameter
    /// [FIRST] before each one.
    pub chunk: usize,
    /// Words that each ray of a chunk keeps between two passes, after [HEADER].
    /// Clear the buffer before each chunk. Zero for an entry point without passes.
    pub state: usize,
    /// Passes in one submission. Read the number of complete rays after it.
    pub passes: usize,
}

const NODE: usize = 8;
const OBJECT: usize = 48;
const TRIANGLE: usize = 12;
const CORNERS: usize = 16;
const MATERIAL: usize = 32;

// Bounds of a node, rounded outwards.
fn node(words: &mut Words, bounds: Aabb, origin: Vec3, link: u32, count: u32) -> Result<(), Error> {
    let (low, high) = if bounds.is_inverted() {
        (Vec3::ZERO, Vec3::ZERO)
    } else {
        (bounds.min - origin, bounds.max - origin)
    };
    let corner = |v: Vec3, step: fn(f32) -> f32, last| -> Result<[u32; 4], Error> {
        let v = [v.x, v.y, v.z].map(|x| step(x as f32));
        if !v.iter().all(|x| x.is_finite()) {
            return Err(Error::Range("scene bounds"));
        }
        Ok([v[0].to_bits(), v[1].to_bits(), v[2].to_bits(), last])
    };
    words.0.extend(corner(low, f32::next_down, link)?);
    words.0.extend(corner(high, f32::next_up, count)?);
    Ok(())
}

// `first` is the index of the root, and `items` the index of the first item.
fn nodes(tree: &Tree, origin: Vec3, first: usize, items: usize) -> Result<Words, Error> {
    let mut words = Words::default();
    let index = |i: usize| u32::try_from(i).map_err(|_| Error::Size("node count"));
    // Median splits: a tree of depth d has more than 2^(d-1) nodes.
    if tree.nodes.len() >= 1 << (DEPTH - 1) {
        return Err(Error::Size("node count"));
    }
    for n in &tree.nodes {
        match &n.kind {
            // An empty scene has a leaf without a link.
            Kind::Items(range) if range.is_empty() => node(&mut words, n.bounds, origin, 0, 0)?,
            Kind::Items(range) => {
                let count = index(range.len())?;
                node(
                    &mut words,
                    n.bounds,
                    origin,
                    index(items + range.start)?,
                    count,
                )?;
            }
            Kind::Children(_, b) => node(&mut words, n.bounds, origin, index(first + b)?, 0)?,
        }
    }
    Ok(words)
}

impl Setup {
    pub fn new(scene: &Scene) -> Result<Self, Error> {
        let mut setup = Self {
            objects: OBJECT * scene.objects().len().max(1),
            ..Self::default()
        };
        setup.nodes.0.resize(NODE * scene.tree.nodes.len(), 0);
        for o in scene.objects() {
            if let Geometry::Mesh { mesh, .. } = &o.geometry {
                if setup.root(mesh).is_none() {
                    setup.mesh(mesh)?;
                }
            }
        }
        let mut atlas = Atlas::default();
        for m in scene.materials() {
            setup.material(m, &mut atlas)?;
        }
        setup.texels = atlas.words()?;
        for (words, size) in [
            (&mut setup.triangles, TRIANGLE),
            (&mut setup.corners, CORNERS),
            (&mut setup.materials, MATERIAL),
            (&mut setup.texels, 4),
        ] {
            if words.is_empty() {
                words.0.resize(size, 0);
            }
        }
        Ok(setup)
    }

    fn material(&mut self, m: &Material, atlas: &mut Atlas) -> Result<(), Error> {
        let words = &mut self.materials;
        let what = "material";
        words.floats(
            [m.lidar_intensity, m.roughness, m.metallic, m.opacity],
            what,
        )?;
        let (kind, hapke) = match m.reflectance {
            Reflectance::Principled => (0, [0.; 7]),
            Reflectance::Diffuse => (1, [0.; 7]),
            Reflectance::Specular => (2, [0.; 7]),
            Reflectance::VdbVol => (8, [0.; 7]),
            Reflectance::Hapke(h) => (
                3,
                [
                    h.albedo,
                    h.shape,
                    h.weight,
                    h.opposition,
                    h.opposition_width,
                    h.filling,
                    h.slope,
                ],
            ),
        };
        words.vector(m.diffuse, kind | u32::from(m.specular_workflow) << 2, what)?;
        words.floats(
            [m.specular.x, m.specular.y, m.specular.z, m.emissive_power],
            what,
        )?;
        words.vector(m.emissive, 0, what)?;
        words.floats(m.texture_scale, what)?;
        let t = &m.textures;
        for image in [
            &t.diffuse,
            &t.specular,
            &t.normal,
            &t.metallic,
            &t.roughness,
            &t.opacity,
            &t.weight,
        ] {
            words.0.push(atlas.index(image));
        }
        words.floats(hapke, what)
    }

    fn root(&self, mesh: &Arc<Mesh>) -> Option<usize> {
        let found = self.roots.iter().find(|(m, _)| Arc::ptr_eq(m, mesh));
        found.map(|(_, root)| *root)
    }

    // Faces go into the buffers in the order of the leaves.
    fn mesh(&mut self, mesh: &Arc<Mesh>) -> Result<(), Error> {
        let root = self.nodes.len() / NODE;
        let first = self.triangles.len() / TRIANGLE;
        let tree = nodes(&mesh.tree, Vec3::ZERO, root, first)?;
        self.nodes.0.extend(tree.0);
        for &face in &mesh.tree.order {
            for corner in mesh.corners(face) {
                self.triangles.vector(corner, 0, "mesh vertex")?;
            }
            let (normals, uvs) = (mesh.normals(face), mesh.uvs(face));
            let uv = uvs.unwrap_or_default();
            for (n, [u, _]) in normals.unwrap_or_default().into_iter().zip(uv) {
                self.corners.floats([n.x, n.y, n.z, u], "mesh channel")?;
            }
            self.corners.floats(uv.map(|t| t[1]), "mesh channel")?;
            let offset = mesh.material(face) as u32;
            if offset >= 1 << 30 {
                return Err(Error::Size("material count"));
            }
            let flags = u32::from(normals.is_some()) << 31 | u32::from(uvs.is_some()) << 30;
            self.corners.0.push(offset | flags);
        }
        self.roots.push((mesh.clone(), root));
        Ok(())
    }
}

// The image of a sensor with `width` columns and `height` rows.
struct Grid {
    width: usize,
    height: usize,
    samples: usize,
    near: f64,
    far: f64,
    seed: u32,
}

impl Job {
    fn new(
        setup: &Setup,
        scene: &Scene,
        shot: &Shot,
        entry: &'static str,
        grid: Grid,
        stride: usize,
    ) -> Result<Self, Error> {
        if !shot.valid() || shot.pose(0.5).is_none() {
            return Err(Error::Input);
        }
        let origin = shot.start.position;
        let mut job = Self {
            entry,
            nodes: nodes(&scene.tree, origin, 0, 0)?,
            rays: grid.width * grid.height * grid.samples,
            stride,
            chunk: CHUNK,
            passes: 1,
            ..Self::default()
        };
        for &id in &scene.tree.order {
            job.object(setup, scene, id, origin)?;
        }
        if job.objects.is_empty() {
            job.objects.0.resize(OBJECT, 0);
        }
        if setup.objects != job.objects.len() {
            return Err(Error::Size("object count"));
        }
        let p = &mut job.parameters;
        for value in [job.rays, 0, grid.width, grid.samples, grid.height] {
            p.index(value, "ray count")?;
        }
        p.0.push(grid.seed);
        p.index(shot.ignore.map_or(0, |i| i + 1), "body index")?;
        p.0.push(0);
        // Rounding must not let a surface at the limit pass, and an infinite
        // far limit becomes a large one.
        let [first, last] = shot.time.map(|t| scene.moment(t));
        p.floats([grid.near, grid.far.min(1e30)], "clipping distance")?;
        p.floats([first, last - first], "exposure")?;
        let travel = shot.end.position - origin;
        p.vector(travel, 0, "sensor position")?;
        for q in [shot.start.rotation, shot.end.rotation] {
            let q = q.normalized();
            p.floats([q.w, q.x, q.y, q.z], "sensor rotation")?;
        }
        Ok(job)
    }

    fn object(
        &mut self,
        setup: &Setup,
        scene: &Scene,
        id: usize,
        origin: Vec3,
    ) -> Result<(), Error> {
        let o = &scene.objects()[id];
        let words = &mut self.objects;
        for pose in [o.start, o.end] {
            let q = pose.rotation;
            let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| q.rotate(v));
            let p = pose.position - origin;
            words.floats([x.x, y.x, z.x, p.x], "object pose")?;
            words.floats([x.y, y.y, z.y, p.y], "object pose")?;
            words.floats([x.z, y.z, z.z, p.z], "object pose")?;
        }
        let mut root = 0;
        let (kind, size) = match &o.geometry {
            Geometry::Sphere { radius } => (0, Vec3::new(*radius, 0., 0.)),
            Geometry::Box { half } => (1, *half),
            Geometry::Cylinder {
                radius,
                half_height,
            } => (2, Vec3::new(*radius, *half_height, 0.)),
            Geometry::Capsule {
                radius,
                half_height,
            } => (3, Vec3::new(*radius, *half_height, 0.)),
            Geometry::Mesh { mesh, scale } => {
                root = setup.root(mesh).ok_or(Error::Size("mesh list"))?;
                (4, *scale)
            }
        };
        words.vector(size, 0, "object size")?;
        words.vector(o.velocity, 0, "object velocity")?;
        words.vector(o.spin, 0, "object spin")?;
        let (a, b) = scene.centers(id);
        words.floats(
            [a.x - origin.x, a.y - origin.y, a.z - origin.z],
            "center of mass",
        )?;
        words.index_float(o.blended)?;
        words.vector(b - origin, 0, "center of mass")?;
        words.0.push(kind);
        words.index(root, "node count")?;
        words.index(o.material, "material count")?;
        // The image holds this value and the object index as an f32.
        let body = o.body.map_or(0, |i| i + 1);
        if body.max(scene.objects().len()) > 1 << 24 {
            return Err(Error::Size("body index"));
        }
        words.index(body, "body index")
    }

    // Cosines and sines for `beam` in the shader. The accuracy of the
    // functions of WGSL is only 2⁻¹¹.
    fn directions(
        &mut self,
        azimuths: impl Iterator<Item = f64>,
        elevations: impl Iterator<Item = f64>,
        offsets: &[(f64, f64)],
    ) -> Result<(), Error> {
        let pair = |a: f64| [a.cos(), a.sin()];
        for angle in azimuths.chain(elevations) {
            let [c, s] = pair(angle);
            self.table.floats([c, s, 0., 0.], "ray angle")?;
        }
        for &(theta, phi) in offsets {
            let ([a, b], [c, d]) = (pair(theta), pair(phi));
            self.table.floats([a, b, c, d], "ray angle")?;
        }
        Ok(())
    }
}

// The rows of an image, checked.
fn rows<const N: usize>(image: &[f32], rays: usize) -> Result<&[[f32; N]], Error> {
    let (rows, rest) = image.as_chunks::<N>();
    if rows.len() != rays || !rest.is_empty() {
        return Err(Error::Size("image length"));
    }
    if !image.iter().all(|v| v.is_finite()) {
        return Err(Error::NonFinite);
    }
    Ok(rows)
}

fn body(value: f32) -> Option<usize> {
    (value > 0.).then(|| value as usize - 1)
}

/// The rays of [Lidar::scan_scene].
pub fn lidar(
    setup: &Setup,
    scene: &Scene,
    shot: &Shot,
    lidar: &Lidar,
    beam: Beam,
) -> Result<Job, Error> {
    let size = lidar.width * lidar.height;
    let offsets = beam.offsets(size).ok_or(Error::Size("beam"))?;
    let grid = Grid {
        width: lidar.width,
        height: lidar.height,
        samples: offsets.len(),
        near: lidar.near,
        far: super::sensors::TRACE_FACTOR * lidar.far,
        seed: 0,
    };
    let mut job = Job::new(setup, scene, shot, "lidar", grid, 3)?;
    job.directions(
        (0..lidar.width).map(|i| lidar.angles(i, 0).0),
        (0..lidar.height).map(|i| lidar.angles(0, i).1),
        &offsets,
    )?;
    Ok(job)
}

/// Reduce the samples of [lidar()] in f64, like the CPU path.
pub fn lidar_returns(
    lidar: &Lidar,
    beam: Beam,
    image: &[f32],
) -> Result<Vec<lidar::Return>, Error> {
    let size = lidar.width * lidar.height;
    let offsets = beam.offsets(size).ok_or(Error::Size("beam"))?;
    let samples: Vec<_> = (rows::<3>(image, size * offsets.len())?.iter())
        .map(|&[range, intensity, id]| lidar::Return {
            range: range.into(),
            intensity: intensity.into(),
            body: body(id),
            point: Vec3::ZERO,
        })
        .collect();
    lidar.reduce(&samples, beam).ok_or(Error::Size("beam"))
}

// Rays from the table: a direction in the sensor frame and the fraction of the
// exposure. The host makes them in f64, so the shader needs no lens and no
// random numbers.
fn surfaces(
    setup: &Setup,
    scene: &Scene,
    shot: &Shot,
    [near, far]: [f64; 2],
    size: [usize; 2],
    ray: impl Fn(usize) -> Option<(f64, Vec3)>,
) -> Result<Job, Error> {
    let grid = Grid {
        width: size[0],
        height: size[1],
        samples: 1,
        near,
        far,
        seed: 0,
    };
    let mut job = Job::new(setup, scene, shot, "surfaces", grid, SIGHT)?;
    for i in 0..job.rays {
        let (u, d) = ray(i).ok_or(Error::Input)?;
        job.table.floats([d.x, d.y, d.z, u], "ray direction")?;
    }
    Ok(job)
}

// The leaf order numbers the objects of the shader. An unhit ray has zero.
fn sight(scene: &Scene, row: &[f32; SIGHT]) -> Option<Sight> {
    let [range, object, material, x, y, z] = row.map(f64::from);
    Some(Sight {
        range,
        object: scene.tree.order[(object as usize).checked_sub(1)?],
        material: material as usize,
        normal: Vec3::new(x, y, z),
    })
}

/// The rays of [Radar::scan_scene].
pub fn radar(setup: &Setup, scene: &Scene, shot: &Shot, radar: &Radar) -> Result<Job, Error> {
    let limits = [radar.near, super::sensors::TRACE_FACTOR * radar.far];
    surfaces(
        setup,
        scene,
        shot,
        limits,
        [radar.width, radar.height],
        |i| {
            let u = (i % radar.width) as f64 / radar.width as f64;
            Some((u, radar.ray(i % radar.width, i / radar.width).2))
        },
    )
}

/// The returns of [Radar::scan_scene] from the image of [radar()]. The arguments
/// are the ones of the job.
pub fn radar_returns(
    radar: &Radar,
    scene: &Scene,
    shot: &Shot,
    velocity: Vec3,
    image: &[f32],
) -> Result<Vec<radar::Return>, Error> {
    let rows = rows(image, radar.width * radar.height)?;
    let shade = |(i, row)| radar.shade(scene, shot, velocity, i, sight(scene, row));
    let returns: Option<_> = rows.iter().enumerate().map(shade).collect();
    returns.ok_or(Error::Input)
}

/// The rays of [DepthCamera::surfaces_scene].
pub fn camera(
    setup: &Setup,
    scene: &Scene,
    shot: &Shot,
    camera: &DepthCamera,
    seed: u32,
) -> Result<Job, Error> {
    let limits = [camera.near, camera.max_depth];
    surfaces(
        setup,
        scene,
        shot,
        limits,
        [camera.width, camera.height],
        |i| camera.pixel(shot, seed, i),
    )
}

/// The pixels of [DepthCamera::surfaces_scene] from the image of [camera()].
pub fn camera_pixels(
    camera: &DepthCamera,
    scene: &Scene,
    image: &[f32],
) -> Result<Vec<SurfacePixel>, Error> {
    let rows = rows(image, camera.width * camera.height)?;
    let shade = |row| camera.shade(scene, sight(scene, row));
    Ok(rows.iter().map(shade).collect())
}

// Values of a pixel in the image of `camera`.
const PIXEL: usize = 10;

/// The rays of [ColorCamera::render]. The shader has room for paths of nine rays.
pub fn color(
    setup: &Setup,
    scene: &Scene,
    shot: &Shot,
    camera: &ColorCamera,
    lighting: &Lighting,
    seed: u32,
) -> Result<Job, Error> {
    let samples = camera.samples().ok_or(Error::Input)?;
    if camera.denoiser.is_some_and(|d| !d.valid()) {
        return Err(Error::Input);
    }
    let lamps = lighting.lamps().ok_or(Error::Input)?;
    if lighting.max_depth > 9 {
        return Err(Error::Size("ray depth"));
    }
    let grid = Grid {
        width: camera.width,
        height: camera.height,
        samples: 1,
        near: lighting.epsilon,
        far: 1e16,
        seed,
    };
    // The other integrators run on the CPU only.
    let entry = match camera.integrator {
        Integrator::Legacy => "legacy",
        Integrator::Path => "path",
        _ => return Err(Error::Input),
    };
    let mut job = Job::new(setup, scene, shot, entry, grid, PIXEL)?;
    // One ray of the job is a pixel. The shader takes the samples of a pixel.
    job.parameters.0[SAMPLES] = u32::try_from(samples).map_err(|_| Error::Size("ray count"))?;
    job.chunk = CHUNK / 16;
    job.state = WALK;
    job.passes = PASSES;
    job.table = lighting_table(camera, lighting, &lamps, shot.start.position)?;
    Ok(job)
}

fn lighting_table(
    camera: &ColorCamera,
    lighting: &Lighting,
    lamps: &[Lamp],
    origin: Vec3,
) -> Result<Words, Error> {
    let mut table = Words::default();
    // Images and cumulated luminances follow the lights.
    let mut end = 4 * (HEAD + LIGHT * lamps.len());
    let mut maps = Words::default();
    let mut place = |image: &Texture| -> Result<[usize; 4], Error> {
        let start = end + maps.len();
        maps.texels(image);
        Ok([start, image.width(), image.height(), 1])
    };
    let (kind, first, second, map) = match &lighting.background {
        Background::Solid(color) => (0, *color, Vec3::ZERO, [0; 4]),
        Background::Gradient { zenith, horizon } => (1, *zenith, *horizon, [0; 4]),
        Background::Map(map) => (2, Vec3::ZERO, Vec3::ZERO, place(map)?),
    };
    let rgb = |v: Vec3, last: f64| [v.x, v.y, v.z, last];
    table.vector(first, kind, "background")?;
    table.floats(rgb(second, lighting.fog_scattering), "fog")?;
    table.floats(rgb(lighting.ambient, lighting.epsilon), "ambient light")?;
    table.floats(rgb(lighting.fog_color, lighting.cutoff), "fog")?;
    for value in map {
        table.index(value, "image size")?;
    }
    let (kind, tangent, fov, inverse) = camera.projection.parameters();
    table.0.push(kind);
    table.floats([tangent, fov, 0.], "lens")?;
    table.floats(inverse, "lens")?;
    table.0.extend([0; 3]);
    let flags = [0, camera.indirect.into(), camera.fogged_rays().into()];
    table.0.extend(flags);
    table.index(lamps.len(), "light count")?;
    table.0.push(lighting.max_depth);
    let lens = (camera.aperture).map_or([0.; 2], |a| [a.radius, a.focal_distance]);
    table.floats(lens, "aperture")?;
    table.0.push(0);

    for lamp in lamps {
        let none = (Vec3::ZERO, Vec3::ZERO, true, 0.);
        let zero = [Vec3::ZERO; 2];
        let (kind, (position, color, constant, extent), edges) = match &lamp.light {
            Light::Point {
                position,
                color,
                range,
                constant,
            } => (0, (*position - origin, *color, *constant, *range), zero),
            Light::Spot {
                position,
                color,
                constant,
                width,
                ..
            } => (1, (*position - origin, *color, *constant, *width), zero),
            Light::Directional { color, .. } => (2, (Vec3::ZERO, *color, true, 0.), zero),
            Light::Rectangle {
                position,
                color,
                constant,
                length,
                width,
                ..
            } => (
                3,
                (*position - origin, *color, *constant, 0.),
                [*length, *width],
            ),
            Light::Disk {
                position,
                color,
                constant,
                radius,
                ..
            } => (4, (*position - origin, *color, *constant, *radius), zero),
            Light::Environment { scale, .. } => (5, (none.0, none.1, none.2, *scale), zero),
        };
        let (mut map, mut rows) = ([0; 4], 0);
        if let (Light::Environment { map: image, .. }, Some(tables)) = (&lamp.light, &lamp.tables) {
            map = [end + maps.len(), image.width(), image.height(), 1];
            maps.texels(image);
            rows = end + maps.len();
            let values = tables.rows.iter().chain(&tables.columns);
            maps.0.extend(values.map(|&v| u32::from(v)));
        }
        table.0.extend([kind, constant.into()]);
        table.floats([lamp.scale, lamp.rate], "light")?;
        table.floats(rgb(position, lamp.area), "light position")?;
        table.floats(rgb(color, extent), "light color")?;
        let rows = u32::try_from(rows).map_err(|_| Error::Size("image size"))?;
        table.vector(lamp.normal, rows, "light direction")?;
        table.vector(edges[0], 0, "light size")?;
        table.vector(edges[1], 0, "light size")?;
        for value in map {
            table.index(value, "image size")?;
        }
    }
    end = 4 * (HEAD + LIGHT * lamps.len());
    debug_assert_eq!(table.len(), end);
    table.0.extend(maps.0);
    let size = table.len().next_multiple_of(4);
    table.0.resize(size, 0);
    Ok(table)
}

/// The pixels of [ColorCamera::render] from the image of [color()].
pub fn color_pixels(camera: &ColorCamera, image: &[f32]) -> Result<Vec<ColorPixel>, Error> {
    let rows = rows::<PIXEL>(image, camera.width * camera.height)?;
    let pixel = |row: &[f32; PIXEL]| {
        let v = row.map(f64::from);
        let vector = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
        ColorPixel {
            color: vector(0),
            distance: v[3],
            albedo: vector(4),
            normal: vector(7),
        }
    };
    camera
        .finish(rows.iter().map(pixel).collect())
        .ok_or(Error::NonFinite)
}
