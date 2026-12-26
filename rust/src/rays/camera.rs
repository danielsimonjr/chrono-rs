//! The colour camera in f64, following `camera_raygen.cu` and the shaders that
//! it calls. `rays.wgsl` is the same renderer in f32.
use super::{
    light::{hemisphere, Lamp},
    Hapke, Light, Material, Random, Ray, Reflectance, Scene, Shot, Surface, Texture,
};
use crate::{
    camera::{Denoiser, Lens, Projection},
    lidar::MAX_RAYS,
    math::Vec3,
};
use std::{
    cell::RefCell,
    f64::consts::{PI, TAU},
    sync::Arc,
};

/// What a ray sees that leaves the scene.
#[derive(Clone, Debug, PartialEq)]
pub enum Background {
    Solid(Vec3),
    /// A blend from the horizon to the zenith. The lower half is `horizon`.
    Gradient {
        zenith: Vec3,
        horizon: Vec3,
    },
    /// An sRGB image of the sky, see [Light::Environment] for its layout.
    Map(Arc<Texture>),
}

/// The light in a scene, `ChOptixScene` and `ContextParameters`.
#[derive(Clone, Debug, PartialEq)]
pub struct Lighting {
    pub lights: Vec<Light>,
    pub ambient: Vec3,
    pub background: Background,
    pub fog_color: Vec3,
    /// Loss of light in the fog per metre. A camera can ignore the fog.
    pub fog_scattering: f64,
    /// Distance that a secondary ray skips at its origin.
    pub epsilon: f64,
    /// A ray with a smaller contribution to the pixel ends.
    pub cutoff: f64,
    /// Rays in one path, with 2 for the camera ray.
    pub max_depth: u32,
}

impl Default for Lighting {
    /// No light source and the constants of Chrono.
    fn default() -> Self {
        Self {
            lights: Vec::new(),
            ambient: Vec3::splat(0.2),
            background: Background::Solid(Vec3::ZERO),
            fog_color: Vec3::splat(1.),
            fog_scattering: 0.,
            epsilon: 1e-3,
            cutoff: 0.01,
            max_depth: 9,
        }
    }
}

impl Lighting {
    /// `SetFogScatteringFromDistance`: the [Self::fog_scattering] that leaves
    /// 1/256 of the light after `distance` metres. The distance is limited to
    /// 1e-3 to 1e16; `None` for NaN.
    pub fn fog_scattering_from_distance(distance: f64) -> Option<f64> {
        (!distance.is_nan()).then(|| 8. * std::f64::consts::LN_2 / distance.clamp(1e-3, 1e16))
    }

    /// The lights with their derived values, or `None` for invalid lighting.
    pub(super) fn lamps(&self) -> Option<Vec<Lamp>> {
        let positive = |v: Vec3| v.is_finite() && Vec3::ZERO.all_le(v);
        let background = match &self.background {
            Background::Solid(color) => positive(*color),
            Background::Gradient { zenith, horizon } => positive(*zenith) && positive(*horizon),
            Background::Map(_) => true,
        };
        let valid = background
            && positive(self.ambient)
            && positive(self.fog_color)
            && (0.0..f64::INFINITY).contains(&self.fog_scattering)
            && (0.0..1e16).contains(&self.epsilon)
            && !self.cutoff.is_nan();
        if !valid {
            return None;
        }
        self.lights.iter().map(Lamp::new).collect()
    }
}

/// The method that adds the light on a surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Integrator {
    /// Direct light, transparency, mirror reflections, and one bounce in a
    /// random direction with [ColorCamera::indirect].
    #[default]
    Legacy,
    /// One path through the scene.
    Path,
    /// `Integrator::VOLUMETRIC`. The compiled `CameraShader` dispatches only
    /// PATH and LEGACY (camera_shader.cuh:90-109); the four others leave the
    /// payload of a surface untouched, so a surface that is not Hapke is
    /// black while misses see the background. [ColorCamera::compiled_quirks]
    /// gives that result for these four; otherwise they trace paths as
    /// [Integrator::Path] does.
    Volumetric,
    /// `Integrator::TRANSIENT`, see [Integrator::Volumetric].
    Transient,
    /// `Integrator::TIMEGATED`, see [Integrator::Volumetric].
    TimeGated,
    /// `Integrator::MITRANSIENT`, see [Integrator::Volumetric].
    MiTransient,
}

impl Integrator {
    /// The integrators that the compiled shaders dispatch.
    pub fn compiled(self) -> bool {
        matches!(self, Self::Legacy | Self::Path)
    }

    /// The integrators with a time axis, [TimeBins].
    pub fn timed(self) -> bool {
        matches!(self, Self::Transient | Self::TimeGated | Self::MiTransient)
    }
}

/// The speed of light in vacuum in m/s, for the time of flight of a path.
pub const LIGHT_SPEED: f64 = 299_792_458.;

/// The most bins of a [TimeBins] axis.
pub const MAX_BINS: usize = 4096;

/// The most values of [ColorCamera::render_transient]: 24 MiB, as much again
/// for a copy in Wasm memory.
pub const MAX_FILM: usize = 1 << 20;

/// The time axis of the timed integrators: `count` bins of `width` from
/// `start`. The unit is the second of flight for [Integrator::Transient] and
/// [Integrator::TimeGated], and the metre of optical path for
/// [Integrator::MiTransient], as `start_opl` and `bin_width_opl` of the
/// mitransient renderer. A path adds its light to the bin of its length from
/// the camera to the light, over [LIGHT_SPEED] for seconds. One more bin takes
/// what falls outside the axis and what has no length: the background,
/// directional and environment lights, the ambient light and the fog.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimeBins {
    pub start: f64,
    pub width: f64,
    pub count: usize,
}

impl Default for TimeBins {
    /// 100 bins of 1 ns from 0, 30 m of light.
    fn default() -> Self {
        Self {
            start: 0.,
            width: 1e-9,
            count: 100,
        }
    }
}

impl TimeBins {
    /// A finite axis of a positive width and 1 to [MAX_BINS] bins.
    pub fn valid(&self) -> bool {
        let end = self.start + self.width * self.count as f64;
        self.width > 0.
            && self.start.is_finite()
            && end.is_finite()
            && (1..=MAX_BINS).contains(&self.count)
    }
}

// Lengths from this on belong to a distant source.
const FAR: f64 = 1e15;

/// The points of a camera ray in the medium of [Integrator::Volumetric].
pub const MEDIUM_STEPS: usize = 16;

// The bins of one pixel.
struct Film {
    bins: Vec<Vec3>,
    axis: TimeBins,
    // Seconds or metres per metre.
    scale: f64,
}

impl Film {
    fn add(&mut self, value: Vec3, length: f64) {
        let TimeBins {
            start,
            width,
            count,
        } = self.axis;
        let k = ((length * self.scale - start) / width).floor();
        let index = if length < FAR && (0. ..count as f64).contains(&k) {
            k as usize
        } else {
            count
        };
        self.bins[index] += value;
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ColorCamera {
    pub(crate) width: usize,
    pub(crate) height: usize,
    pub(crate) projection: Projection,
    /// Samples along each edge of a pixel.
    pub factor: usize,
    /// Exponent of the inverse transfer function. The default 2.2 is the
    /// one of ChCameraSensor; ChPhysCameraSensor uses 1.
    pub gamma: f64,
    pub integrator: Integrator,
    /// The time axis of the timed integrators.
    pub bins: TimeBins,
    /// Follow diffuse reflections instead of adding ambient light.
    pub indirect: bool,
    pub fog: bool,
    /// The camera of a ChPhysCameraSensor, `phys_cam_raygen.cu`.
    pub physical: bool,
    /// Render as the compiled shaders. The default payload of
    /// `phys_cam_raygen.cu` sets `use_fog` to true (phys_cam_raygen.cu:32), so
    /// the fog of a [Self::physical] camera applies whatever `fog` says; and
    /// the integrators that the shaders do not dispatch render surfaces black
    /// (see [Integrator::Volumetric]). The documented default follows `fog`.
    pub compiled_quirks: bool,
    /// Filter the linear colors of each image before `gamma`, with the
    /// albedo and normal of its pixels. Not the OptiX AI denoiser that
    /// `use_denoiser` of ChCameraSensor selects: see [Denoiser].
    pub denoiser: Option<Denoiser>,
    /// The thin lens, or None for a pinhole.
    pub aperture: Option<Aperture>,
}

/// The thin lens of a color camera, `SetDepthOfField` of ChMetalRTScene: each sample starts at a random point of the
/// aperture and aims at the point of its pinhole ray at the focal distance. Surfaces at that distance are sharp.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aperture {
    /// Radius of the disk in metres, not negative; zero gives the pinhole.
    pub radius: f64,
    /// Distance along each ray in metres, positive.
    pub focal_distance: f64,
}

impl Aperture {
    /// Whether [ColorCamera::render] takes the lens: both values in the range of f32, for the shaders.
    pub fn valid(&self) -> bool {
        let limit = f64::from(f32::MAX).sqrt();
        (0.0..=limit).contains(&self.radius)
            && (f64::from(f32::MIN_POSITIVE)..=limit).contains(&self.focal_distance)
    }

    /// The offset of the start and the unit direction of a sample, for the unit direction of the pinhole ray, both in
    /// the sensor frame (+X forward, +Y left, +Z up), and two random numbers of 0 to 1 (ChMetalRTShaderMSL.h:619-624).
    /// None when the start is the point that the ray aims at.
    pub fn sample(&self, direction: Vec3, [a, b]: [f64; 2]) -> Option<(Vec3, Vec3)> {
        let r = self.radius * a.sqrt();
        let (sin, cos) = (TAU * b).sin_cos();
        let offset = Vec3::new(0., -r * cos, r * sin);
        let aim = direction * self.focal_distance - offset;
        let length = aim.norm();
        (length > 0. && length.is_finite()).then(|| (offset, aim / length))
    }
}

/// One pixel. The colors are linear until `gamma` is applied.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ColorPixel {
    pub color: Vec3,
    /// Range of the ray through the center, zero for the background.
    pub distance: f64,
    /// Inputs for a denoiser: the material color, and the normal with x to
    /// the right, y up and z against the view direction.
    pub albedo: Vec3,
    pub normal: Vec3,
}

impl ColorCamera {
    /// `width` is the full field of view of `fov` radians. Rows start at the
    /// bottom of the image.
    pub fn new(width: usize, height: usize, fov: f64, lens: Lens) -> Option<Self> {
        if !(1..=MAX_RAYS).contains(&width.checked_mul(height)?) {
            return None;
        }
        let camera = Self {
            width,
            height,
            projection: Projection::new(fov, lens)?,
            factor: 1,
            gamma: 2.2,
            integrator: Integrator::default(),
            bins: TimeBins::default(),
            indirect: false,
            fog: false,
            physical: false,
            compiled_quirks: false,
            denoiser: None,
            aperture: None,
        };
        // The corner of the image must be in the domain of the lens.
        camera
            .projection
            .direction(1., height as f64 / width as f64)?;
        Some(camera)
    }

    /// Width and height of the image in pixels.
    pub fn size(&self) -> (usize, usize) {
        (self.width, self.height)
    }

    /// The horizontal field of view in radians and the lens, `GetHFOV` and
    /// `GetLensModelType` of ChCameraSensor.
    pub fn optics(&self) -> (f64, Lens) {
        self.projection.optics()
    }

    /// `GetCameraIntrinsicMatrix`, see [Lens::intrinsic_matrix].
    pub fn intrinsic_matrix(&self, compiled_quirks: bool) -> Option<[[f32; 3]; 3]> {
        let (fov, lens) = self.optics();
        let side = |v: usize| u32::try_from(v).ok();
        lens.intrinsic_matrix(
            side(self.width)?,
            side(self.height)?,
            fov as f32,
            compiled_quirks,
        )
    }

    /// The unit ray in the sensor frame (+X forward, +Y left, +Z up) through
    /// a point of the image in pixels from the lower left corner, or `None`
    /// outside the domain of the lens.
    pub fn ray(&self, x: f64, y: f64) -> Option<Vec3> {
        self.direction(x, y)
    }

    /// Whether the primary rays see the fog.
    pub(super) fn fogged_rays(&self) -> bool {
        self.fog || (self.physical && self.compiled_quirks)
    }

    /// Direction in the sensor frame through a point of the image in pixels.
    pub(super) fn direction(&self, x: f64, y: f64) -> Option<Vec3> {
        let (w, h) = (self.width as f64, self.height as f64);
        self.projection
            .direction((2. * x - w) / w, (2. * y - h) / w)
    }

    /// Rays for each pixel, or `None` for an invalid camera.
    pub(crate) fn samples(&self) -> Option<usize> {
        let samples = self.factor.checked_mul(self.factor)?;
        let limit = MAX_RAYS / (self.width * self.height);
        let lens = self.aperture.is_none_or(|a| a.valid());
        ((1..=limit).contains(&samples) && self.gamma > 0. && lens).then_some(samples)
    }

    pub(super) fn encode(&self, mut pixel: ColorPixel) -> ColorPixel {
        let encode = |v: f64| v.powf(1. / self.gamma);
        let c = pixel.color;
        pixel.color = Vec3::new(encode(c.x), encode(c.y), encode(c.z));
        pixel
    }

    /// Render a scene. Each sample of a pixel has its own time in the
    /// exposure and, except for the last one, its own place in the pixel. The
    /// random numbers depend on `seed`, the pixel and the material only.
    /// With [Integrator::TimeGated] a pixel holds the light of the paths
    /// whose time lies on the axis of [Self::bins]; with the two transient
    /// integrators it holds all light, the sum of [Self::render_transient].
    pub fn render(
        &self,
        scene: &Scene,
        shot: &Shot,
        lighting: &Lighting,
        seed: u32,
    ) -> Option<Vec<ColorPixel>> {
        Some(self.trace_pixels(scene, shot, lighting, seed, false)?.0)
    }

    /// The linear light of each pixel in each bin of [Self::bins], pixel by
    /// pixel from the lower left, `count + 1` values for a pixel with the bin
    /// outside the axis last. The sum over the bins of a pixel is its color
    /// before `gamma`. `None` unless the integrator is a timed one, with
    /// `compiled_quirks` (the shaders have no film) or for more than
    /// [MAX_FILM] values.
    pub fn render_transient(
        &self,
        scene: &Scene,
        shot: &Shot,
        lighting: &Lighting,
        seed: u32,
    ) -> Option<Vec<Vec3>> {
        let values = (self.width * self.height).checked_mul(self.bins.count + 1)?;
        if !self.integrator.timed() || self.compiled_quirks || values > MAX_FILM {
            return None;
        }
        Some(self.trace_pixels(scene, shot, lighting, seed, true)?.1)
    }

    fn trace_pixels(
        &self,
        scene: &Scene,
        shot: &Shot,
        lighting: &Lighting,
        seed: u32,
        keep: bool,
    ) -> Option<(Vec<ColorPixel>, Vec<Vec3>)> {
        let samples = self.samples()?;
        let size = self.width * self.height;
        if !shot.valid() || self.denoiser.is_some_and(|d| !d.valid()) {
            return None;
        }
        let mut tracer = Tracer::new(self, scene, lighting)?;
        let timed = self.integrator.timed() && !self.compiled_quirks;
        if timed {
            if !self.bins.valid() {
                return None;
            }
            let scale = match self.integrator {
                Integrator::MiTransient => 1.,
                _ => 1. / LIGHT_SPEED,
            };
            tracer.film = RefCell::new(Some(Film {
                bins: vec![Vec3::ZERO; self.bins.count + 1],
                axis: self.bins,
                scale,
            }));
        }
        let mut image = super::sensors::buffer(size)?;
        let mut kept = Vec::new();
        if keep {
            kept.try_reserve_exact(size * (self.bins.count + 1)).ok()?;
        }
        for row in 0..self.height {
            for column in 0..self.width {
                let mut random = Random::new(seed, (row * self.width + column) as u32);
                let mut pixel = ColorPixel::default();
                for sample in 0..samples {
                    let u = random.uniform();
                    let (x, y) = if sample + 1 == samples {
                        (0.5, 0.5)
                    } else {
                        (random.uniform(), random.uniform())
                    };
                    let mut local = self.direction(column as f64 + x, row as f64 + y)?;
                    let mut offset = Vec3::ZERO;
                    if let Some(lens) = self.aperture.filter(|a| a.radius > 0.) {
                        let place = [random.uniform(), random.uniform()];
                        (offset, local) = lens.sample(local, place)?;
                    }
                    let mut ray = shot.ray(u, local, lighting.epsilon, 1e16)?;
                    ray.origin += shot.pose(u)?.1.rotate(offset);
                    let mut state = State {
                        contribution: Vec3::splat(1.),
                        random,
                        depth: 2,
                        indirect: self.indirect,
                        fog: self.fogged_rays(),
                        weight: Vec3::splat(1. / samples as f64),
                        length: 0.,
                    };
                    let view = tracer.trace(&ray, &mut state);
                    random = state.random;
                    pixel.color += view.color / samples as f64;
                    pixel.albedo += view.albedo / samples as f64;
                    if sample + 1 == samples {
                        let turn = shot.pose(u)?.1.conjugate();
                        let n = turn.rotate(view.normal);
                        pixel.normal = Vec3::new(-n.y, n.z, -n.x);
                        pixel.distance = view.distance;
                    }
                }
                if let Some(film) = tracer.film.get_mut() {
                    if self.integrator == Integrator::TimeGated {
                        let gate = &film.bins[..self.bins.count];
                        pixel.color = gate.iter().fold(Vec3::ZERO, |sum, v| sum + *v);
                    }
                    if keep {
                        kept.extend_from_slice(&film.bins);
                    }
                    film.bins.fill(Vec3::ZERO);
                }
                image.push(pixel);
            }
        }
        Some((self.finish(image)?, kept))
    }

    /// Denoise linear pixels, apply `gamma` and check that every color is
    /// finite.
    pub(super) fn finish(&self, mut image: Vec<ColorPixel>) -> Option<Vec<ColorPixel>> {
        if let Some(denoiser) = &self.denoiser {
            denoiser.apply(self.width, self.height, &mut image)?;
        }
        for pixel in &mut image {
            *pixel = self.encode(*pixel);
            if !pixel.color.is_finite() {
                return None;
            }
        }
        Some(image)
    }
}

// The payload of a ray, `PerRayData_camera`.
#[derive(Clone, Copy)]
struct State {
    contribution: Vec3,
    random: Random,
    depth: u32,
    indirect: bool,
    fog: bool,
    // The factor of the color of this ray in the pixel, and the length of the
    // path from the camera to the origin of the ray in metres, for the film.
    weight: Vec3,
    length: f64,
}

impl State {
    // A ray that leaves this surface takes a copy of the random numbers. The
    // surface does not skip the numbers that the ray uses.
    fn next(&self, contribution: Vec3) -> Self {
        Self {
            contribution,
            depth: self.depth + 1,
            ..*self
        }
    }
}

#[derive(Clone, Copy, Default)]
struct View {
    color: Vec3,
    albedo: Vec3,
    normal: Vec3,
    distance: f64,
}

struct Tracer<'a> {
    scene: &'a Scene,
    lighting: &'a Lighting,
    lamps: Vec<Lamp>,
    integrator: Integrator,
    compiled_quirks: bool,
    film: RefCell<Option<Film>>,
}

// The values of a material at a point.
struct Values {
    albedo: Vec3,
    specular: Vec3,
    roughness: f64,
    metallic: f64,
    opacity: f64,
    weight: f64,
    specular_workflow: bool,
}

// Cosines of the light and the half vector at a surface.
struct Angles {
    normal_view: f64,
    normal_light: f64,
    normal_half: f64,
    view_half: f64,
}

impl Angles {
    fn new(normal: Vec3, ray: Vec3, light: Vec3) -> Self {
        let half = (light - ray).normalized();
        Self {
            normal_view: -normal.dot(ray),
            normal_light: normal.dot(light),
            normal_half: normal.dot(half),
            view_half: -ray.dot(half),
        }
    }
}

fn luminance(v: Vec3) -> f64 {
    v.dot(Vec3::new(0.3, 0.59, 0.11))
}

fn largest(v: Vec3) -> f64 {
    v.x.max(v.y).max(v.z)
}

fn power(v: Vec3, exponent: f64) -> Vec3 {
    Vec3::new(v.x.powf(exponent), v.y.powf(exponent), v.z.powf(exponent))
}

fn clamp(v: Vec3) -> Vec3 {
    v.max(Vec3::ZERO).min(Vec3::splat(1.))
}

fn mirror(ray: Vec3, normal: Vec3) -> Vec3 {
    (ray - 2. * normal.dot(ray) * normal).normalized()
}

impl Values {
    // The microfacet distribution without 1/π. A perfect mirror has no lobe.
    fn distribution(&self, cosine: f64) -> f64 {
        let square = self.roughness * self.roughness;
        if square == 0. {
            return 0.;
        }
        let d = cosine * cosine * (square - 1.) + 1.;
        square / (d * d)
    }

    // Smith masking of Hammon, divided by 4 (N·V) (N·L).
    fn masking(&self, a: &Angles) -> f64 {
        let (v, l) = (a.normal_view.abs(), a.normal_light.abs());
        0.5 / (2. * v * l + self.roughness * (l + v - 2. * v * l))
    }

    fn fresnel(&self, a: &Angles) -> Vec3 {
        if self.specular_workflow {
            let low = self.specular * 0.08;
            low + (Vec3::splat(1.) - low) * (1. - a.view_half).max(0.).powi(5)
        } else {
            self.metallic * self.albedo + Vec3::splat(0.04 * (1. - self.metallic))
        }
    }

    // Color of the light that enters the surface. A metal has none.
    fn body(&self) -> Vec3 {
        if self.specular_workflow {
            self.albedo
        } else {
            self.albedo * (1. - self.metallic)
        }
    }

    // `PrincipledBRDF`: the reflected part, times the cosine of the light.
    fn principled(&self, a: &Angles) -> Vec3 {
        let f = self.fresnel(a);
        let diffuse = (Vec3::splat(1.) - f).component_mul(self.albedo) * (1. - self.metallic);
        let gloss = f * (self.distribution(a.normal_half) * self.masking(a));
        clamp((diffuse + gloss) * a.normal_light)
    }
}

impl<'a> Tracer<'a> {
    fn new(camera: &ColorCamera, scene: &'a Scene, lighting: &'a Lighting) -> Option<Self> {
        Some(Self {
            scene,
            lighting,
            lamps: lighting.lamps()?,
            integrator: camera.integrator,
            compiled_quirks: camera.compiled_quirks,
            film: RefCell::new(None),
        })
    }

    // Add light to the bin of a path length.
    fn record(&self, value: Vec3, length: f64) {
        if let Some(film) = self.film.borrow_mut().as_mut() {
            film.add(value, length);
        }
    }

    fn background(&self, direction: Vec3) -> Vec3 {
        match &self.lighting.background {
            Background::Solid(color) => *color,
            Background::Gradient { zenith, horizon } => {
                let mix = direction.z.max(0.);
                mix * *zenith + (1. - mix) * *horizon
            }
            Background::Map(map) => {
                let u = direction.y.atan2(direction.x) / TAU + 0.5;
                let v = direction.z.clamp(-1., 1.).asin() / PI + 0.5;
                power(map.color([u, v]), 2.2)
            }
        }
    }

    fn fogged(&self, color: Vec3, ray: &Ray, distance: f64, fog: bool) -> Vec3 {
        if !fog || self.lighting.fog_scattering == 0. {
            return color;
        }
        let clear = (-self.lighting.fog_scattering * distance).exp();
        clear * color + self.inscatter(ray, distance)
    }

    /// The light that the fog adds to a camera ray over `range`: `fog_color`
    /// times the part of the ray it hides or, with [Integrator::Volumetric],
    /// the single scattering of the point, spot and directional lights in a
    /// homogeneous medium of extinction `fog_scattering` (1/m), albedo
    /// `fog_color` and isotropic phase, without absorption. The ray has
    /// [MEDIUM_STEPS] points of equal transmittance; the light of a point
    /// or spot light loses `exp(-fog_scattering * distance)` on its way, and
    /// a directional light arrives from outside the medium.
    fn inscatter(&self, ray: &Ray, range: f64) -> Vec3 {
        let sigma = self.lighting.fog_scattering;
        let hidden = 1. - (-sigma * range).exp();
        // The miss program of the shaders has the fog color for every integrator.
        if self.integrator != Integrator::Volumetric || self.compiled_quirks {
            return hidden * self.lighting.fog_color;
        }
        let mut light = Vec3::ZERO;
        for k in 0..MEDIUM_STEPS {
            let through = 1. - (k as f64 + 0.5) / MEDIUM_STEPS as f64 * hidden;
            let point = ray.origin + ray.direction * (-through.ln() / sigma);
            for lamp in &self.lamps {
                let Some((direction, distance, color)) = lamp.punctual(point) else {
                    continue;
                };
                let shadow = Ray {
                    origin: point,
                    direction,
                    near: self.lighting.epsilon,
                    far: distance,
                    ignore: None,
                    ..*ray
                };
                if !self.scene.occluded(&shadow) {
                    let lost = if distance < FAR {
                        (-sigma * distance).exp()
                    } else {
                        1.
                    };
                    light += color * lost;
                }
            }
        }
        let phase = 1. / (4. * PI);
        light.component_mul(self.lighting.fog_color) * (hidden * phase / MEDIUM_STEPS as f64)
    }

    fn trace(&self, ray: &Ray, state: &mut State) -> View {
        let Some(hit) = self.scene.nearest(ray) else {
            let c = state.contribution;
            let color = self.background(ray.direction).component_mul(c);
            let fog = self
                .fogged(Vec3::ZERO, ray, ray.far, state.fog)
                .component_mul(c);
            let clear = if state.fog && self.lighting.fog_scattering > 0. {
                0.
            } else {
                1.
            };
            let color = color * clear + fog;
            self.record(state.weight.component_mul(color), f64::INFINITY);
            return View {
                color,
                ..View::default()
            };
        };
        let mut view = View::default();
        // A surface without a normal reflects nothing.
        if let Some(surface) = self.scene.surface(ray, &hit) {
            let at = Point {
                ray,
                surface: &surface,
                position: ray.origin + ray.direction * hit.range,
                range: hit.range,
                blended: self.scene.objects()[hit.object].blended,
            };
            view = match (self.material(&at, 0).reflectance, self.integrator) {
                (Reflectance::Hapke(hapke), _) => {
                    let color = self.hapke(&at, &hapke, state);
                    View {
                        color,
                        ..View::default()
                    }
                }
                // The payload of the shader keeps its defaults.
                (Reflectance::VdbVol, _) => View::default(),
                (_, Integrator::Legacy) => self.legacy(&at, state),
                (_, integrator) if self.compiled_quirks && !integrator.compiled() => {
                    View::default()
                }
                (_, _) => self.path(&at, state),
            };
        }
        view.distance = hit.range;
        view
    }

    fn material(&self, at: &Point, i: usize) -> &Material {
        &self.scene.materials()[at.surface.material + i]
    }

    // `scaled` is false for the mirror ray of the legacy shader, which reads
    // the diffuse texture without its scale.
    fn values(&self, at: &Point, i: usize, linear: bool, scaled: bool) -> Values {
        let m = self.material(at, i);
        let (raw, uv) = (at.surface.uv, m.scaled(at.surface.uv));
        let value = |t: &Option<Arc<Texture>>, v: f64| t.as_ref().map_or(v, |t| t.sample(uv)[0]);
        let t = &m.textures;
        Values {
            albedo: t.diffuse.as_ref().map_or(m.diffuse, |t| {
                let color = t.color(if scaled { uv } else { raw });
                if linear {
                    color
                } else {
                    power(color, 2.2)
                }
            }),
            specular: t.specular.as_ref().map_or(m.specular, |t| t.color(uv)),
            roughness: value(&t.roughness, m.roughness),
            metallic: value(&t.metallic, m.metallic),
            opacity: value(&t.opacity, m.opacity),
            weight: (t.weight.as_ref()).map_or(1. / at.blended as f64, |t| t.sample(raw)[0]),
            specular_workflow: m.specular_workflow,
        }
    }

    // A ray from a surface point. The body of the sensor is visible to it.
    fn follow(&self, at: &Point, direction: Vec3, state: &mut State) -> View {
        let ray = Ray {
            origin: at.position,
            direction,
            near: self.lighting.epsilon,
            far: 1e16,
            ignore: None,
            ..*at.ray
        };
        self.trace(&ray, state)
    }

    fn deeper(&self, state: &State) -> bool {
        state.depth + 1 < self.lighting.max_depth
    }

    /// `CameraLegacyShader`. The color of a ray includes its contribution to
    /// the pixel.
    fn legacy(&self, at: &Point, state: &mut State) -> View {
        let normal = at.surface.normal;
        let direction = at.ray.direction;
        let count = at.blended;
        let contribution = state.contribution;
        // A ray through a surface has no indirect light and no fog.
        let straight = |state: &State, contribution| State {
            indirect: false,
            fog: false,
            ..state.next(contribution)
        };
        let mut view = View::default();
        if count == 1 && self.material(at, 0).opacity_at(at.surface.uv) < 1e-6 {
            if self.deeper(state) {
                view = self.follow(at, direction, &mut straight(state, contribution));
                view.color = self.fogged(view.color, at.ray, at.range, state.fog);
            }
            return view;
        }
        let layers: Vec<Values> = (0..count)
            .map(|i| self.values(at, i, false, true))
            .collect();

        let cover: f64 = layers.iter().map(|m| m.weight * m.opacity).sum();
        if cover < 1. - 1. / 255. {
            let rest = contribution * (1. - cover);
            if largest(rest) > self.lighting.cutoff && self.deeper(state) {
                view.color += self.follow(at, direction, &mut straight(state, rest)).color;
            }
        }

        for lamp in &self.lamps {
            let ray = self.secondary(at);
            let Some(light) = lamp.sample(self.scene, &ray, at.position, normal, &mut state.random)
            else {
                continue;
            };
            // The radiance of a sample has the cosine already.
            let incoming = light.color * light.cosine;
            if light.density <= 0. || largest(incoming) <= 0. {
                continue;
            }
            let a = Angles::new(normal, direction, light.direction);
            for m in &layers {
                let f = m.fresnel(&a);
                let gloss = f * (m.distribution(a.normal_half) * m.masking(&a));
                let share = (Vec3::splat(1.) - f).component_mul(m.body()) + gloss;
                view.color += share.component_mul(incoming).component_mul(contribution)
                    * (m.opacity * m.weight);
            }
        }

        if !state.indirect {
            // Partly a lamp at the camera, partly a sky above the scene.
            let sky = -normal.dot(direction) + 0.5 * normal.z + 0.5;
            for m in &layers {
                view.color += (self.lighting.ambient * sky)
                    .component_mul(m.albedo)
                    .component_mul(contribution)
                    * (m.opacity * m.weight);
            }
        }

        let next = mirror(direction, normal);
        let a = Angles::new(normal, direction, next);
        let mut part = Vec3::ZERO;
        for i in 0..count {
            let m = self.values(at, i, false, false);
            let gloss = m.fresnel(&a) * (m.distribution(a.normal_half) * m.masking(&a));
            // Only a smooth metal has a mirror image.
            let smooth = ((1. - m.roughness) * m.metallic).powi(2);
            let mut weight = m.opacity * m.weight * smooth * a.normal_light / (4. * PI);
            if state.indirect {
                weight *= 0.5;
            }
            part = clamp(part + clamp(gloss * weight).component_mul(contribution));
        }
        let mut image = Vec3::ZERO;
        if luminance(part) > self.lighting.cutoff && self.deeper(state) {
            let mut next_state = State {
                fog: false,
                ..state.next(part)
            };
            image = self.follow(at, next, &mut next_state).color;
            view.color += image;
        }

        if state.indirect {
            let (z1, z2) = (state.random.uniform(), state.random.uniform());
            let next = hemisphere(z1, z2, normal);
            let a = Angles::new(normal, direction, next);
            let mut part = Vec3::ZERO;
            for m in &layers {
                let f = m.fresnel(&a);
                let gloss = f * (m.distribution(a.normal_half) * m.masking(&a));
                let diffuse = (Vec3::splat(1.) - clamp(f)).component_mul(m.body());
                let mut weight = m.opacity * m.weight * a.normal_light;
                // The source halves the part of a surface without a mirror image.
                if image.all_lt(Vec3::splat(1e-6)) {
                    weight *= 0.5;
                }
                part += (gloss + diffuse).component_mul(contribution) * weight;
            }
            if luminance(part) > self.lighting.cutoff && self.deeper(state) {
                let mut next_state = State {
                    fog: false,
                    ..state.next(part)
                };
                view.color += self.follow(at, next, &mut next_state).color;
            }
        }

        let m = self.material(at, 0);
        view.color += m.emissive * (m.emissive_power * normal.dot(direction).abs());
        view.color = self.fogged(view.color, at.ray, at.range, state.fog);
        if state.depth == 2 && state.indirect {
            view.albedo = (layers.iter()).fold(Vec3::ZERO, |sum, m| sum + m.albedo * m.weight);
            view.normal = normal;
        }
        view
    }

    fn secondary(&self, at: &Point) -> Ray {
        Ray {
            near: self.lighting.epsilon,
            ignore: None,
            ..*at.ray
        }
    }

    /// `CameraPathIntegrator`.
    fn path(&self, at: &Point, state: &mut State) -> View {
        let normal = at.surface.normal;
        let direction = at.ray.direction;
        if state.depth == 2 {
            let mut nearest = (f64::INFINITY, Vec3::ZERO);
            for lamp in &self.lamps {
                if let Some(found) = lamp.visible(at.ray.origin, direction) {
                    if found.0 < nearest.0 {
                        nearest = found;
                    }
                }
            }
            if nearest.0 < at.range {
                self.record(
                    state.weight.component_mul(nearest.1),
                    state.length + nearest.0,
                );
                // The source keeps the surface of the last area light.
                let face = self.lamps.iter().rev().find_map(Lamp::surface);
                let (albedo, normal) = face.unwrap_or_default();
                return View {
                    color: nearest.1,
                    albedo,
                    normal,
                    distance: 0.,
                };
            }
        }
        let m = self.values(at, 0, true, true);
        // The light that this surface sends to the pixel passes the fog to it.
        let clear = if state.fog && self.lighting.fog_scattering != 0. {
            (-self.lighting.fog_scattering * at.range).exp()
        } else {
            1.
        };
        let length = state.length + at.range;
        let mut color = Vec3::ZERO;
        let mut lamp_length = f64::INFINITY;
        for lamp in &self.lamps {
            let ray = self.secondary(at);
            let light = lamp.sample(self.scene, &ray, at.position, normal, &mut state.random);
            // Each light replaces the light of the one before it.
            lamp_length = light
                .as_ref()
                .map_or(f64::INFINITY, |light| length + light.distance);
            color = light.map_or(Vec3::ZERO, |light| {
                let a = Angles::new(normal, direction, light.direction);
                light.color.component_mul(m.principled(&a)) / light.density
            });
        }
        self.record(state.weight.component_mul(color) * clear, lamp_length);
        if self.deeper(state) {
            let diffuse = state.indirect
                && match self.material(at, 0).reflectance {
                    Reflectance::Diffuse => true,
                    Reflectance::Specular => false,
                    _ => state.random.uniform() <= 0.5,
                };
            let next = if diffuse {
                let (z1, z2) = (state.random.uniform(), state.random.uniform());
                hemisphere(z1, z2, normal)
            } else {
                mirror(direction, normal)
            };
            let a = Angles::new(normal, direction, next);
            let mut share = m.principled(&a);
            if !diffuse {
                share *= ((1. - m.roughness) * m.metallic).powi(2);
            }
            let mut part = state.contribution.component_mul(share);
            if state.depth > 3 && largest(part) < 0.1 {
                // Russian roulette ends most of the weak paths.
                let survive = largest(part).clamp(0.05, 0.95);
                part = if state.random.uniform() > survive {
                    Vec3::ZERO
                } else {
                    part / survive
                };
            }
            if luminance(part) > self.lighting.cutoff {
                let mut next_state = State {
                    weight: state.weight.component_mul(share) * (PI / a.normal_light * clear),
                    length,
                    ..state.next(part)
                };
                let light = self.follow(at, next, &mut next_state).color;
                color += light.component_mul(share) * (PI / a.normal_light);
            }
        }
        let ambient = self.lighting.ambient.component_mul(m.albedo);
        self.record(state.weight.component_mul(ambient) * clear, f64::INFINITY);
        let fog = if clear < 1. {
            self.inscatter(at.ray, at.range)
        } else {
            Vec3::ZERO
        };
        self.record(state.weight.component_mul(fog), f64::INFINITY);
        color += ambient;
        let mut view = View {
            color: clear * color + fog,
            ..View::default()
        };
        if state.depth == 2 {
            view.albedo = m.albedo;
            view.normal = normal;
        }
        view
    }

    // The part of the light that passes all surfaces up to a distance,
    // `ShadowShader`.
    fn passing(&self, at: &Point, direction: Vec3, distance: f64, depth: u32) -> f64 {
        let mut ray = Ray {
            origin: at.position,
            direction,
            far: distance,
            ..self.secondary(at)
        };
        let mut part = 1.;
        let mut depth = depth;
        loop {
            let Some(hit) = self.scene.nearest(&ray) else {
                return part;
            };
            let Some(surface) = self.scene.surface(&ray, &hit) else {
                return part;
            };
            let material = &self.scene.materials()[surface.material];
            part *= 1. - material.opacity_at(surface.uv);
            if part <= self.lighting.cutoff || depth + 1 >= self.lighting.max_depth {
                return part;
            }
            depth += 1;
            ray.origin += direction * hit.range;
            ray.far -= hit.range;
        }
    }

    /// `CameraHapkeShader`. The source samples point lights only, with their
    /// own loss over the distance. Here the other lights have the radiance of
    /// the other shaders.
    fn hapke(&self, at: &Point, hapke: &Hapke, state: &State) -> Vec3 {
        let normal = at.surface.normal;
        let albedo = self.material(at, 0).diffuse;
        let mut color = Vec3::ZERO;
        for lamp in &self.lamps {
            let (direction, distance, radiance) = match lamp.light {
                Light::Point {
                    position,
                    color,
                    range,
                    ..
                } => {
                    let to = position - at.position;
                    let square = range * range;
                    let gain = square / (to.dot(to) + square);
                    (to.normalized(), to.norm(), color * gain)
                }
                _ => match lamp.distant(at.position) {
                    Some(sample) => sample,
                    None => continue,
                },
            };
            let cosine = normal.dot(direction);
            if cosine <= 0. {
                continue;
            }
            let part = self.passing(at, direction, distance, state.depth + 1);
            if part > 0. {
                let f = hapke.reflectance(normal, -at.ray.direction, direction);
                let light = radiance * (part * cosine * f);
                let length = state.length + at.range + distance;
                self.record(
                    state.weight.component_mul(light.component_mul(albedo)),
                    length,
                );
                color += light;
            }
        }
        color.component_mul(albedo)
    }
}

struct Point<'a> {
    ray: &'a Ray,
    surface: &'a Surface,
    position: Vec3,
    range: f64,
    blended: usize,
}

impl Hapke {
    /// Bidirectional reflectance with the shadow function of a rough surface.
    fn reflectance(&self, normal: Vec3, view: Vec3, light: Vec3) -> f64 {
        let sine = |c: f64| (1. - c * c).max(0.).sqrt();
        let (cos_i, cos_e) = (normal.dot(light), normal.dot(view));
        let cos_g = light.dot(view);
        let (sin_i, sin_e, sin_g) = (sine(cos_i), sine(cos_e), sine(cos_g));
        let (cot_i, cot_e) = (cos_i / sin_i, cos_e / sin_e);
        let side = |v: Vec3, cosine: f64| (v - cosine * normal).normalized();
        let cos_psi = side(light, cos_i).dot(side(view, cos_e)).clamp(-1., 1.);
        let psi = cos_psi.acos();
        let f = (-2. * (0.5 * psi).tan()).exp();
        let half = (0.5 * psi).sin().powi(2);
        let part = psi / PI;

        let tangent = self.slope.tan();
        let chi = 1. / (1. + PI * tangent * tangent).sqrt();
        // The probabilities that a slope faces away.
        let one = |cot: f64| (-2. / PI * cot / tangent).exp();
        let two = |cot: f64| (-(cot / tangent).powi(2) / PI).exp();
        let (e1i, e2i, e1e, e2e) = (one(cot_i), two(cot_i), one(cot_e), two(cot_e));
        let flat = |c: f64, s: f64, e1: f64, e2: f64| chi * (c + s * tangent * e2 / (2. - e1));
        let (eta_i, eta_e) = (flat(cos_i, sin_i, e1i, e2i), flat(cos_e, sin_e, e1e, e2e));
        // The source compares the incidence with the phase angle here.
        let near = cos_i >= cos_g;
        let (mu_i, mu_e, hidden) = if near {
            let d = 2. - e1e - part * e1i;
            (
                cos_i + sin_i * tangent * (cos_psi * e2e + half * e2i) / d,
                cos_e + sin_e * tangent * (e2e - half * e2i) / d,
                cos_i / eta_i,
            )
        } else {
            let d = 2. - e1i - part * e1e;
            (
                cos_i + sin_i * tangent * (e2i - half * e2e) / d,
                cos_e + sin_e * tangent * (cos_psi * e2i + half * e2e) / d,
                cos_e / eta_e,
            )
        };
        let (mu_i, mu_e) = (chi * mu_i, chi * mu_e);
        let shadow = mu_e / eta_e * (cos_i / eta_i) * chi / (1. - f + f * chi * hidden);

        // Porosity, opposition effect, phase function and multiple scattering.
        let volume = 1.209 * self.filling.powf(2. / 3.);
        let porosity = -(1. - volume).ln() / volume;
        let opposition = self.opposition / (1. + sin_g / (1. + cos_g) / self.opposition_width);
        let (w, b, c) = (self.albedo, self.shape, self.weight);
        let lobe = |sign: f64| (1. - b * b) / (1. + sign * 2. * b * cos_g + b * b).powf(1.5);
        let phase = 0.5 * (1. + c) * lobe(-1.) + 0.5 * (1. - c) * lobe(1.);
        let root = (1. - w).sqrt();
        let r0 = (1. - root) / (1. + root);
        let scatter = |mu: f64| {
            let x = mu / porosity;
            1. / (1. - w * x * (r0 + 0.5 * (1. - 2. * r0 * x) * ((1. + x) / x).ln()))
        };
        let multiple = scatter(mu_i) * scatter(mu_e) - 1.;
        mu_i / (mu_i + mu_e) * porosity * w / (4. * PI)
            * (phase * (1. + opposition) + multiple)
            * shadow
            / cos_i
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_gamma_is_the_one_of_the_camera_sensor() {
        let camera = ColorCamera::new(2, 2, 1., Lens::Pinhole).unwrap();
        assert_eq!(
            (camera.gamma, camera.fog, camera.indirect),
            (2.2, false, false)
        );
        assert!(!camera.compiled_quirks && !camera.fogged_rays());
        let compiled = ColorCamera {
            compiled_quirks: true,
            ..camera
        };
        assert!(!compiled.fogged_rays());
        assert!(ColorCamera {
            physical: true,
            ..compiled
        }
        .fogged_rays());
    }
}
