//! Surface properties for each sensor, following `MaterialParameters`.
use super::Texture;
use crate::math::Vec3;
use std::sync::Arc;

/// How a surface answers each kind of ray. The default is the one of
/// `ChVisualMaterial`: a white, smooth, opaque dielectric.
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    /// Diffuse and specular color, from 0 to 1.
    pub diffuse: Vec3,
    pub specular: Vec3,
    /// Color of the emitted light, and its power.
    pub emissive: Vec3,
    pub emissive_power: f64,
    /// 1 is opaque and 0 invisible.
    pub opacity: f64,
    pub roughness: f64,
    pub metallic: f64,
    /// Take the reflectance from `specular`, else from `metallic`.
    pub specular_workflow: bool,
    pub reflectance: Reflectance,
    pub textures: Textures,
    /// Repetitions of the textures over a unit of `u` and `v`.
    pub texture_scale: [f64; 2],
    /// Reflectivity at the wavelength of a lidar, from 0 to 1.
    pub lidar_intensity: f64,
    /// Radar backscatter coefficient, zero or more.
    pub radar_backscatter: f64,
    /// Semantic class and instance for a segmentation camera.
    pub label: crate::camera::Label,
}

/// Each image replaces the value of the same name. Values with one channel
/// use the red one.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Textures {
    /// A texel with zero alpha is a hole in an unblended surface.
    pub diffuse: Option<Arc<Texture>>,
    pub specular: Option<Arc<Texture>>,
    /// Directions in tangent space, scaled from -1..=1 to 0..=1.
    pub normal: Option<Arc<Texture>>,
    pub metallic: Option<Arc<Texture>>,
    pub roughness: Option<Arc<Texture>>,
    pub opacity: Option<Arc<Texture>>,
    /// Share of the material in a blend. It ignores `texture_scale`.
    pub weight: Option<Arc<Texture>>,
}

/// The model of the reflected light. `Diffuse` and `Specular` limit the
/// directions that the path integrator follows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Reflectance {
    Diffuse,
    Specular,
    #[default]
    Principled,
    Hapke(Hapke),
}

/// Reflectance of a granular planetary surface (Hapke 2012).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hapke {
    /// Average single-scattering albedo, below 1.
    pub albedo: f64,
    /// Shape of the two lobes of the phase function, and the weight of the
    /// backward lobe.
    pub shape: f64,
    pub weight: f64,
    /// Amplitude and angular width of the shadow-hiding opposition effect.
    pub opposition: f64,
    pub opposition_width: f64,
    /// Fraction of the volume that the grains fill.
    pub filling: f64,
    /// Mean slope of the rough surface in radians.
    pub slope: f64,
}

impl Default for Material {
    fn default() -> Self {
        Self {
            diffuse: Vec3::new(1., 1., 1.),
            specular: Vec3::new(0.2, 0.2, 0.2),
            emissive: Vec3::ZERO,
            emissive_power: 0.,
            opacity: 1.,
            roughness: 0.,
            metallic: 0.,
            specular_workflow: true,
            reflectance: Reflectance::Principled,
            textures: Textures::default(),
            texture_scale: [1.; 2],
            lidar_intensity: 1.,
            radar_backscatter: 1.,
            label: Default::default(),
        }
    }
}

impl Material {
    pub(super) fn valid(&self) -> bool {
        let unit = |v: &f64| (0.0..=1.0).contains(v);
        let positive = |v: &f64| *v >= 0. && v.is_finite();
        let color = |v: Vec3| [v.x, v.y, v.z];
        let hapke = match self.reflectance {
            Reflectance::Hapke(h) => {
                (0.0..1.0).contains(&h.albedo)
                    && h.opposition_width > 0.
                    && h.filling > 0.
                    && h.filling < 0.752
                    && (0.0..std::f64::consts::FRAC_PI_2).contains(&h.slope)
                    && (-1.0..1.0).contains(&h.shape)
                    && h.weight.is_finite()
                    && h.opposition.is_finite()
            }
            _ => true,
        };
        [
            self.lidar_intensity,
            self.opacity,
            self.roughness,
            self.metallic,
        ]
        .iter()
        .chain(&color(self.diffuse))
        .chain(&color(self.specular))
        .all(unit)
            && [self.radar_backscatter, self.emissive_power]
                .iter()
                .chain(&color(self.emissive))
                .all(positive)
            && self.texture_scale.iter().all(|v| v.is_finite())
            && hapke
    }

    pub(super) fn scaled(&self, [u, v]: [f64; 2]) -> [f64; 2] {
        [u * self.texture_scale[0], v * self.texture_scale[1]]
    }

    /// The opacity at a point. A hole in the diffuse texture hides the surface.
    pub(super) fn opacity_at(&self, uv: [f64; 2]) -> f64 {
        let uv = self.scaled(uv);
        if let Some(t) = &self.textures.opacity {
            return t.sample(uv)[0];
        }
        match &self.textures.diffuse {
            Some(t) if t.sample(uv)[3] < 1e-6 => 0.,
            _ => self.opacity,
        }
    }
}
