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
    /// Ambient color, from 0 to 1 (ChVisualMaterial Ka).
    pub ambient: Vec3,
    /// Phong exponent, from 0 to 1000 (Ns).
    pub specular_exponent: f64,
    /// Illumination model of the OBJ format, from 0 to 10.
    pub illumination: i32,
    /// Exponent, largest and smallest value of the Fresnel term.
    pub fresnel_exp: f64,
    pub fresnel_max: f64,
    pub fresnel_min: f64,
    pub anisotropy: f64,
    /// The file names of the texture maps, empty for none.
    pub texture_files: TextureFiles,
    /// The BSDF label of ChVisualMaterial (SetBSDF). The renderer follows
    /// [Material::reflectance]; this label is kept as the asset gives it.
    pub bsdf: BsdfType,
    /// SetHapkeParameters in single precision: w, b, c, B_s0, h_s, phi
    /// and theta_p, all 0 by default. [Reflectance::Hapke] carries the
    /// values the renderer uses.
    pub hapke_parameters: [f64; 7],
}

/// ChVisualBSDFType: the BSDF types a material can name.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BsdfType {
    Diffuse,
    Specular,
    Dielectric,
    Glossy,
    SimplePrincipled,
    #[default]
    Principled,
    Hapke,
    Retroreflective,
    Vdb,
    VdbHapke,
    VdbVol,
}

impl BsdfType {
    /// Same order as the C++ enum.
    pub const ALL: [Self; 11] = [
        Self::Diffuse,
        Self::Specular,
        Self::Dielectric,
        Self::Glossy,
        Self::SimplePrincipled,
        Self::Principled,
        Self::Hapke,
        Self::Retroreflective,
        Self::Vdb,
        Self::VdbHapke,
        Self::VdbVol,
    ];
}

/// The texture maps of ChVisualMaterial, in the order of its setters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextureMap {
    Kd,
    Ks,
    Ke,
    NormalMap,
    Metallic,
    Roughness,
    Opacity,
    Weight,
    Displacement,
    AmbientOcclusion,
}

impl TextureMap {
    pub const ALL: [Self; 10] = [
        Self::Kd,
        Self::Ks,
        Self::Ke,
        Self::NormalMap,
        Self::Metallic,
        Self::Roughness,
        Self::Opacity,
        Self::Weight,
        Self::Displacement,
        Self::AmbientOcclusion,
    ];
}

/// The file name of each texture map, as ChVisualMaterial keeps it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TextureFiles {
    names: [String; 10],
}

/// Longest texture file name, in bytes.
pub const MAX_TEXTURE_NAME: usize = 4096;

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
    /// `BSDFType::VDBVOL`: a camera ray that meets this material ends without
    /// light, fog, albedo and normal, with the range of the surface, because
    /// the shader of volumes is empty in a build without NanoVDB. The other
    /// sensors and the shadows see the surface as usual.
    VdbVol,
}

/// `SchlickPhase`: the part of the light per steradian that a medium scatters
/// from the direction of the light to a direction with this cosine. `k`
/// between -1 and 1 gives backward to forward scattering, 0 the same part in
/// every direction.
pub fn schlick_phase(cosine: f64, k: f64) -> f64 {
    (1. - k * k) / (4. * std::f64::consts::PI * (1. - k * cosine).powi(2))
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
            // ChVisualMaterial stores 0.2f.
            specular: Vec3::new(0.2f32 as f64, 0.2f32 as f64, 0.2f32 as f64),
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
            ambient: Vec3::new(0.2f32 as f64, 0.2f32 as f64, 0.2f32 as f64),
            specular_exponent: 88.,
            illumination: 0,
            fresnel_exp: 5.,
            fresnel_max: 1.,
            fresnel_min: 0.,
            anisotropy: 0.,
            texture_files: TextureFiles::default(),
            bsdf: BsdfType::Principled,
            hapke_parameters: [0.; 7],
        }
    }
}

// ChVisualMaterial stores single precision values.
fn single(x: f64) -> f64 {
    x as f32 as f64
}

// ChColor holds floats, so C++ checks the rounded channels: 1 + 1e-8 rounds
// to 1 and is accepted.
fn unit_color(c: Vec3) -> Option<Vec3> {
    let c = Vec3::new(single(c.x), single(c.y), single(c.z));
    [c.x, c.y, c.z]
        .iter()
        .all(|v| (0.0..=1.0).contains(v))
        .then_some(c)
}

/// The setters of ChVisualMaterial. A value that the C++ setter ignores is
/// refused with None and the material unchanged; a value that it clamps is
/// clamped. Values are rounded to single precision before the check, as the
/// C++ setters take floats. A value that is not finite is refused.
impl Material {
    /// SetAmbientColor: each channel in `[0, 1]`.
    pub fn set_ambient_color(&mut self, c: Vec3) -> Option<()> {
        self.ambient = unit_color(c)?;
        Some(())
    }
    /// SetDiffuseColor: each channel in `[0, 1]`.
    pub fn set_diffuse_color(&mut self, c: Vec3) -> Option<()> {
        self.diffuse = unit_color(c)?;
        Some(())
    }
    /// SetSpecularColor: each channel in `[0, 1]`.
    pub fn set_specular_color(&mut self, c: Vec3) -> Option<()> {
        self.specular = unit_color(c)?;
        Some(())
    }
    /// SetEmissiveColor: each channel in `[0, 1]`.
    pub fn set_emissive_color(&mut self, c: Vec3) -> Option<()> {
        self.emissive = unit_color(c)?;
        Some(())
    }
    /// GetUseHapke: false. ChVisualMaterial initializes the flag to false
    /// and no member sets it, not even SetBSDF(HAPKE); the renderer reads
    /// [Material::reflectance] instead.
    pub fn use_hapke(&self) -> bool {
        false
    }
    /// SetEmissivePower: any finite value, a negative one included, as the
    /// C++ setter checks nothing.
    pub fn set_emissive_power(&mut self, power: f64) -> Option<()> {
        power
            .is_finite()
            .then(|| self.emissive_power = single(power))
    }
    /// SetSpecularExponent: from 0 to 1000.
    pub fn set_specular_exponent(&mut self, e: f64) -> Option<()> {
        let e = single(e);
        (0.0..=1000.0)
            .contains(&e)
            .then(|| self.specular_exponent = e)
    }
    /// SetOpacity: from 0 (transparent) to 1 (opaque).
    pub fn set_opacity(&mut self, o: f64) -> Option<()> {
        let o = single(o);
        (0.0..=1.0).contains(&o).then(|| self.opacity = o)
    }
    /// SetIllumination: an OBJ illumination model from 0 to 10.
    pub fn set_illumination(&mut self, i: i32) -> Option<()> {
        (0..=10).contains(&i).then(|| self.illumination = i)
    }
    /// SetFresnelExp, clamped to `[1, 1000]`.
    pub fn set_fresnel_exp(&mut self, e: f64) -> Option<()> {
        self.fresnel_exp = single(e.is_finite().then_some(e)?.clamp(1., 1000.));
        Some(())
    }
    /// SetFresnelMax, clamped to `[0, 1]`.
    pub fn set_fresnel_max(&mut self, v: f64) -> Option<()> {
        self.fresnel_max = single(v.is_finite().then_some(v)?.clamp(0., 1.));
        Some(())
    }
    /// SetFresnelMin, clamped to `[0, 1]`.
    pub fn set_fresnel_min(&mut self, v: f64) -> Option<()> {
        self.fresnel_min = single(v.is_finite().then_some(v)?.clamp(0., 1.));
        Some(())
    }
    /// SetRoughness, clamped to `[0.001, 1]`.
    pub fn set_roughness(&mut self, r: f64) -> Option<()> {
        self.roughness = single(r.is_finite().then_some(r)?.clamp(0.001, 1.));
        Some(())
    }
    /// SetMetallic, clamped to `[0.001, 1]`.
    pub fn set_metallic(&mut self, m: f64) -> Option<()> {
        self.metallic = single(m.is_finite().then_some(m)?.clamp(0.001, 1.));
        Some(())
    }
    /// SetAnisotropy, clamped to `[0, 1]`.
    pub fn set_anisotropy(&mut self, a: f64) -> Option<()> {
        self.anisotropy = single(a.is_finite().then_some(a)?.clamp(0., 1.));
        Some(())
    }
    /// SetTextureScale of every map.
    pub fn set_texture_scale(&mut self, x: f64, y: f64) -> Option<()> {
        (x.is_finite() && y.is_finite()).then(|| self.texture_scale = [single(x), single(y)])
    }
    /// SetKdTexture and the other texture setters. C++ throws when the
    /// file does not exist; without a file system the port refuses an
    /// empty name and a name above [MAX_TEXTURE_NAME] bytes.
    pub fn set_texture_file(&mut self, map: TextureMap, name: &str) -> Option<()> {
        (!name.is_empty() && name.len() <= MAX_TEXTURE_NAME && !name.contains('\0'))
            .then(|| self.texture_files.names[map as usize] = name.to_owned())
    }
    /// SetBSDF: the label only; see [Material::bsdf].
    pub fn set_bsdf(&mut self, bsdf: BsdfType) {
        self.bsdf = bsdf;
    }
    /// SetHapkeParameters(w, b, c, B_s0, h_s, phi, theta_p), stored in
    /// single precision; finite values only.
    pub fn set_hapke_parameters(&mut self, p: [f64; 7]) -> Option<()> {
        p.iter()
            .all(|v| v.is_finite())
            .then(|| self.hapke_parameters = p.map(single))
    }
    /// GetKdTexture and the other texture getters; empty when unset.
    pub fn texture_file(&self, map: TextureMap) -> &str {
        &self.texture_files.names[map as usize]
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
