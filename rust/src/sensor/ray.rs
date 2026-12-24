//! The settings that the ray-traced sensor classes keep: ChCameraSensor,
//! ChPhysCameraSensor, ChDepthCamera, ChNormalCamera, ChSegmentationCamera,
//! ChLidarSensor and ChRadarSensor. [super::RenderedSensor::with_settings]
//! builds a sensor as their constructors do, [super::RenderedSensor::set]
//! applies their setters, and the settings turn into the camera, lidar or
//! radar of the ray tracer. Angles are in radians, lengths in metres and
//! times in seconds, in f32 as Chrono stores them.

use super::base::{BufferKind, Filter, FilterKind};
use super::graph::SensorClass;
use crate::camera::{
    inverse_radial, Denoiser, DepthCamera, Lens, PhysCamera, PhysControl, PhysModel,
};
use crate::lidar::{Beam, Lidar, MAX_RAYS};
use crate::radar::Radar;
use crate::rays::{ColorCamera, Integrator};

/// `CameraLensModelType`, in the order of its values.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LensModel {
    /// `PINHOLE`.
    #[default]
    Pinhole,
    /// `FOV_LENS`, the wide-angle spherical lens.
    FovLens,
    /// `RADIAL`, the polynomial lens.
    Radial,
}

/// The lens of a camera: its model and the radial coefficients, which a
/// camera keeps whatever the model is.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LensSettings {
    model: LensModel,
    distortion: [f32; 3],
    parameters: [f32; 9],
}

impl LensSettings {
    /// A lens without distortion coefficients.
    pub fn new(model: LensModel) -> Self {
        Self {
            model,
            ..Self::default()
        }
    }

    /// `GetLensModelType`.
    pub fn model(&self) -> LensModel {
        self.model
    }

    /// A lens with coefficients; zeros leave them unset, as the constructors
    /// do. None where [Self::set_radial] refuses them.
    pub fn with_radial(model: LensModel, k: [f32; 3]) -> Option<Self> {
        let mut lens = Self::new(model);
        (k == [0.; 3] || lens.set_radial(k)).then_some(lens)
    }

    /// `SetRadialLensParameters` (k1, k2, k3): the model stays as it is.
    /// Refuses coefficients whose inverse is not finite in f32.
    pub fn set_radial(&mut self, k: [f32; 3]) -> bool {
        let parameters = inverse_radial(k.map(f64::from)).map(|v| v as f32);
        let valid = parameters.iter().all(|v| v.is_finite());
        if valid {
            (self.distortion, self.parameters) = (k, parameters);
        }
        valid
    }

    /// `GetCameraDistortionCoefficients`: zero before [Self::set_radial].
    pub fn distortion(&self) -> [f32; 3] {
        self.distortion
    }

    /// `GetLensParameters`: the coefficients a0 to a8 of
    /// `CalcInvRadialModel`, zero before [Self::set_radial].
    pub fn parameters(&self) -> [f32; 9] {
        self.parameters
    }

    /// The lens that the rays use.
    pub fn lens(&self) -> Lens {
        match self.model {
            LensModel::Pinhole => Lens::Pinhole,
            LensModel::FovLens => Lens::Fov,
            LensModel::Radial => Lens::Radial(self.distortion.map(f64::from)),
        }
    }
}

/// The rendering arguments that ChCameraSensor and ChPhysCameraSensor share.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rendering {
    /// `GetSampleFactor`: samples along each edge of a pixel.
    pub sample_factor: u32,
    /// `GetUseGI`: follow diffuse reflections.
    pub use_gi: bool,
    /// `GetUseDenoiser`: [Denoiser] here, the OptiX network in Chrono.
    pub use_denoiser: bool,
    /// `GetIntegrator`.
    pub integrator: Integrator,
    /// `GetGamma`.
    pub gamma: f32,
    /// `GetUseFog`.
    pub use_fog: bool,
}

impl Rendering {
    /// The default arguments of the ChCameraSensor constructor.
    pub const CAMERA: Self = Self {
        sample_factor: 1,
        use_gi: false,
        use_denoiser: false,
        integrator: Integrator::Legacy,
        gamma: 2.2,
        use_fog: false,
    };
    /// The default arguments of the ChPhysCameraSensor constructor.
    pub const PHYS_CAMERA: Self = Self {
        gamma: 1.,
        ..Self::CAMERA
    };

    fn camera(&self, width: u32, height: u32, fov: f32, lens: Lens) -> Option<ColorCamera> {
        let (width, height) = (width as usize, height as usize);
        let mut c = ColorCamera::new(width, height, f64::from(fov), lens)?;
        c.factor = self.sample_factor as usize;
        c.gamma = f64::from(self.gamma);
        c.integrator = self.integrator;
        c.indirect = self.use_gi;
        c.fog = self.use_fog;
        c.denoiser = self.use_denoiser.then(Denoiser::default);
        (self.gamma.is_finite() && c.samples().is_some()).then_some(c)
    }
}

/// ChCameraSensor, and ChVulkanCameraSensor with the default arguments for
/// what it lacks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraSensor {
    pub width: u32,
    pub height: u32,
    /// `GetHFOV`.
    pub h_fov: f32,
    pub lens: LensSettings,
    pub rendering: Rendering,
}

impl CameraSensor {
    /// The camera of the ray tracer. None for a size, field of view, lens,
    /// sample factor or gamma that it cannot render.
    pub fn color_camera(&self) -> Option<ColorCamera> {
        self.rendering
            .camera(self.width, self.height, self.h_fov, self.lens.lens())
    }
}

/// ChPhysCameraSensor: [PhysCamera] holds the control and model parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysCameraSensor {
    camera: PhysCamera,
    lens: LensSettings,
    pub rendering: Rendering,
}

impl PhysCameraSensor {
    /// The sensor of `camera`, whose lens gives the model and coefficients.
    /// None for a radial lens without a finite inverse in f32.
    pub fn new(camera: PhysCamera, rendering: Rendering) -> Option<Self> {
        let (model, k) = match camera.lens() {
            Lens::Pinhole => (LensModel::Pinhole, [0.; 3]),
            Lens::Fov => (LensModel::FovLens, [0.; 3]),
            Lens::Radial(k) => (LensModel::Radial, k.map(|v| v as f32)),
        };
        let lens = LensSettings::with_radial(model, k)?;
        Some(Self {
            camera,
            lens,
            rendering,
        })
    }

    /// The control and model parameters and the filter chain.
    pub fn camera(&self) -> &PhysCamera {
        &self.camera
    }

    pub fn lens(&self) -> &LensSettings {
        &self.lens
    }

    /// The camera of the ray tracer that renders the input of the filters.
    pub fn color_camera(&self) -> Option<ColorCamera> {
        let (width, height) = self.camera.size();
        let fov = self.camera.fov();
        let mut c = (self.rendering).camera(width, height, fov, self.lens.lens())?;
        c.physical = true;
        c.compiled_quirks = self.camera.compiled_quirks;
        Some(c)
    }
}

/// ChDepthCamera, ChNormalCamera and ChSegmentationCamera.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceSensor {
    pub width: u32,
    pub height: u32,
    /// `GetHFOV`.
    pub h_fov: f32,
    pub lens: LensSettings,
    /// `GetMaxDepth` of ChDepthCamera. The rays of the two others end at
    /// 1e16 m ([SurfaceSensor::FAR]).
    pub max_depth: f32,
}

impl SurfaceSensor {
    /// The end of the rays of the camera shaders.
    pub const FAR: f32 = 1e16;
    /// The default `maxDepth` of the ChDepthCamera constructor.
    pub const DEFAULT_MAX_DEPTH: f32 = 1000.;

    /// The camera of the ray tracer, whose rays start at `epsilon`, the
    /// scene epsilon (1e-3 m in Chrono).
    pub fn depth_camera(&self, epsilon: f64) -> Option<DepthCamera> {
        DepthCamera::new(
            self.width as usize,
            self.height as usize,
            f64::from(self.h_fov),
            epsilon,
            f64::from(self.max_depth),
            self.lens.lens(),
        )
    }
}

/// The settings of a ray-traced sensor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RaySettings {
    Camera(CameraSensor),
    PhysCamera(PhysCameraSensor),
    Depth(SurfaceSensor),
    Normal(SurfaceSensor),
    Segmentation(SurfaceSensor),
    /// The beam grid with its limits, and the beam.
    Lidar(Lidar, Beam),
    Radar(Radar),
}

/// One setter of a ray-traced sensor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Setting {
    /// `SetHFOV` of ChVulkanCameraSensor.
    HFov(f32),
    /// `SetLensModelType` of ChCameraSensor.
    LensModel(LensModel),
    /// `SetRadialLensParameters` of the five cameras.
    Radial([f32; 3]),
    /// `SetGamma` of ChCameraSensor.
    Gamma(f32),
    /// `SetSampleFactor` of ChCameraSensor.
    SampleFactor(u32),
    /// `SetUseFog` of ChCameraSensor.
    UseFog(bool),
    /// `SetMaxDepth` of ChDepthCamera.
    MaxDepth(f32),
    /// `SetCtrlParameters` of ChPhysCameraSensor.
    Control(PhysControl),
    /// `SetModelParameters` of ChPhysCameraSensor.
    Model(PhysModel),
}

fn named(kind: FilterKind, name: &str) -> Filter {
    Filter::named(kind, name).unwrap_or_else(|| Filter::new(kind))
}

impl RaySettings {
    pub fn class(&self) -> SensorClass {
        match self {
            Self::Camera(_) => SensorClass::Camera,
            Self::PhysCamera(_) => SensorClass::PhysCamera,
            Self::Depth(_) => SensorClass::Depth,
            Self::Normal(_) => SensorClass::Normal,
            Self::Segmentation(_) => SensorClass::Segmentation,
            Self::Lidar(..) => SensorClass::Lidar,
            Self::Radar(_) => SensorClass::Radar,
        }
    }

    /// `GetWidth` and `GetHeight` of ChOptixSensor: the launch size. A lidar
    /// launches `2 sample_radius - 1` rays along each edge of a beam.
    pub fn launch_size(&self) -> (usize, usize) {
        match self {
            Self::Camera(c) => (c.width as usize, c.height as usize),
            Self::PhysCamera(c) => {
                let (w, h) = c.camera.size();
                (w as usize, h as usize)
            }
            Self::Depth(c) | Self::Normal(c) | Self::Segmentation(c) => {
                (c.width as usize, c.height as usize)
            }
            Self::Lidar(lidar, beam) => {
                let side = (2 * beam.sample_radius).saturating_sub(1);
                let (w, h) = lidar.size();
                (w * side, h * side)
            }
            Self::Radar(radar) => radar.size(),
        }
    }

    /// The lens of a camera; None for a lidar or a radar.
    pub fn lens(&self) -> Option<&LensSettings> {
        match self {
            Self::Camera(c) => Some(&c.lens),
            Self::PhysCamera(c) => Some(&c.lens),
            Self::Depth(c) | Self::Normal(c) | Self::Segmentation(c) => Some(&c.lens),
            Self::Lidar(..) | Self::Radar(_) => None,
        }
    }

    /// Whether the ray tracer can render the sensor within [MAX_RAYS].
    pub fn valid(&self) -> bool {
        match self {
            Self::Camera(c) => c.color_camera().is_some(),
            Self::PhysCamera(c) => c.color_camera().is_some(),
            Self::Depth(c) | Self::Normal(c) | Self::Segmentation(c) => {
                c.depth_camera(1e-3).is_some()
            }
            Self::Lidar(lidar, beam) => {
                let (w, h) = lidar.size();
                w.checked_mul(h).is_some_and(|n| beam.valid(n))
            }
            // Radar::new checked it.
            Self::Radar(radar) => {
                let (w, h) = radar.size();
                w * h <= MAX_RAYS
            }
        }
    }

    /// The filters that the constructor places in the list, front to back.
    pub(crate) fn filters(&self) -> Vec<Filter> {
        match self {
            Self::Camera(_) => vec![Filter::new(FilterKind::ImageHalf4ToRgba8)],
            Self::PhysCamera(c) => {
                let f = c.camera.filters();
                let first = if f.defocus {
                    Filter::new(FilterKind::PhysCameraDefocusBlur)
                } else {
                    named(
                        FilterKind::RgbdHalf4ToImageHalf4,
                        "RGBD(Half4) to Image(Half4) filter",
                    )
                };
                let mut list = vec![first];
                list.extend(
                    [
                        (f.vignetting, FilterKind::PhysCameraVignetting),
                        (f.aggregator, FilterKind::PhysCameraAggregator),
                        (f.noise, FilterKind::PhysCameraNoise),
                        (f.response, FilterKind::PhysCameraExpsrToDv),
                    ]
                    .into_iter()
                    .filter(|(on, _)| *on)
                    .map(|(_, kind)| Filter::new(kind)),
                );
                list.push(named(
                    FilterKind::ImageHalf4ToRgba16,
                    "Image(Half4) to RGBA16 filter",
                ));
                list
            }
            Self::Depth(_) => vec![
                Filter::new(FilterKind::Access(BufferKind::Depth)),
                Filter::new(FilterKind::DepthToRgba8),
            ],
            Self::Normal(_) => vec![
                Filter::new(FilterKind::Access(BufferKind::Normal)),
                Filter::new(FilterKind::NormalToRgba8),
            ],
            Self::Lidar(_, beam) if beam.sample_radius > 1 => {
                vec![named(FilterKind::LidarReduce, "lidar reduction")]
            }
            Self::Segmentation(_) | Self::Lidar(..) | Self::Radar(_) => Vec::new(),
        }
    }

    /// Apply one setter. Returns false, with the settings unchanged, for a
    /// class without the setter or a value that the ray tracer cannot use;
    /// the C++ setters store any value.
    pub(crate) fn set(&mut self, setting: Setting) -> bool {
        let mut next = *self;
        let taken = match (&mut next, setting) {
            (Self::Camera(c), Setting::HFov(fov)) => {
                c.h_fov = fov;
                true
            }
            (Self::Camera(c), Setting::LensModel(model)) => {
                c.lens.model = model;
                true
            }
            (Self::Camera(c), Setting::Radial(k)) => c.lens.set_radial(k),
            (Self::Camera(c), Setting::Gamma(gamma)) => {
                c.rendering.gamma = gamma;
                true
            }
            (Self::Camera(c), Setting::SampleFactor(factor)) => {
                c.rendering.sample_factor = factor;
                true
            }
            (Self::Camera(c), Setting::UseFog(on)) => {
                c.rendering.use_fog = on;
                true
            }
            (Self::PhysCamera(c), Setting::Radial(k)) => {
                c.lens.set_radial(k) && c.camera.set_lens(c.lens.lens()).is_some()
            }
            (Self::PhysCamera(c), Setting::Control(v)) => c.camera.set_control(v).is_some(),
            (Self::PhysCamera(c), Setting::Model(v)) => c.camera.set_model(v).is_some(),
            (Self::Depth(c) | Self::Normal(c) | Self::Segmentation(c), Setting::Radial(k)) => {
                c.lens.set_radial(k)
            }
            (Self::Depth(c), Setting::MaxDepth(depth)) => {
                c.max_depth = depth;
                true
            }
            _ => false,
        };
        let ok = taken && next.valid();
        if ok {
            *self = next;
        }
        ok
    }
}
