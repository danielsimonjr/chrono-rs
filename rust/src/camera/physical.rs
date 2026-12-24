//! `ChPhysCameraSensor`: the control and model parameters of a physics-based
//! camera and the chain of its filters, defocus, vignetting, aggregation of
//! the light, noise and response, on the OptiX path (phys_cam_ops.cu). The
//! filters are the ones of [crate::image::physical]; this module derives their
//! parameters as the sensor does and applies them in its order.
use super::{lens::sensor_fov, Lens};
use crate::{
    image::{
        physical::{vignette, Curve, Defocus, Electrons, Exposure, Response},
        pixels, rgba16,
    },
    lidar::MAX_RAYS,
};

/// The filters that a sensor applies, the switches of the constructor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PhysFilters {
    pub defocus: bool,
    pub vignetting: bool,
    /// The aggregation of the light over the exposure, in electrons.
    pub aggregator: bool,
    pub noise: bool,
    /// The response curve from electrons to digital values (`use_expsr_to_dv`).
    pub response: bool,
}

/// `SetCtrlParameters`: what a photographer sets.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysControl {
    /// Focal length over the aperture diameter.
    pub f_number: f32,
    /// Seconds.
    pub exposure_time: f32,
    pub iso: f32,
    /// Metres.
    pub focal_length: f32,
    /// Metres, more than the focal length.
    pub focus_distance: f32,
}

impl Default for PhysControl {
    /// The values of the constructor.
    fn default() -> Self {
        Self {
            f_number: 1.6,
            exposure_time: 0.512,
            iso: 100.,
            focal_length: 0.012,
            focus_distance: 3.,
        }
    }
}

/// `PhysCameraGainParams`. The response curve holds the gamma of
/// `expsr2dv_gamma` for `crf_type` 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysGains {
    pub defocus_gain: f32,
    pub defocus_bias: f32,
    pub vignetting_gain: f32,
    pub aggregator_gain: f32,
    pub curve: Curve,
    pub response_gains: [f32; 3],
    pub response_biases: [f32; 3],
}

/// `PhysCameraNoiseParams`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysNoise {
    /// Electrons per second.
    pub dark_currents: [f32; 3],
    pub gains: [f32; 3],
    /// Standard deviation of the read noise in electrons.
    pub read_noise: [f32; 3],
    pub fpn_seed: u32,
}

/// `SetModelParameters`: what the camera is made of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysModel {
    /// Width of the image sensor in metres.
    pub sensor_width: f32,
    /// Side of a pixel in metres.
    pub pixel_size: f32,
    /// The light that a value of 1 stands for.
    pub max_scene_light: f32,
    /// Quantum efficiency of the red, green and blue channel.
    pub efficiencies: [f32; 3],
    pub gains: PhysGains,
    pub noise: PhysNoise,
}

/// The FPN seed of the constructor (ChPhysCameraSensor.cpp:115).
const CONSTRUCTOR_SEED: u32 = 1234;

impl Default for PhysModel {
    /// The values of the constructor (ChPhysCameraSensor.cpp:68-115).
    fn default() -> Self {
        Self {
            sensor_width: 0.013,
            pixel_size: 5.86e-6,
            max_scene_light: 250.,
            efficiencies: [1.; 3],
            gains: PhysGains {
                defocus_gain: 4.,
                defocus_bias: 0.,
                vignetting_gain: 2.,
                aggregator_gain: 1e7,
                curve: Curve::Linear,
                response_gains: [1.; 3],
                response_biases: [0.; 3],
            },
            noise: PhysNoise {
                dark_currents: [1.; 3],
                gains: [0.1; 3],
                read_noise: [0.; 3],
                fpn_seed: CONSTRUCTOR_SEED,
            },
        }
    }
}

/// A `ChPhysCameraSensor` without its rays: [crate::rays::ColorCamera] with
/// `gamma` 1 renders its input. All values are f32 as in the C++.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysCamera {
    width: u32,
    height: u32,
    lens: Lens,
    filters: PhysFilters,
    motion_blur: bool,
    update_rate: f32,
    control: PhysControl,
    model: PhysModel,
    fov: f32,
    /// `SetModelParameters` stores the FPN seed of its noise parameters but
    /// does not hand it to the noise filter (ChPhysCameraSensor.cpp:284-327),
    /// which keeps the seed 1234 of the constructor. The documented default
    /// gives the noise filter the seed of the parameters; `true` keeps 1234.
    /// It also selects [Defocus::compiled_quirks] and
    /// [Electrons::compiled_quirks].
    pub compiled_quirks: bool,
}

impl PhysCamera {
    /// A sensor with the parameters of the constructor. `update_rate` in Hz;
    /// with `motion_blur` the collection window is the exposure time. `None`
    /// for an empty image, more than 2^21 pixels, a rate that is not positive
    /// or a lens that the field of view of the default optics cannot use.
    pub fn new(
        width: u32,
        height: u32,
        lens: Lens,
        filters: PhysFilters,
        motion_blur: bool,
        update_rate: f32,
    ) -> Option<Self> {
        let count = usize::try_from(width)
            .ok()?
            .checked_mul(usize::try_from(height).ok()?)?;
        let valid = (1..=MAX_RAYS).contains(&count) && update_rate > 0. && update_rate.is_finite();
        if !valid {
            return None;
        }
        let (control, model) = (PhysControl::default(), PhysModel::default());
        let camera = Self {
            width,
            height,
            lens,
            filters,
            motion_blur,
            update_rate,
            control,
            model,
            fov: sensor_fov(model.sensor_width, control.focal_length)?,
            compiled_quirks: false,
        };
        camera.intrinsic_matrix(false)?;
        Some(camera)
    }

    /// `SetCtrlParameters`. The field of view follows the focal length. `None`,
    /// with the sensor unchanged, for a value that is not positive and finite,
    /// a negative ISO or a focus distance not beyond the focal length.
    pub fn set_control(&mut self, control: PhysControl) -> Option<()> {
        let c = control;
        let positive = [c.f_number, c.exposure_time, c.focal_length];
        let valid = positive.iter().all(|v| *v > 0. && v.is_finite())
            && (0.0..f32::INFINITY).contains(&c.iso)
            && c.focus_distance > c.focal_length
            && c.focus_distance.is_finite();
        if !valid {
            return None;
        }
        self.update(control, self.model)
    }

    /// `SetModelParameters`. The field of view follows the sensor width. `None`,
    /// with the sensor unchanged, for a size that is not positive and finite,
    /// a negative light, efficiency, dark current, noise gain or read noise,
    /// or a gain, bias or gamma that is not finite. The C++ accepts any
    /// `crf_type` here and throws when it renders with one above 2.
    pub fn set_model(&mut self, model: PhysModel) -> Option<()> {
        let (m, g, n) = (model, model.gains, model.noise);
        let positive = |v: &f32| *v > 0. && v.is_finite();
        let nonnegative = |v: &f32| (0.0..f32::INFINITY).contains(v);
        let gamma = match g.curve {
            Curve::Gamma(gamma) => gamma,
            _ => 1.,
        };
        let finite = [
            g.defocus_gain,
            g.defocus_bias,
            g.vignetting_gain,
            g.aggregator_gain,
            gamma,
        ];
        let valid = [m.sensor_width, m.pixel_size].iter().all(positive)
            && nonnegative(&m.max_scene_light)
            && m.efficiencies.iter().all(nonnegative)
            && finite
                .iter()
                .chain(&g.response_gains)
                .chain(&g.response_biases)
                .all(|v| v.is_finite())
            && [n.dark_currents, n.gains, n.read_noise]
                .as_flattened()
                .iter()
                .all(nonnegative);
        if !valid {
            return None;
        }
        self.update(self.control, model)
    }

    /// Replace the lens, for `SetRadialLensParameters`. `None`, with the
    /// sensor unchanged, for a lens that the field of view cannot use.
    pub fn set_lens(&mut self, lens: Lens) -> Option<()> {
        let next = Self { lens, ..*self };
        next.intrinsic_matrix(false)?;
        *self = next;
        Some(())
    }

    // Recompute the field of view and keep the old state when the lens cannot
    // use it.
    fn update(&mut self, control: PhysControl, model: PhysModel) -> Option<()> {
        let mut next = Self {
            control,
            model,
            fov: sensor_fov(model.sensor_width, control.focal_length)?,
            ..*self
        };
        next.intrinsic_matrix(false)?;
        next.compiled_quirks = self.compiled_quirks;
        *self = next;
        Some(())
    }

    pub fn control(&self) -> PhysControl {
        self.control
    }

    pub fn model(&self) -> PhysModel {
        self.model
    }

    pub fn filters(&self) -> PhysFilters {
        self.filters
    }

    /// Width and height of the image in pixels.
    pub fn size(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    /// `GetLensModelType` and `GetCameraDistortionCoefficients`: the lens
    /// with its radial coefficients.
    pub fn lens(&self) -> Lens {
        self.lens
    }

    /// `GetHFOV`: `2 atan(sensor_width / (2 focal_length))` in radians.
    pub fn fov(&self) -> f32 {
        self.fov
    }

    /// The collection window in seconds: the exposure time with motion blur.
    pub fn collection_window(&self) -> f32 {
        if self.motion_blur {
            self.control.exposure_time
        } else {
            0.
        }
    }

    /// The lag in seconds, one update period.
    pub fn lag(&self) -> f32 {
        1. / self.update_rate
    }

    /// The filters of the C++ list: the first one makes an image of the
    /// rendered buffer (the blur or a copy), the last one makes RGBA16.
    pub fn filter_count(&self) -> usize {
        let f = self.filters;
        2 + [f.vignetting, f.aggregator, f.noise, f.response]
            .iter()
            .filter(|on| **on)
            .count()
    }

    /// The seed of the noise filter, see [Self::compiled_quirks].
    pub fn noise_seed(&self) -> u32 {
        if self.compiled_quirks {
            CONSTRUCTOR_SEED
        } else {
            self.model.noise.fpn_seed
        }
    }

    /// `GetCameraIntrinsicMatrix`, see [Lens::intrinsic_matrix].
    pub fn intrinsic_matrix(&self, compiled_quirks: bool) -> Option<[[f32; 3]; 3]> {
        self.lens
            .intrinsic_matrix(self.width, self.height, self.fov, compiled_quirks)
    }

    /// The parameters of the defocus filter.
    pub fn defocus(&self) -> Defocus {
        let (c, m) = (self.control, self.model);
        Defocus {
            focal_length: c.focal_length,
            focus_distance: c.focus_distance,
            f_number: c.f_number,
            pixel_size: m.pixel_size,
            gain: m.gains.defocus_gain,
            bias: m.gains.defocus_bias,
            compiled_quirks: self.compiled_quirks,
        }
    }

    /// The parameters of the aggregator.
    pub fn exposure(&self) -> Exposure {
        let (c, m) = (self.control, self.model);
        Exposure {
            f_number: c.f_number,
            time: c.exposure_time,
            pixel_size: m.pixel_size,
            light: m.max_scene_light,
            efficiencies: m.efficiencies,
            gain: m.gains.aggregator_gain,
        }
    }

    /// The parameters of the noise filter.
    pub fn electrons(&self) -> Electrons {
        let n = self.model.noise;
        Electrons {
            time: self.control.exposure_time,
            dark_currents: n.dark_currents,
            gains: n.gains,
            read_noise: n.read_noise,
            compiled_quirks: self.compiled_quirks,
        }
    }

    /// The parameters of the response filter.
    pub fn response(&self) -> Response {
        let g = self.model.gains;
        Response {
            curve: g.curve,
            iso: self.control.iso,
            gains: g.response_gains,
            biases: g.response_biases,
        }
    }

    /// The 36 parameters that the filters hold, zero for an absent filter:
    /// defocus (focal length, focus distance, f-number, pixel size, gain, bias),
    /// vignetting (focal length, sensor width, gain), aggregator (f-number,
    /// time, pixel size, light, three efficiencies, gain), noise (time, three
    /// dark currents, three gains, three read noises) and response (ISO, three
    /// gains, three biases, gamma, curve 0 gamma, 1 sigmoid or 2 linear; the
    /// gamma is 1 for the two others).
    pub fn filter_parameters(&self) -> Vec<f32> {
        let f = self.filters;
        let (c, m) = (self.control, self.model);
        let (d, e, n, r) = (
            self.defocus(),
            self.exposure(),
            self.electrons(),
            self.response(),
        );
        let (gamma, curve) = match r.curve {
            Curve::Gamma(g) => (g, 0.),
            Curve::Sigmoid => (1., 1.),
            Curve::Linear => (1., 2.),
        };
        let groups: [(bool, &[f32]); 5] = [
            (
                f.defocus,
                &[
                    d.focal_length,
                    d.focus_distance,
                    d.f_number,
                    d.pixel_size,
                    d.gain,
                    d.bias,
                ],
            ),
            (
                f.vignetting,
                &[c.focal_length, m.sensor_width, m.gains.vignetting_gain],
            ),
            (
                f.aggregator,
                &[
                    e.f_number,
                    e.time,
                    e.pixel_size,
                    e.light,
                    e.efficiencies[0],
                    e.efficiencies[1],
                    e.efficiencies[2],
                    e.gain,
                ],
            ),
            (
                f.noise,
                &[
                    n.time,
                    n.dark_currents[0],
                    n.dark_currents[1],
                    n.dark_currents[2],
                    n.gains[0],
                    n.gains[1],
                    n.gains[2],
                    n.read_noise[0],
                    n.read_noise[1],
                    n.read_noise[2],
                ],
            ),
            (
                f.response,
                &[
                    r.iso,
                    r.gains[0],
                    r.gains[1],
                    r.gains[2],
                    r.biases[0],
                    r.biases[1],
                    r.biases[2],
                    gamma,
                    curve,
                ],
            ),
        ];
        groups
            .iter()
            .flat_map(|(on, values)| values.iter().map(move |&v| if *on { v } else { 0. }))
            .collect()
    }

    /// The image before the last filter: RGBA floats from an RGBD render with
    /// the distance in metres in the fourth channel. Without the blur the
    /// fourth channel becomes 1, as `cuda_image_RGBDhalf4_to_Half4` does. The
    /// noise draws from the portable generator with `seed`; pass a new seed
    /// for each frame, starting from [Self::noise_seed]. The GPU stores half
    /// floats between the filters, this chain f32. `None` for an image of
    /// another size.
    pub fn develop(&self, rgbd: &[f32], seed: u32) -> Option<Vec<f32>> {
        let (w, h) = (self.width as usize, self.height as usize);
        if pixels(rgbd.len(), 4)? != w * h {
            return None;
        }
        let f = self.filters;
        let mut image = if f.defocus {
            self.defocus().apply(rgbd, w, h)?
        } else {
            let mut copy = rgbd.to_vec();
            copy.as_chunks_mut::<4>()
                .0
                .iter_mut()
                .for_each(|p| p[3] = 1.);
            copy
        };
        let c = self.control;
        if f.vignetting {
            let m = self.model;
            vignette(
                &mut image,
                w,
                h,
                c.focal_length,
                m.sensor_width,
                m.gains.vignetting_gain,
            )?;
        }
        if f.aggregator {
            self.exposure().apply(&mut image)?;
        }
        if f.noise {
            self.electrons().apply(&mut image, seed)?;
        }
        if f.response {
            self.response().apply(&mut image)?;
        }
        Some(image)
    }

    /// The RGBA16 image of the sensor, see [Self::develop] and [rgba16].
    pub fn capture(&self, rgbd: &[f32], seed: u32) -> Option<Vec<u16>> {
        rgba16(&self.develop(rgbd, seed)?)
    }
}
