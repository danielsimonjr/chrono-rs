//! Exports of the camera sensors of `camera`: the intrinsic matrix and the
//! physics-based camera.
use super::{
    geometry::DATA,
    image::{replace, BYTES, FLOATS},
    sensors::decode_lens,
};
use crate::{
    camera::{
        despeckle, sensor_fov, PhysCamera, PhysControl, PhysFilters, PhysGains, PhysModel,
        PhysNoise, ScenePost,
    },
    image::{physical::Curve, unit16},
};
use std::cell::RefCell;

/// `GetCameraIntrinsicMatrix` of ChCameraSensor: the nine entries of K by
/// rows in the output buffer, or 0 for an invalid camera. `lens` is 0 for the
/// pinhole, 1 for the FOV and 2 for the radial lens with `k1`, `k2`, `k3`.
#[no_mangle]
pub extern "C" fn camera_intrinsics(
    lens: i32,
    k1: f64,
    k2: f64,
    k3: f64,
    width: u32,
    height: u32,
    fov: f32,
    compiled_quirks: bool,
) -> usize {
    let Some(k) = decode_lens(lens, [k1, k2, k3])
        .and_then(|lens| lens.intrinsic_matrix(width, height, fov, compiled_quirks))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(k.as_flattened().iter().map(|&v| f64::from(v)));
        data.len()
    })
}

/// The horizontal field of view in radians of a ChPhysCameraSensor with a
/// sensor width and a focal length in metres, or NaN when one is not positive.
#[no_mangle]
pub extern "C" fn camera_sensor_fov(sensor_width: f32, focal_length: f32) -> f32 {
    sensor_fov(sensor_width, focal_length).unwrap_or(f32::NAN)
}

/// `denoiseMain` of the Metal back-end, see [despeckle], on the RGBA floats
/// of the image input, in place. Returns the number of values in the image
/// output, 0 for an invalid image with the input unchanged.
#[no_mangle]
pub extern "C" fn camera_despeckle(width: usize, height: usize, compiled_quirks: bool) -> usize {
    FLOATS.with_borrow_mut(|rgba| {
        despeckle(width, height, rgba, compiled_quirks).map_or(0, |()| rgba.len())
    })
}

/// `cameraPost` of the Metal back-end, see [ScenePost], on the RGBA floats of
/// the image input, in place, with the seed in two halves. Returns the number
/// of values in the image output, 0 for invalid settings or an invalid image
/// with the input unchanged.
#[no_mangle]
pub extern "C" fn camera_scene_post(
    width: usize,
    height: usize,
    exposure: f32,
    vignette: f32,
    gamma: f32,
    noise: f32,
    seed_low: u32,
    seed_high: u32,
) -> usize {
    let post = ScenePost {
        exposure,
        vignette,
        gamma,
        noise,
    };
    let seed = u64::from(seed_high) << 32 | u64::from(seed_low);
    FLOATS
        .with_borrow_mut(|rgba| (post.apply(width, height, rgba, seed)).map_or(0, |()| rgba.len()))
}

thread_local! {
    static PHYS: RefCell<Option<PhysCamera>> = const { RefCell::new(None) };
}

/// The filter switches of the bits of [phys_camera_new].
pub(super) fn decode_filters(bits: u32) -> Option<PhysFilters> {
    let bit = |i: u32| bits & (1 << i) != 0;
    (bits < 32).then(|| PhysFilters {
        defocus: bit(0),
        vignetting: bit(1),
        aggregator: bit(2),
        noise: bit(3),
        response: bit(4),
    })
}

/// Make the ChPhysCameraSensor of `phys_camera_*` with the parameters of its
/// constructor, or keep the old one and return false. `filters` holds the
/// defocus, vignetting, aggregator, noise and response in bits 0 to 4.
#[no_mangle]
pub extern "C" fn phys_camera_new(
    width: u32,
    height: u32,
    lens: i32,
    k1: f64,
    k2: f64,
    k3: f64,
    filters: u32,
    motion_blur: bool,
    update_rate: f32,
) -> bool {
    let camera = decode_filters(filters)
        .zip(decode_lens(lens, [k1, k2, k3]))
        .and_then(|(f, lens)| PhysCamera::new(width, height, lens, f, motion_blur, update_rate));
    let Some(camera) = camera else { return false };
    PHYS.set(Some(camera));
    true
}

/// Select [PhysCamera::compiled_quirks]; false without a sensor.
#[no_mangle]
pub extern "C" fn phys_camera_quirks(compiled_quirks: bool) -> bool {
    PHYS.with_borrow_mut(|slot| {
        slot.as_mut()
            .map(|c| c.compiled_quirks = compiled_quirks)
            .is_some()
    })
}

/// `SetCtrlParameters`; false, with the sensor unchanged, for invalid values.
#[no_mangle]
pub extern "C" fn phys_camera_control(
    f_number: f32,
    exposure_time: f32,
    iso: f32,
    focal_length: f32,
    focus_distance: f32,
) -> bool {
    let control = PhysControl {
        f_number,
        exposure_time,
        iso,
        focal_length,
        focus_distance,
    };
    PHYS.with_borrow_mut(|slot| slot.as_mut().and_then(|c| c.set_control(control)).is_some())
}

/// The model of the 27 floats of [phys_camera_model].
pub(super) fn decode_model(v: &[f32], fpn_seed: u32) -> Option<PhysModel> {
    let v: &[f32; 27] = v.try_into().ok()?;
    let three = |i: usize| [v[i], v[i + 1], v[i + 2]];
    let curve = match v[10] {
        0. => Curve::Gamma(v[11]),
        1. => Curve::Sigmoid,
        2. => Curve::Linear,
        _ => return None,
    };
    Some(PhysModel {
        sensor_width: v[0],
        pixel_size: v[1],
        max_scene_light: v[2],
        efficiencies: three(3),
        gains: PhysGains {
            defocus_gain: v[6],
            defocus_bias: v[7],
            vignetting_gain: v[8],
            aggregator_gain: v[9],
            curve,
            response_gains: three(12),
            response_biases: three(15),
        },
        noise: PhysNoise {
            dark_currents: three(18),
            gains: three(21),
            read_noise: three(24),
            fpn_seed,
        },
    })
}

/// `SetModelParameters` from the 27 floats of the image input: sensor width,
/// pixel size, light, three efficiencies, defocus gain and bias, vignetting
/// gain, aggregator gain, curve (0 gamma, 1 sigmoid, 2 linear), gamma, three
/// response gains, three biases, three dark currents, three noise gains and
/// three read noises. False, with the sensor unchanged, for invalid values.
#[no_mangle]
pub extern "C" fn phys_camera_model(fpn_seed: u32) -> bool {
    let Some(model) = FLOATS.with_borrow(|v| decode_model(v, fpn_seed)) else {
        return false;
    };
    PHYS.with_borrow_mut(|slot| slot.as_mut().and_then(|c| c.set_model(model)).is_some())
}

/// The state of the sensor in the output buffer: field of view, collection
/// window, lag, filter count, noise seed, the documented and the compiled
/// intrinsic matrix (9 each), and the 36 parameters that its filters hold
/// (defocus 6, vignetting 3, aggregator 8, noise 10, response 9; zero for an
/// absent filter). 0 without a sensor.
#[no_mangle]
pub extern "C" fn phys_camera_state() -> usize {
    let Some(camera) = PHYS.with_borrow(|slot| *slot) else {
        return 0;
    };
    let (Some(documented), Some(compiled)) = (
        camera.intrinsic_matrix(false),
        camera.intrinsic_matrix(true),
    ) else {
        return 0;
    };
    let noise = camera.filters().noise;
    let seed = if noise {
        f64::from(camera.noise_seed())
    } else {
        0.
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([camera.fov(), camera.collection_window(), camera.lag()].map(f64::from));
        data.extend([camera.filter_count() as f64, seed]);
        data.extend(
            documented
                .as_flattened()
                .iter()
                .chain(compiled.as_flattened())
                .map(|&v| f64::from(v)),
        );
        data.extend(camera.filter_parameters().into_iter().map(f64::from));
        data.len()
    })
}

/// The image before the last filter from the RGBD floats of the image input,
/// as floats in the image output; or, with `rgba16`, the RGBA16 image as
/// little-endian bytes in the byte output. Returns the number of values, 0
/// for a frame of another size or without a sensor.
#[no_mangle]
pub extern "C" fn phys_camera_develop(seed: u32, rgba16: bool) -> usize {
    let Some(camera) = PHYS.with_borrow(|slot| *slot) else {
        return 0;
    };
    let image = FLOATS.with_borrow(|rgbd| camera.develop(rgbd, seed));
    if !rgba16 {
        return replace(&FLOATS, image);
    }
    let bytes = image.map(|image| {
        image
            .iter()
            .flat_map(|&v| unit16(v).to_le_bytes())
            .collect()
    });
    replace(&BYTES, bytes) / 2
}
