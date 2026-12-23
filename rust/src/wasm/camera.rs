//! Exports of the camera sensors of `camera`: the intrinsic matrix.
use super::{geometry::DATA, sensors::decode_lens};
use crate::camera::sensor_fov;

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
