//! The six conversions of ChGPSUtils (crate::sensor) for JavaScript.

use super::geometry::DATA;
use crate::math::Vec3;
use crate::sensor;

/// `kind` 0 Cartesian2GPS, 1 GPS2Cartesian, 2 Cartesian2ENU, 3 ENU2Cartesian,
/// 4 ENU2GPS, 5 GPS2ENU of (x, y, z) with the reference (rx, ry, rz): longitude
/// and latitude in degrees, lengths in metres. Writes the result in the data
/// buffer and returns 3, or 0 for another kind or a value that is not finite.
#[no_mangle]
pub extern "C" fn gps_utils_convert(
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    rx: f64,
    ry: f64,
    rz: f64,
) -> usize {
    let functions: [fn(Vec3, Vec3) -> Vec3; 6] = [
        sensor::cartesian_to_gps,
        sensor::gps_to_cartesian,
        sensor::cartesian_to_enu,
        sensor::enu_to_cartesian,
        sensor::enu_to_gps,
        sensor::gps_to_enu,
    ];
    let Some(f) = functions.get(kind as usize) else {
        return 0;
    };
    if ![x, y, z, rx, ry, rz].iter().all(|v| v.is_finite()) {
        return 0;
    }
    let out = f(Vec3::new(x, y, z), Vec3::new(rx, ry, rz));
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([out.x, out.y, out.z]);
    });
    3
}
