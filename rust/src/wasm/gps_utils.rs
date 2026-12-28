//! The six conversions of ChGPSUtils (crate::sensor) for JavaScript.

use super::geometry::DATA;
use crate::math::Vec3;
use crate::sensor;

/// `kind` 0 Cartesian2GPS, 1 GPS2Cartesian, 2 Cartesian2ENU, 3 ENU2Cartesian,
/// 4 ENU2GPS, 5 GPS2ENU of (x, y, z) with the reference (rx, ry, rz): longitude
/// and latitude in degrees, lengths in metres. `compiled_quirks` 1 selects the
/// historical raw longitude difference, single wrap and extra GPS/ENU basis change
/// ([sensor::convert_gps]). Writes the result in the data buffer and returns
/// 3, or 0 for another kind, another flag or a value that is not finite.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn gps_utils_convert(
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    rx: f64,
    ry: f64,
    rz: f64,
    compiled_quirks: u32,
) -> usize {
    if compiled_quirks > 1 {
        return 0;
    }
    let Some(out) = sensor::convert_gps(
        kind,
        Vec3::new(x, y, z),
        Vec3::new(rx, ry, rz),
        compiled_quirks == 1,
    ) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([out.x, out.y, out.z]);
    });
    3
}
