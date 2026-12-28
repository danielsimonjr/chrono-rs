//! Ideal, instantaneous readings following ChGPSSensor and ChIMUSensor.
//! GPS triples contain longitude (degrees), latitude (degrees), altitude (m).
//! Local Cartesian coordinates are in metres. Like ChGPSUtils, this spherical
//! approximation is for local motion away from the poles.

pub mod access;
pub mod base;
pub mod convert;
pub mod dynamic;
mod formulas;
pub mod fsi_render;
pub mod graph;
pub mod json;
pub mod kdtree;
pub mod manager;
pub mod noise_model;
pub mod ray;
pub mod save;
pub mod scan;
pub mod utils;
pub mod volume;
pub mod window;

use crate::math::{Frame, Vec3};
use crate::physics::Body;

pub use access::{FrameMeta, LagQueue, RadarCluster, SensorFrame};
pub use base::{BufferKind, Filter, FilterKind, Sensor};
pub use dynamic::{DynamicSensor, DynamicsManager};
pub use formulas::Formulas;
pub use fsi_render::{FsiSphRenderOptions, FsiSphRenderSource, SpriteShape};
pub use graph::{GraphError, SensorClass};
pub use manager::{AddError, ManagedSensor, RenderedSensor, RngUsage, SensorManager};
pub use noise_model::{Minstd, NoiseModel};
pub use ray::{RaySettings, Setting};
pub use window::{CloudKind, CloudWindow};

/// CH_RAD_S_TO_RPM.
pub(crate) const RAD_S_TO_RPM: f64 = 60. / std::f64::consts::TAU;

pub const EARTH_RADIUS: f64 = 6_371_000.0;

fn wrap_longitude(degrees: f64) -> f64 {
    let degrees = degrees % 360.0;
    if degrees > 180.0 {
        degrees - 360.0
    } else if degrees < -180.0 {
        degrees + 360.0
    } else {
        degrees
    }
}

/// The single turn that ChGPSUtils.cpp:25-29 adds or subtracts.
fn wrap_longitude_once(degrees: f64) -> f64 {
    if degrees < -180.0 {
        degrees + 360.0
    } else if degrees > 180.0 {
        degrees - 360.0
    } else {
        degrees
    }
}

/// Cartesian2GPS of ChGPSUtils: Cartesian (x east, y north, z up, m) to
/// longitude, latitude (degrees) and altitude (m) on a sphere of
/// [EARTH_RADIUS] around `reference`. The longitude is wrapped into
/// [-180, 180].
pub fn cartesian_to_gps(coords: Vec3, reference: Vec3) -> Vec3 {
    cartesian_to_gps_with(coords, reference, false)
}

/// [cartesian_to_gps]; with `compiled_quirks` the longitude moves by one
/// turn at most, as the C++ does, and can stay outside [-180, 180].
pub fn cartesian_to_gps_with(coords: Vec3, reference: Vec3, compiled_quirks: bool) -> Vec3 {
    let lat = reference.y + (coords.y / EARTH_RADIUS).to_degrees();
    let lon = reference.x + (coords.x / (EARTH_RADIUS * lat.to_radians().cos())).to_degrees();
    let lon = if compiled_quirks {
        wrap_longitude_once(lon)
    } else {
        wrap_longitude(lon)
    };
    Vec3::new(lon, lat, reference.z + coords.z)
}

/// GPS2Cartesian of ChGPSUtils, the inverse of [cartesian_to_gps]. Uses the
/// shortest longitude difference, including across the antimeridian.
pub fn gps_to_cartesian(coords: Vec3, reference: Vec3) -> Vec3 {
    gps_to_cartesian_with(coords, reference, false)
}

/// [gps_to_cartesian]; with `compiled_quirks` the raw longitude difference
/// of ChGPSUtils.cpp:38, which is a turn too long across the antimeridian.
pub fn gps_to_cartesian_with(coords: Vec3, reference: Vec3, compiled_quirks: bool) -> Vec3 {
    let longitude_delta = if compiled_quirks {
        coords.x - reference.x
    } else {
        wrap_longitude(coords.x - reference.x)
    };
    Vec3::new(
        longitude_delta.to_radians() * (EARTH_RADIUS * coords.y.to_radians().cos()),
        (coords.y - reference.y).to_radians() * EARTH_RADIUS,
        coords.z - reference.z,
    )
}

/// The six conversions of ChGPSUtils by number: 0 Cartesian2GPS,
/// 1 GPS2Cartesian, 2 Cartesian2ENU, 3 ENU2Cartesian, 4 ENU2GPS, 5 GPS2ENU.
/// `None` for another number or an input that is not finite.
pub fn convert_gps(
    kind: u32,
    coords: Vec3,
    reference: Vec3,
    compiled_quirks: bool,
) -> Option<Vec3> {
    let finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
    if !finite(coords) || !finite(reference) {
        return None;
    }
    let q = compiled_quirks;
    Some(match kind {
        0 => cartesian_to_gps_with(coords, reference, q),
        1 => gps_to_cartesian_with(coords, reference, q),
        2 => cartesian_to_enu(coords, reference),
        3 => enu_to_cartesian(coords, reference),
        4 if !q => enu_to_gps(coords, reference),
        5 if !q => gps_to_enu(coords, reference),
        // Before #605 the compiled GPS routes also applied the standalone basis change.
        4 => cartesian_to_gps_with(enu_to_cartesian(coords, reference), reference, q),
        5 => cartesian_to_enu(gps_to_cartesian_with(coords, reference, q), reference),
        _ => return None,
    })
}

// ChGPSUtils uses the reference triple as both the numeric origin and the
// longitude/latitude defining the local east, north and up axes.
fn enu_axes(reference: Vec3) -> (Vec3, Vec3, Vec3) {
    let (slon, clon) = reference.x.to_radians().sin_cos();
    let (slat, clat) = reference.y.to_radians().sin_cos();
    (
        Vec3::new(-slon, clon, 0.),
        Vec3::new(-slat * clon, -slat * slon, clat),
        Vec3::new(clat * clon, clat * slon, slat),
    )
}

/// Chrono's Cartesian2ENU transform using the reference triple as the origin.
pub fn cartesian_to_enu(coords: Vec3, reference: Vec3) -> Vec3 {
    let (east, north, up) = enu_axes(reference);
    let d = coords - reference;
    Vec3::new(east.dot(d), north.dot(d), up.dot(d))
}

pub fn enu_to_cartesian(coords: Vec3, reference: Vec3) -> Vec3 {
    let (east, north, up) = enu_axes(reference);
    reference + coords.x * east + coords.y * north + coords.z * up
}

pub fn gps_to_enu(coords: Vec3, reference: Vec3) -> Vec3 {
    gps_to_cartesian(coords, reference)
}

pub fn enu_to_gps(coords: Vec3, reference: Vec3) -> Vec3 {
    cartesian_to_gps(coords, reference)
}

/// GPS position at a body-local antenna offset.
pub fn gps(body: &Body, offset: Vec3, reference: Vec3) -> Vec3 {
    cartesian_to_gps(body.position + body.orientation.rotate(offset), reference)
}

/// Angular velocity in the body's local axes in rad/s.
pub fn gyroscope(body: &Body) -> Vec3 {
    body.orientation.conjugate().rotate(body.angular_velocity)
}

/// Single keyframe following ChAccelerometerSensor::PushKeyFrame (m/s²).
/// Offset is body-local. Supply center acceleration, angular acceleration
/// and gravity in world axes. Returns specific force in body axes for an aligned mount.
pub fn accelerometer(
    body: &Body,
    offset: Vec3,
    acceleration: Vec3,
    angular_acceleration: Vec3,
    gravity: Vec3,
) -> Vec3 {
    let point = point_acceleration(body, offset, acceleration, angular_acceleration);
    body.orientation.conjugate().rotate(point - gravity)
}

fn point_acceleration(
    body: &Body,
    offset: Vec3,
    acceleration: Vec3,
    angular_acceleration: Vec3,
) -> Vec3 {
    let r = body.orientation.rotate(offset);
    let w = body.angular_velocity;
    acceleration + angular_acceleration.cross(r) + w.cross(w.cross(r))
}

/// ChFilterMagnetometerUpdate dipole model in gauss, at a world-space sensor pose.
pub fn magnetometer(pose: Frame, reference: Vec3) -> Vec3 {
    let position = cartesian_to_gps(pose.position, reference);
    pose.rotation
        .conjugate()
        .rotate(magnetic_field(position, false))
}

/// East, north and vertical dipole components in gauss at a GPS position.
/// Projecting the pole directly avoids an undefined azimuth at the poles.
pub(crate) fn magnetic_field(position: Vec3, compiled_quirks: bool) -> Vec3 {
    let (theta_0, phi_0, b_0) = (80.65_f64.to_radians(), (-72.68_f64).to_radians(), 0.305);
    let q = EARTH_RADIUS / (EARTH_RADIUS + position.z);
    if !compiled_quirks {
        let (east, north, up) = enu_axes(position);
        let pole = Vec3::new(
            theta_0.cos() * phi_0.cos(),
            theta_0.cos() * phi_0.sin(),
            theta_0.sin(),
        );
        return (b_0 * (q * q * q)).abs()
            * Vec3::new(east.dot(pole), north.dot(pole), -2. * up.dot(pole));
    }
    // Preserve the 47d2a9b0d1 polar-angle formula and its singularity for archived traces.
    let phi = position.x.to_radians();
    let theta = position.y.to_radians();
    let cos_theta_m =
        theta.cos() * theta_0.cos() + theta.sin() * theta_0.sin() * (phi - phi_0).cos();
    let sin_theta_m = cos_theta_m.acos().sin();
    let b_abs = (b_0 * (q * q * q) * (1. + 3. * cos_theta_m * cos_theta_m).sqrt()).abs();
    let alpha = (2. * cos_theta_m).atan2(sin_theta_m);
    let bearing = if cos_theta_m > theta_0.sin() {
        (phi - phi_0).sin()
    } else {
        (phi - phi_0).cos()
    };
    let ratio = bearing * (theta_0.cos() / sin_theta_m);
    let beta = ratio.asin();
    let h = b_abs * alpha.cos();
    Vec3::new(h * beta.cos(), h * beta.sin(), b_abs * alpha.sin())
}

/// Local rotational speeds in rpm, following ChFilterTachometerUpdate.
pub fn tachometer(body: &Body) -> Vec3 {
    gyroscope(body) * RAD_S_TO_RPM
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use core::f64::consts::FRAC_PI_2;

    fn near(actual: Vec3, expected: Vec3) {
        let d = actual - expected;
        assert!(
            d.x.abs() < 1e-9 && d.y.abs() < 1e-9 && d.z.abs() < 1e-9,
            "{actual:?} != {expected:?}"
        );
    }

    #[test]
    fn gps_conversion() {
        // Original cases and per-component tolerance from utest_SEN_gps.cpp.
        for v in [0., -100., 100.] {
            let original = Vec3::new(v, v, v);
            let mut point = original;
            for reference in [
                Vec3::ZERO,
                Vec3::new(-75., 70., 500.),
                Vec3::new(20., -60., -200.),
            ] {
                point = gps_to_cartesian(cartesian_to_gps(point, reference), reference);
                near(point, original);
                near(
                    enu_to_cartesian(cartesian_to_enu(original, reference), reference),
                    original,
                );
            }
        }
    }

    #[test]
    fn antenna_crosses_antimeridian() {
        let mut body = Body::new(1., Vec3::Z).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Z, -FRAC_PI_2);
        let reference = Vec3::new(179., 0., 42.);
        let offset = Vec3::Y * (2_f64.to_radians() * EARTH_RADIUS);
        let reading = gps(&body, offset, reference);
        near(reading, Vec3::new(-179., 0., 43.));
        near(
            gps_to_cartesian(reading, reference),
            Vec3::X * offset.y + Vec3::Z,
        );
    }

    #[test]
    fn rotating_body_readings() {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        let gravity = -9.81 * Vec3::Z;
        near(
            accelerometer(&body, Vec3::ZERO, gravity, Vec3::ZERO, gravity),
            Vec3::ZERO,
        );
        body.orientation = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        body.angular_velocity = 2. * Vec3::Z;
        near(gyroscope(&body), 2. * Vec3::Y);
        near(
            accelerometer(&body, Vec3::X, Vec3::ZERO, Vec3::Z, gravity),
            Vec3::new(-4., 9.81, -1.),
        );
    }

    #[test]
    fn magnetic_field_scales_with_inverse_cube_of_radius() {
        let reference = Vec3::new(17.32, 0., 0.);
        let pole = 80.65_f64.to_radians();
        let field = 0.305 * Vec3::new(-pole.cos(), pole.sin(), 0.);
        near(magnetometer(Frame::IDENTITY, reference), field);
        let elevated = Frame::new(
            EARTH_RADIUS * Vec3::Z,
            Quat::from_axis_angle(Vec3::Z, FRAC_PI_2),
        );
        near(
            magnetometer(elevated, reference),
            Vec3::new(field.y, -field.x, 0.) / 8.,
        );
    }
}
