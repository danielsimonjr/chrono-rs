//! SynGPSTools and GPScoord: GPS waypoints in degrees to Cartesian points in
//! metres (x east, y north) on an equirectangular projection about an
//! origin, with the height of a terrain added, and Bezier paths through them.
//!
//! Longitude follows the shortest arc. Altitude does not affect terrain
//! projection or closure. The spline compares its endpoints in metres.
//! [GpsTools::with_compiled_quirks] selects the historical C++ projection
//! and open spline construction for replaying older routes.
use crate::curve::BezierCurve;
use crate::math::Vec3;

/// The Earth radius of SynGPSTools without Chrono::Sensor, in metres.
pub const EARTH_RADIUS: f64 = 6371000.0;
const DEG_TO_RAD: f64 = std::f64::consts::PI / 180.0;

/// GPScoord: latitude and longitude in degrees, altitude in metres.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GpsCoord {
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
}

impl GpsCoord {
    pub fn new(lat: f64, lon: f64, alt: f64) -> Self {
        Self { lat, lon, alt }
    }

    /// GPScoord::lat_rad: the latitude in radians.
    pub fn lat_rad(&self) -> f64 {
        self.lat * DEG_TO_RAD
    }

    /// GPScoord::lon_rad: the longitude in radians.
    pub fn lon_rad(&self) -> f64 {
        self.lon * DEG_TO_RAD
    }

    fn is_finite(&self) -> bool {
        self.lat.is_finite() && self.lon.is_finite() && self.alt.is_finite()
    }
}

/// SynGPSTools. The terrain is a height function of a point in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GpsTools {
    origin: GpsCoord,
    lat_origin: f64,
    lon_origin: f64,
    cos_origin: f64,
    compiled_quirks: bool,
}

impl GpsTools {
    /// `None` for a non-finite origin.
    pub fn new(origin: GpsCoord) -> Option<Self> {
        if !origin.is_finite() {
            return None;
        }
        let lat_origin = origin.lat_rad();
        Some(Self {
            origin,
            lat_origin,
            lon_origin: origin.lon_rad(),
            cos_origin: lat_origin.cos(),
            compiled_quirks: false,
        })
    }

    /// Select the C++ behavior before the SynChrono route corrections.
    pub fn with_compiled_quirks(mut self, enabled: bool) -> Self {
        self.compiled_quirks = enabled;
        self
    }

    pub fn origin(&self) -> GpsCoord {
        self.origin
    }

    /// To3DCartesian: z is the terrain height at (x, y, 0) plus `height`.
    pub fn to_cartesian(
        &self,
        gps: GpsCoord,
        height: f64,
        terrain: &dyn Fn(Vec3) -> f64,
    ) -> Option<Vec3> {
        if !gps.is_finite() || !height.is_finite() {
            return None;
        }
        let mut delta = gps.lon_rad() - self.lon_origin;
        if !self.compiled_quirks {
            use std::f64::consts::{PI, TAU};
            delta %= TAU;
            let degrees = (gps.lon - self.origin.lon) % 360.0;
            if degrees.abs() == 180.0 {
                delta = PI.copysign(degrees);
            } else if delta > PI {
                delta -= TAU;
            } else if delta < -PI {
                delta += TAU;
            }
        }
        let x = EARTH_RADIUS * delta * self.cos_origin;
        let y = EARTH_RADIUS * (gps.lat_rad() - self.lat_origin);
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let z = terrain(Vec3::new(x, y, 0.)) + height;
        let p = Vec3::new(x, y, z);
        p.is_finite().then_some(p)
    }

    /// Open paths require two points. Closed splines require three knots
    /// before the closing point. Endpoints within 1 mm count as coincident.
    pub fn curve_from_gps(
        &self,
        points: &[GpsCoord],
        vertical_offset: f64,
        closed: bool,
        terrain: &dyn Fn(Vec3) -> f64,
    ) -> Option<BezierCurve> {
        if points.len() < 2 || (closed && !self.compiled_quirks && points.len() < 3) {
            return None;
        }
        let mut cartesian = points
            .iter()
            .map(|&g| self.to_cartesian(g, vertical_offset, terrain))
            .collect::<Option<Vec<_>>>()?;
        if !self.compiled_quirks {
            return BezierCurve::new(cartesian, closed);
        }
        let (first, last) = (points.first()?, points.last()?);
        let gap = Vec3::new(
            last.lat - first.lat,
            last.lon - first.lon,
            last.alt - first.alt,
        );
        if closed && gap.norm_squared().sqrt() >= 1e-6 {
            cartesian.push(cartesian[0]);
        }
        BezierCurve::new(cartesian, false)
    }

    /// Parse a two-column GPS or three- or nine-column Cartesian route.
    /// `compiled_quirks` also enables legacy behavior for just this file.
    pub fn curve_from_text(
        &self,
        text: &str,
        vertical_offset: f64,
        closed: bool,
        compiled_quirks: bool,
        terrain: &dyn Fn(Vec3) -> f64,
    ) -> Option<BezierCurve> {
        let mut lines = text.lines();
        let mut header = lines.next()?.split_whitespace();
        let count: usize = header.next()?.parse().ok()?;
        let columns: usize = header.next()?.parse().ok()?;
        if header.next().is_some() {
            return None;
        }
        let legacy = self.compiled_quirks || compiled_quirks;
        match columns {
            2 => {
                let mut points = Vec::with_capacity(count.min(1 << 16));
                for _ in 0..count {
                    let mut f = lines.next()?.split_whitespace();
                    let (lat, lon) = (f.next()?.parse().ok()?, f.next()?.parse().ok()?);
                    let point = GpsCoord::new(lat, lon, 0.);
                    if f.next().is_some() || !point.is_finite() {
                        return None;
                    }
                    points.push(point);
                }
                if lines.any(|line| !line.trim().is_empty()) || points.len() < 2 {
                    return None;
                }
                if !legacy {
                    return self.curve_from_gps(&points, vertical_offset, closed, terrain);
                }
                // The old file reader used a Cartesian gap test, unlike the vector overload.
                let tools = self.with_compiled_quirks(true);
                let mut xyz = points
                    .iter()
                    .map(|&p| tools.to_cartesian(p, vertical_offset, terrain))
                    .collect::<Option<Vec<_>>>()?;
                if closed && (*xyz.last()? - xyz[0]).norm_squared().sqrt() >= 1e-6 {
                    xyz.push(xyz[0]);
                }
                BezierCurve::new(xyz, false)
            }
            3 | 9 => BezierCurve::parse(text, closed && !legacy),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn origin_maps_to_the_terrain_height() {
        let tools = GpsTools::new(GpsCoord::new(10., 20., 0.)).unwrap();
        let flat = |_: Vec3| 2.;
        assert_eq!(
            tools.to_cartesian(GpsCoord::new(10., 20., 99.), 0.5, &flat),
            Some(Vec3::new(0., 0., 2.5))
        );
        assert!(GpsTools::new(GpsCoord::new(f64::NAN, 0., 0.)).is_none());
        assert!(tools.curve_from_gps(&[], 0., true, &flat).is_none());
        assert!(tools
            .curve_from_text("1 4\n0 0 0 0\n", 0., false, false, &flat)
            .is_none());
    }

    #[test]
    fn vector_and_file_use_the_same_metric_gap() {
        let tools = GpsTools::new(GpsCoord::default()).unwrap();
        for (lat, alt, expected) in [(0., 5., 4), (8e-9, 0., 4), (1e-8, 0., 5), (4e-7, 0., 5)] {
            let gps = [
                GpsCoord::default(),
                GpsCoord::new(1e-4, 2e-4, 0.),
                GpsCoord::new(0., 3e-4, 0.),
                GpsCoord::new(lat, 0., alt),
            ];
            let text = format!("4 2\n0 0\n0.0001 0.0002\n0 0.0003\n{lat:e} 0");
            let slope = |p: Vec3| 0.02 * p.y;
            let path = tools.curve_from_gps(&gps, 0., true, &slope).unwrap();
            let file = tools
                .curve_from_text(&text, 0., true, false, &slope)
                .unwrap();
            assert_eq!(path.knots(), file.knots());
            assert_eq!(path.knots().len(), expected);
            assert!(path.is_closed() && file.is_closed());
        }
    }
}
