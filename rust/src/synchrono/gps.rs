//! SynGPSTools and GPScoord: GPS waypoints in degrees to Cartesian points in
//! metres (x east, y north) on an equirectangular projection about an
//! origin, with the height of a terrain added, and Bezier paths through them.
//!
//! As in the C++ class, the altitude of a GPScoord is not used for the point
//! (the C++ code has a TODO for it), but it counts in the closure test of
//! [GpsTools::curve_from_gps], which compares the coordinates as one vector
//! of degrees and metres with a tolerance of 1e-6.
//!
//! Difference: [GpsTools::curve_from_text] closes a three- or nine-column
//! Bezier file when asked, as the documentation of CurveFromGPS says; the
//! C++ code reads such a file with `ChBezierCurve::Read(filename)` and
//! ignores `closed`. `compiled_quirks` gives the C++ result.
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
        })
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
        let x = EARTH_RADIUS * (gps.lon_rad() - self.lon_origin) * self.cos_origin;
        let y = EARTH_RADIUS * (gps.lat_rad() - self.lat_origin);
        let z = terrain(Vec3::new(x, y, 0.)) + height;
        let p = Vec3::new(x, y, z);
        p.is_finite().then_some(p)
    }

    /// CurveFromGPS from waypoints: the first point is appended when `closed`
    /// and the ends differ by 1e-6 or more (degrees and metres together).
    /// `None` for fewer than two points.
    pub fn curve_from_gps(
        &self,
        points: &[GpsCoord],
        vertical_offset: f64,
        closed: bool,
        terrain: &dyn Fn(Vec3) -> f64,
    ) -> Option<BezierCurve> {
        let (first, last) = (points.first()?, points.last()?);
        let mut cartesian = points
            .iter()
            .map(|&g| self.to_cartesian(g, vertical_offset, terrain))
            .collect::<Option<Vec<_>>>()?;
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

    /// CurveFromGPS from the text of a file: a header `count columns`, then
    /// `lat lon` lines (two columns, closed when the Cartesian ends differ by
    /// 1e-6 m or more), or a three- or nine-column Bezier file. See the
    /// module documentation for `compiled_quirks`.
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
        match columns {
            2 => {
                let mut points = Vec::with_capacity(count.min(1 << 16));
                for _ in 0..count {
                    let mut f = lines.next()?.split_whitespace();
                    let (lat, lon) = (f.next()?.parse().ok()?, f.next()?.parse().ok()?);
                    points.push(self.to_cartesian(
                        GpsCoord::new(lat, lon, 0.),
                        vertical_offset,
                        terrain,
                    )?);
                }
                let (first, last) = (*points.first()?, *points.last()?);
                if closed && (last - first).norm_squared().sqrt() >= 1e-6 {
                    points.push(first);
                }
                BezierCurve::new(points, false)
            }
            3 | 9 => BezierCurve::parse(text, closed && !compiled_quirks),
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
    fn closure_needs_a_gap_of_one_micro_unit() {
        let tools = GpsTools::new(GpsCoord::new(0., 0., 0.)).unwrap();
        let flat = |_: Vec3| 0.;
        let knots = |end: GpsCoord| {
            let points = [
                GpsCoord::new(0., 0., 0.),
                GpsCoord::new(1e-4, 2e-4, 0.),
                end,
            ];
            tools
                .curve_from_gps(&points, 0., true, &flat)
                .unwrap()
                .knots()
                .len()
        };
        // Degrees and metres together: 0.9e-6 is closed already, 1.1e-6 is not.
        assert_eq!(knots(GpsCoord::new(0.9e-6, 0., 0.)), 3);
        assert_eq!(knots(GpsCoord::new(0., 0., 1.1e-6)), 4);
        // A two-column file compares the Cartesian ends in metres.
        let text = |lat: f64| format!("3 2\n0 0\n0.0001 0.0002\n{lat:e} 0\n");
        let n = |lat| {
            let curve = tools
                .curve_from_text(&text(lat), 0., true, false, &flat)
                .unwrap();
            curve.knots().len()
        };
        // 1e-14 degrees is 1.1 nm, 1e-7 degrees is 11 mm.
        assert_eq!(n(1e-14), 3);
        assert_eq!(n(1e-7), 4);
    }
}
