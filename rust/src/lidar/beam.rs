//! Beam sampling based on chrono_sensor/optix/shaders/lidar_raygen.cu.
//! Shape names describe the actual footprint. The shader's enum branches
//! are reversed, and its elliptical sampling transposes the two indices.

use super::MAX_RAYS;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BeamShape {
    Rectangular,
    Elliptical,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReturnMode {
    Mean,
    First,
    Last,
    Strongest,
    Dual,
}

impl ReturnMode {
    pub fn returns_per_beam(self) -> usize {
        match self {
            Self::Dual => 2,
            _ => 1,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Beam {
    /// Sample a square of side 2 * sample_radius - 1, including its center.
    pub sample_radius: usize,
    /// Full horizontal divergence in radians.
    pub horizontal: f64,
    /// Full vertical divergence in radians.
    pub vertical: f64,
    pub shape: BeamShape,
    pub mode: ReturnMode,
    /// `lidar_raygen.cu:97-114` gives `LidarBeamShape::ELLIPTICAL` the grid
    /// and `RECTANGULAR` the rings, with the column index on the elevation and
    /// the row index on the azimuth. `true` gives these compiled footprints;
    /// the default gives each shape its name.
    pub compiled_quirks: bool,
}

impl Default for Beam {
    fn default() -> Self {
        Self {
            sample_radius: 1,
            horizontal: 0.003,
            vertical: 0.003,
            shape: BeamShape::Rectangular,
            mode: ReturnMode::Mean,
            compiled_quirks: false,
        }
    }
}

impl Beam {
    /// One reusable stencil of (azimuth, elevation) offsets in row-major order.
    /// Returns `None` if the rays of this number of beams exceed [MAX_RAYS].
    pub fn offsets(self, beams: usize) -> Option<Vec<(f64, f64)>> {
        let side = self.sample_radius.checked_mul(2)?.checked_sub(1)?;
        let samples = side.checked_mul(side)?;
        if beams == 0
            || samples.checked_mul(beams)? > MAX_RAYS
            || self.mode.returns_per_beam().checked_mul(beams)? > MAX_RAYS
            || !(0.0..=PI).contains(&self.horizontal)
            || !(0.0..=PI).contains(&self.vertical)
        {
            return None;
        }
        let mut offsets = Vec::new();
        offsets.try_reserve_exact(samples).ok()?;
        let center = (side / 2) as f64;
        let width = side as f64;
        let (a, b) = (self.horizontal, self.vertical);
        if self.compiled_quirks && self.shape == BeamShape::Rectangular {
            for row in 0..side {
                for col in 0..side {
                    offsets.push(compiled_ring(col, row, side, a, b));
                }
            }
            return Some(offsets);
        }
        let grid = self.compiled_quirks && self.shape == BeamShape::Elliptical;
        // A zero divergence collapses the grid to one line or one point.
        let ellipse = self.shape == BeamShape::Elliptical && !grid && a > 0. && b > 0.;
        for row in 0..side {
            let y = row as f64 - center;
            for col in 0..side {
                let x = col as f64 - center;
                let offset = if ellipse && x != 0. && y != 0. {
                    // Intersect the ray (x,y) with the ellipse for its square
                    // ring. Factoring a*b avoids underflow for narrow beams.
                    let ring = x.abs().max(y.abs()) / width;
                    let scale = a.max(b) / (b * x).hypot(a * y);
                    (a.min(b) * (x * scale * ring), a.min(b) * (y * scale * ring))
                } else {
                    (a * (x / width), b * (y / width))
                };
                offsets.push(offset);
            }
        }
        Some(offsets)
    }
}

// The (azimuth, elevation) offset of the branch `else` of `lidar_raygen.cu:103-114`
// in f64. The angle of the ray from the column `fx` and the row `fy` sets the
// elevation by its cosine and the azimuth by its sine. Where the shader divides
// zero by zero, with one zero divergence on the axis of the ray, the offset is zero.
fn compiled_ring(
    col: usize,
    row: usize,
    side: usize,
    horizontal: f64,
    vertical: f64,
) -> (f64, f64) {
    let fraction = |i: usize| (i as f64 + 0.5) / side as f64 * 2. - 1.;
    let (fx, fy) = (fraction(col), fraction(row));
    let angle = fy.atan2(fx);
    let ring = fx.abs().max(fy.abs());
    let (ax, ay) = (vertical / 2. * ring, horizontal / 2. * ring);
    let (sin, cos) = angle.sin_cos();
    let denominator = (ax * ax * sin * sin + ay * ay * cos * cos).sqrt();
    let radius = if denominator > 0. {
        ax * ay / denominator
    } else {
        0.
    };
    (radius * sin, radius * cos)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn beam(shape: BeamShape) -> Beam {
        Beam {
            sample_radius: 2,
            horizontal: 0.6,
            vertical: 0.3,
            shape,
            ..Beam::default()
        }
    }

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-14, "{a} != {b}");
    }

    #[test]
    fn default_is_one_central_sample() {
        let beam = Beam::default();
        assert_eq!(beam.shape, BeamShape::Rectangular);
        assert_eq!(beam.mode, ReturnMode::Mean);
        assert_eq!((beam.horizontal, beam.vertical), (0.003, 0.003));
        assert_eq!(beam.offsets(MAX_RAYS).unwrap(), [(0., 0.)]);
    }

    #[test]
    fn rectangular_cell_centers_in_row_order() {
        let offsets = beam(BeamShape::Rectangular).offsets(3).unwrap();
        assert_eq!(offsets.len(), 9);
        for (i, &(theta, phi)) in offsets.iter().enumerate() {
            close(theta, (i % 3) as f64 * 0.2 - 0.2);
            close(phi, (i / 3) as f64 * 0.1 - 0.1);
        }
    }

    #[test]
    fn concentric_ellipse_preserves_the_grid_ray_direction() {
        let beam = Beam {
            sample_radius: 3,
            ..beam(BeamShape::Elliptical)
        };
        let offsets = beam.offsets(1).unwrap();
        assert_eq!(offsets[12], (0., 0.));
        for (i, &(theta, phi)) in offsets.iter().enumerate() {
            let x = (i % 5) as f64 - 2.;
            let y = (i / 5) as f64 - 2.;
            close(
                (theta / beam.horizontal).hypot(phi / beam.vertical),
                x.abs().max(y.abs()) / 5.,
            );
            close(theta * y, phi * x);
            assert!(theta * x >= 0. && phi * y >= 0.);
        }
        close(offsets[14].0, 0.24);
        close(offsets[22].1, 0.12);
    }

    #[test]
    fn degenerate_and_tiny_ellipses_stay_finite() {
        for (horizontal, vertical) in [(0., 0.), (0., PI), (PI, 0.)] {
            let b = Beam {
                horizontal,
                vertical,
                ..beam(BeamShape::Elliptical)
            };
            let rectangular = Beam {
                shape: BeamShape::Rectangular,
                ..b
            };
            assert_eq!(b.offsets(1).unwrap(), rectangular.offsets(1).unwrap());
        }
        let b = Beam {
            horizontal: 1e-210,
            vertical: 1e-210,
            ..beam(BeamShape::Elliptical)
        };
        let (x, y) = b.offsets(1).unwrap()[8];
        close(x.hypot(y) / b.horizontal, 1. / 3.);
    }

    #[test]
    fn checks_subray_and_output_budgets_before_allocation() {
        let b = beam(BeamShape::Rectangular);
        assert!(b.offsets(MAX_RAYS / 9).is_some());
        assert!(b.offsets(MAX_RAYS / 9 + 1).is_none());
        assert!(b.offsets(usize::MAX).is_none());
        assert!(b.offsets(0).is_none());
        for sample_radius in [0, MAX_RAYS, usize::MAX / 2, usize::MAX] {
            assert!(Beam { sample_radius, ..b }.offsets(1).is_none());
        }
        let dual = Beam {
            mode: ReturnMode::Dual,
            ..Beam::default()
        };
        assert!(dual.offsets(MAX_RAYS / 2).is_some());
        assert!(dual.offsets(MAX_RAYS / 2 + 1).is_none());
        for mode in [
            ReturnMode::Mean,
            ReturnMode::First,
            ReturnMode::Last,
            ReturnMode::Strongest,
        ] {
            assert_eq!(mode.returns_per_beam(), 1);
        }
        for invalid in [-0.01, PI + 0.01, f64::NAN, f64::INFINITY] {
            assert!(Beam {
                horizontal: invalid,
                ..b
            }
            .offsets(1)
            .is_none());
            assert!(Beam {
                vertical: invalid,
                ..b
            }
            .offsets(1)
            .is_none());
        }
    }

    #[test]
    fn compiled_quirks_swap_the_shapes_of_the_shader() {
        let rings = Beam {
            compiled_quirks: true,
            ..beam(BeamShape::Rectangular)
        };
        let offsets = rings.offsets(1).unwrap();
        // Row 0, column 2: fx = 2/3, fy = -2/3, radius 0.02 / sqrt(0.025).
        let r = 0.02 / 0.025_f64.sqrt();
        let (theta, phi) = offsets[2];
        assert!((theta + r / 2_f64.sqrt()).abs() < 1e-15 && (phi - r / 2_f64.sqrt()).abs() < 1e-15);
        assert_eq!(offsets[4], (0., 0.));
        // The named ellipse has the same ray with the indices transposed.
        let ellipse = beam(BeamShape::Elliptical).offsets(1).unwrap();
        assert!((ellipse[2].0 + theta).abs() < 1e-15 && (ellipse[2].1 + phi).abs() < 1e-15);
        // The compiled ELLIPTICAL is the named grid.
        let grid = Beam {
            compiled_quirks: true,
            ..beam(BeamShape::Elliptical)
        };
        assert_eq!(grid.offsets(1), beam(BeamShape::Rectangular).offsets(1));
        // A zero divergence on one axis gives the rings the radius zero; the
        // shader divides zero by zero on the other axis.
        let flat = Beam {
            vertical: 0.,
            ..rings
        };
        assert!(flat.offsets(1).unwrap().iter().all(|&o| o == (0., 0.)));
    }
}
