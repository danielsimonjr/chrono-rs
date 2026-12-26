//! Obstacles from Chrono Vehicle's ObsModTerrain.cpp (Project Chrono,
//! BSD-3-Clause). The ISO road is level away from the four by four grid.
use super::{valid_friction, RandomSurfaceMesh, Surface, Terrain, Vec3};

/// Projected extent and path length of the installed obstacle in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ObstacleDimensions {
    /// World X coordinate at the end of the second ramp.
    pub end_x: f64,
    /// Length along the centerline, including both ramps.
    pub effective_length: f64,
}

#[derive(Clone, Debug)]
pub(super) struct Obstacle {
    pub(super) origin: Vec3,
    pub(super) approach_degrees: f64,
    pub(super) length: f64,
    pub(super) relief: f64,
    xs: [f64; 4],
    peak: f64,
}

impl Terrain {
    /// Add a level road with an NRMM mound or trench starting at `origin`
    /// and extending along +X. The central four metres are full height, with
    /// a one-metre taper on each side. The road is infinite, so use one
    /// obstacle per terrain to avoid covering a trench with another road.
    ///
    /// For approach angles in `(90, 175]` degrees, length spans the mound.
    /// If both ramps do not fit, they are separated by a 0.1 m platform.
    /// For `[185, 270)`, length is the trench bottom (zero selects 0.1 m).
    /// Intermediate angles give a flat road. Length and relief (absolute rise
    /// or depth) are nonnegative metres. Friction follows Chrono's float input.
    /// Like every `add_*` call, it fails once the terrain holds
    /// [Terrain::MAX_PATCHES] patches.
    pub fn add_obstacle(
        &mut self,
        origin: Vec3,
        approach_degrees: f64,
        length: f64,
        relief: f64,
        friction: f64,
    ) -> Option<ObstacleDimensions> {
        if !origin.is_finite()
            || !approach_degrees.is_finite()
            || approach_degrees <= 90.
            || approach_degrees >= 270.
            || !length.is_finite()
            || length < 0.
            || !relief.is_finite()
            || relief < 0.
            || !valid_friction(friction)
            || !(friction as f32).is_finite()
            || !self.has_room(0)
        {
            return None;
        }
        let (xs, peak) = if approach_degrees > 175. && approach_degrees < 185. {
            ([0., 1., 1. + length, 1. + length + 1.], 0.)
        } else {
            let run = relief / (approach_degrees - 180.).abs().to_radians().tan();
            if approach_degrees <= 175. {
                let width = if 2. * run > length {
                    0.1 + 2. * run
                } else {
                    length
                };
                ([0., run, width - run, width], relief)
            } else {
                let end = run + if length == 0. { 0.1 } else { length };
                ([0., run, end, end + run], -relief)
            }
        };
        let end_x = origin.x + xs[3];
        let effective_length = crate::math::hypot(xs[1], peak)
            + (xs[2] - xs[1])
            + crate::math::hypot(xs[3] - xs[2], peak);
        if !end_x.is_finite() || !effective_length.is_finite() || !(origin.z + peak).is_finite() {
            return None;
        }
        let obstacle = Obstacle {
            origin,
            approach_degrees,
            length,
            relief,
            xs,
            peak,
        };
        self.push(
            Surface::Obstacle(obstacle),
            f64::from(friction as f32),
            None,
        );
        Some(ObstacleDimensions {
            end_x,
            effective_length,
        })
    }
}

impl Obstacle {
    /// `ObsModTerrain::GenerateMesh` with the height of the plane: the four
    /// by four grid with the normal of the road at each node.
    pub(super) fn mesh(&self) -> RandomSurfaceMesh {
        let mut mesh = RandomSurfaceMesh {
            vertices: Vec::with_capacity(16),
            normals: Vec::with_capacity(16),
            faces: Vec::with_capacity(18),
        };
        for (i, dx) in self.xs.into_iter().enumerate() {
            for (j, dy) in [-3., -2., 2., 3.].into_iter().enumerate() {
                let inside = (1..=2).contains(&i) && (1..=2).contains(&j);
                let z = if inside { self.peak } else { 0. };
                let vertex = self.origin + Vec3::new(dx, dy, z);
                mesh.normals.push(self.sample(vertex.x, vertex.y).1);
                mesh.vertices.push(vertex);
                if i < 3 && j < 3 {
                    let a = j + 4 * i;
                    mesh.faces.push([a, a + 4, a + 1]);
                    mesh.faces.push([a + 1, a + 4, a + 5]);
                }
            }
        }
        mesh
    }

    fn height(&self, x: f64, y: f64) -> f64 {
        let x = x - self.origin.x;
        let y = y - self.origin.y;
        let ys = [-3., -2., 2., 3.];
        if x <= 0. || x >= self.xs[3] || y <= ys[0] || y >= ys[3] || self.peak == 0. {
            return self.origin.z;
        }
        // Use the interval to the right of an interior knot. This also
        // handles a triangular mound where both summit knots coincide.
        let cell = |u: f64, knots: [f64; 4]| {
            let i = usize::from(u >= knots[1]) + usize::from(u >= knots[2]);
            (i, knots[i], knots[i + 1])
        };
        let (i, x1, x2) = cell(x, self.xs);
        let (j, y1, y2) = cell(y, ys);
        let q = |i, j| {
            if (1..=2).contains(&i) && (1..=2).contains(&j) {
                self.peak
            } else {
                0.
            }
        };
        self.origin.z
            + 1. / ((x2 - x1) * (y2 - y1))
                * (q(i, j) * (x2 - x) * (y2 - y)
                    + q(i + 1, j) * (x - x1) * (y2 - y)
                    + q(i, j + 1) * (x2 - x) * (y - y1)
                    + q(i + 1, j + 1) * (x - x1) * (y - y1))
    }

    pub(super) fn sample(&self, x: f64, y: f64) -> (f64, Vec3) {
        // ObsModTerrain smooths corners by looking 5 cm ahead and left.
        let z = self.height(x, y);
        let front = self.height(x + 0.05, y);
        let left = self.height(x, y + 0.05);
        if front == z && left == z {
            return (z, Vec3::Z);
        }
        let dx = Vec3::new((x + 0.05) - x, 0., front - z);
        let dy = Vec3::new(0., (y + 0.05) - y, left - z);
        let n = dx.cross(dy);
        if n.z <= 0. || !n.is_finite() {
            return (f64::NAN, Vec3::ZERO);
        }
        (z, n.normalized())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn obstacles_stop_at_the_patch_limit() {
        let mut terrain = Terrain::flat(0., 0.8).unwrap();
        for i in 0..Terrain::MAX_PATCHES {
            let origin = Vec3::new(10. * i as f64, 0., 0.);
            assert!(terrain.add_obstacle(origin, 120., 2., 0.3, 0.8).is_some());
        }
        let before = terrain.sample(5., 0.);
        assert!(terrain
            .add_obstacle(Vec3::ZERO, 120., 2., 0.3, 0.8)
            .is_none());
        assert!(terrain.add_plane(Vec3::ZERO, Vec3::Z, 0.8).is_none());
        assert_eq!(terrain.patches.len(), Terrain::MAX_PATCHES);
        assert_eq!(terrain.sample(5., 0.), before);
    }
}
