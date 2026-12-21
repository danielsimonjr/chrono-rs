//! Rigid mesh motion with fixed world spin axes about translating origins.
use super::{checked_frame, translation::earliest, Aabb, CollisionMesh, Frame, Vec3};
use crate::{
    geometry::{
        sweep::{rotation_with_budget, MAX_ANGLE},
        RotatingMeshImpact, RotationSweepError,
    },
    math::Quat,
};

use RotationSweepError::InvalidInput;

// Enclose every orientation before linear travel. Each vertex follows a
// circular arc. Its projection lies both inside the full projected circle
// and inside the endpoint chord enlarged by the second derivative bound.
// Short arcs benefit from the latter, full turns from the former.
fn bounds(mesh: &CollisionMesh, frame: Frame, spin: Vec3) -> Result<Vec<Aabb>, RotationSweepError> {
    let frame = checked_frame(frame).ok_or(InvalidInput)?;
    let angle = spin.norm();
    if mesh.faces().is_empty() || !angle.is_finite() || angle > MAX_ANGLE {
        return Err(InvalidInput);
    }
    let axis = spin.normalized();
    let turn = Quat::from_axis_angle(axis, angle);
    let mut vertices = Vec::with_capacity(mesh.vertices().len());
    for &local in mesh.vertices() {
        let start = frame.rotation.rotate(local);
        let end = turn.rotate(start);
        let center = axis * axis.dot(start);
        let u = start - center;
        let v = axis.cross(start);
        let slack = 128. * f64::EPSILON * ((1. + angle) * start.norm() + frame.position.norm());
        let projection = |a: f64, b: f64, c: f64, x: f64, y: f64, translation: f64| {
            let radius = Vec3::new(x, y, 0.).norm();
            let deviation = radius * (angle * angle / 8.).min(2.);
            let lo = (c - radius).max(a.min(b) - deviation);
            let hi = (c + radius).min(a.max(b) + deviation);
            (translation + lo - slack, translation + hi + slack)
        };
        let (x0, x1) = projection(start.x, end.x, center.x, u.x, v.x, frame.position.x);
        let (y0, y1) = projection(start.y, end.y, center.y, u.y, v.y, frame.position.y);
        let (z0, z1) = projection(start.z, end.z, center.z, u.z, v.z, frame.position.z);
        let bound = Aabb {
            min: Vec3::new(x0, y0, z0),
            max: Vec3::new(x1, y1, z1),
        };
        if !bound.min.is_finite() || !bound.max.is_finite() || bound.is_inverted() {
            return Err(InvalidInput);
        }
        vertices.push(bound);
    }
    Ok(mesh
        .faces()
        .iter()
        .map(|&[a, b, c]| vertices[a].union(vertices[b]).union(vertices[c]))
        .collect())
}

impl CollisionMesh {
    /// Earliest two-sided contact of rigid meshes. The initial frames,
    /// world travel and spin vectors, spherical offsets and time tolerance
    /// follow [crate::geometry::rotating_triangle_sweep].
    ///
    /// The lower bound covers all face pairs. The named faces are touching
    /// or overlapping at the earliest confirmed upper time. Equal upper
    /// times choose the lowest pair of input indices lexicographically.
    /// First-contact order within the requested tolerance can be ambiguous.
    ///
    /// Returns `Ok(None)` on separation. If a pair cannot be resolved, a
    /// separate static search can still establish initial overlap. Otherwise
    /// the whole query fails without returning provisional hits. In addition
    /// to the translation broad-phase limit, rotating pairs share a limit
    /// of 262,144 interval subdivisions (16,384 per pair).
    pub fn sweep_rotation(
        &self,
        other: &Self,
        frames: [Frame; 2],
        travel: [Vec3; 2],
        spin: [Vec3; 2],
        radii: [f64; 2],
        tolerance: f64,
    ) -> Result<Option<RotatingMeshImpact>, RotationSweepError> {
        if !(tolerance > 0. && tolerance <= 1.) {
            return Err(InvalidInput);
        }
        if spin == [Vec3::ZERO; 2] {
            return self.translation_interval(other, frames, travel, radii);
        }
        let mut budget = 1 << 18;
        let result = self.moving_candidates(other, frames, travel, spin, radii, |triangles| {
            rotation_with_budget(
                triangles,
                frames,
                travel,
                spin,
                radii,
                Some(tolerance),
                &mut budget,
            )
        });
        // A future grazing pass cannot precede a proven t=0 hit. Resolve
        // this exception with a fresh bounded static search so that even
        // unvisited face IDs are considered for an initial tie.
        if let Err(RotationSweepError::NonConvergence) = result {
            if let Some(initial) =
                self.translation_interval(other, frames, [Vec3::ZERO; 2], radii)?
            {
                return Ok(Some(initial));
            }
        }
        result
    }

    // Look for *any* pair of faces separated at both endpoints but
    // touching in between. An initially loaded face of the same collider
    // must not hide a short-lived contact on a different face.
    pub(crate) fn transient_crossing(
        &self,
        other: &Self,
        frames: [Frame; 2],
        travel: [Vec3; 2],
        spin: [Vec3; 2],
        radii: [f64; 2],
        budget: &mut usize,
    ) -> Result<bool, RotationSweepError> {
        let hit = self.moving_candidates(other, frames, travel, spin, radii, |triangles| {
            rotation_with_budget(triangles, frames, travel, spin, radii, None, budget)
        })?;
        Ok(hit.is_some())
    }

    fn moving_candidates(
        &self,
        other: &Self,
        frames: [Frame; 2],
        travel: [Vec3; 2],
        spin: [Vec3; 2],
        radii: [f64; 2],
        mut test: impl FnMut(
            [[Vec3; 3]; 2],
        )
            -> Result<Option<crate::geometry::ImpactInterval>, RotationSweepError>,
    ) -> Result<Option<RotatingMeshImpact>, RotationSweepError> {
        let radius = radii[0] + radii[1];
        let v = travel[1] - travel[0];
        if !radius.is_finite() || radius <= 0. || radii.iter().any(|r| *r < 0.) || !v.is_finite() {
            return Err(InvalidInput);
        }
        let [mut fa, mut fb] = frames;
        fb.position -= fa.position;
        fa.position = Vec3::ZERO;
        let a = bounds(self, fa, spin[0])?;
        let b = bounds(other, fb, spin[1])?;
        earliest(&a, &b, v, radius, |i, j| {
            let first = self.faces()[i].map(|k| self.vertices()[k]);
            let second = other.faces()[j].map(|k| other.vertices()[k]);
            test([first, second])
        })
    }
}
