//! Continuous translation, independent of Bullet's discrete ownership rules.
use super::{charge, checked_frame, Aabb, CollisionMesh, Frame, Tree, Vec3};
use crate::geometry::{
    triangle_sweep, ImpactInterval, InvalidSweep, MeshImpact, RotatingMeshImpact,
    RotationSweepError,
};

struct Surface {
    vertices: Vec<Vec3>,
    bounds: Vec<Aabb>,
}

fn prepare(mesh: &CollisionMesh, frame: Frame) -> Result<Surface, InvalidSweep> {
    let frame = checked_frame(frame).ok_or(InvalidSweep)?;
    if mesh.faces().is_empty() {
        return Err(InvalidSweep);
    }
    let vertices: Vec<_> = mesh
        .vertices()
        .iter()
        .map(|&p| frame.transform_point(p))
        .collect();
    let mut bounds = Vec::with_capacity(mesh.faces().len());
    for &face in mesh.faces() {
        let [a, b, c] = face.map(|i| vertices[i]);
        // A large translation can collapse even a valid local triangle.
        if !(b - a).cross(c - a).norm().is_normal() {
            return Err(InvalidSweep);
        }
        let mut bound = Aabb::default();
        for p in [a, b, c] {
            bound.include(p);
        }
        bounds.push(bound);
    }
    Ok(Surface { vertices, bounds })
}

// Hold A still. Intersect the time slabs of B on each axis with the
// remaining step. Round outwards so contacts at either endpoint and ties
// survive the broad phase. Only triangle_sweep decides inclusion.
fn possible(a: Aabb, b: Aabb, v: Vec3, radius: f64, mut end: f64) -> bool {
    let mut start = 0.0_f64;
    for (lo, hi, speed) in [
        (a.min.x - b.max.x, a.max.x - b.min.x, v.x),
        (a.min.y - b.max.y, a.max.y - b.min.y, v.y),
        (a.min.z - b.max.z, a.max.z - b.min.z, v.z),
    ] {
        let lo = (lo.next_down() - radius).next_down();
        let hi = (hi.next_up() + radius).next_up();
        if speed == 0. {
            if lo > 0. || hi < 0. {
                return false;
            }
        } else {
            let (enter, exit) = if speed > 0. { (lo, hi) } else { (hi, lo) };
            start = start.max((enter / speed).next_down());
            end = end.min((exit / speed).next_up());
            if start > end {
                return false;
            }
        }
    }
    true
}

impl CollisionMesh {
    /// Earliest two-sided contact of two indexed surfaces with fixed
    /// orientations. Frames are initial local-to-world transforms and
    /// travel vectors are total world displacements. Radii must be
    /// nonnegative with positive sum. Initial overlaps and tangency count.
    /// Equal fractions choose the lexicographically smallest face pair.
    ///
    /// This is a geometry query only, independent of simulation state.
    /// Returns `Ok(None)` for a miss and `Err` for invalid inputs or when
    /// the work limit of 2^24 units is exceeded. Index construction, node
    /// and face bounds tests cost one per visit and narrow tests cost 16.
    pub fn sweep_translation(
        &self,
        other: &Self,
        frames: [Frame; 2],
        travel: [Vec3; 2],
        radii: [f64; 2],
    ) -> Result<Option<MeshImpact>, InvalidSweep> {
        let hit = self
            .translation_interval(other, frames, travel, radii)
            .map_err(|_| InvalidSweep)?;
        Ok(hit.map(|h| MeshImpact {
            fraction: h.upper,
            faces: h.faces,
        }))
    }

    pub(super) fn translation_interval(
        &self,
        other: &Self,
        frames: [Frame; 2],
        travel: [Vec3; 2],
        radii: [f64; 2],
    ) -> Result<Option<RotatingMeshImpact>, RotationSweepError> {
        let radius = radii[0] + radii[1];
        let v = travel[1] - travel[0];
        if !radius.is_finite() || radius <= 0. || radii.iter().any(|r| *r < 0.) || !v.is_finite() {
            return Err(RotationSweepError::InvalidInput);
        }
        // Use a common origin so a large shared placement does not erase
        // local detail before the narrow phase can recenter each pair.
        let [mut fa, mut fb] = frames;
        fb.position -= fa.position;
        fa.position = Vec3::ZERO;
        let a = prepare(self, fa).map_err(|_| RotationSweepError::InvalidInput)?;
        let b = prepare(other, fb).map_err(|_| RotationSweepError::InvalidInput)?;
        earliest(&a.bounds, &b.bounds, v, radius, |i, j| {
            let first = self.faces()[i].map(|k| a.vertices[k]);
            let second = other.faces()[j].map(|k| b.vertices[k]);
            triangle_sweep(first, second, travel, radii)
                .map_err(|_| RotationSweepError::InvalidInput)
                .map(|hit| hit.map(|t| ImpactInterval { lower: t, upper: t }))
        })
    }
}

// Use a common time-slab tree for translation and rotation. In the latter
// case the input boxes contain every orientation before linear travel.
pub(super) fn earliest(
    a: &[Aabb],
    b: &[Aabb],
    v: Vec3,
    radius: f64,
    mut test: impl FnMut(usize, usize) -> Result<Option<ImpactInterval>, RotationSweepError>,
) -> Result<Option<RotatingMeshImpact>, RotationSweepError> {
    use RotationSweepError::NonConvergence;
    let mut lower: f64 = 1.;
    let mut remaining = 1 << 24;
    let tree = Tree::from_bounds(b.len(), |i| b[i], &mut remaining).ok_or(NonConvergence)?;
    let mut best = 1.;
    let mut faces = [usize::MAX; 2];
    for (i, &bounds) in a.iter().enumerate() {
        let mut n = 0;
        while n < tree.nodes.len() {
            let node = &tree.nodes[n];
            charge(&mut remaining, 1).ok_or(NonConvergence)?;
            if !possible(bounds, node.bounds, v, radius, best) {
                n = node.next;
                continue;
            }
            n += 1;
            if n != node.next {
                continue;
            }
            for &j in &tree.ids[node.range.clone()] {
                charge(&mut remaining, 1).ok_or(NonConvergence)?;
                if !possible(bounds, b[j], v, radius, best) {
                    continue;
                }
                charge(&mut remaining, 16).ok_or(NonConvergence)?;
                if let Some(hit) = test(i, j)? {
                    lower = lower.min(hit.lower);
                    if hit.upper < best || (hit.upper == best && [i, j] < faces) {
                        best = hit.upper;
                        faces = [i, j];
                    }
                }
            }
        }
        // All lower IDs for this first face have now been tested.
        if best == 0. {
            break;
        }
    }
    Ok((faces[0] != usize::MAX).then_some(RotatingMeshImpact {
        lower,
        upper: best,
        faces,
    }))
}
