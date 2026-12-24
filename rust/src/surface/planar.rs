//! Signed planar contours, visibility bridges and ear clipping. Reject
//! ambiguous crossings and stop rather than guessing on a stalled contour.
use super::Vec3;

fn edges(ring: &[usize]) -> impl Iterator<Item = (usize, usize)> + '_ {
    ring.iter()
        .copied()
        .zip(ring.iter().copied().cycle().skip(1))
}

struct Plane<'a> {
    v: &'a [Vec3],
    normal: Vec3,
    up: Vec3,
    eps: f64,
}
impl Plane<'_> {
    fn orient(&self, a: usize, b: usize, c: Vec3) -> f64 {
        self.normal
            .dot((self.v[b] - self.v[a]).cross(c - self.v[a]))
    }
    fn area(&self, ring: &[usize]) -> f64 {
        edges(ring)
            .map(|(a, b)| self.orient(a, b, self.v[ring[0]]))
            .sum()
    }
    fn inside(&self, ring: &[usize], p: Vec3) -> bool {
        let mut inside = false;
        for (a, b) in edges(ring) {
            let above = (self.v[a] - p).dot(self.up) > 0.;
            if above != ((self.v[b] - p).dot(self.up) > 0.) && (self.orient(a, b, p) > 0.) != above
            {
                inside = !inside;
            }
        }
        inside
    }
    fn intersects(&self, a: usize, b: usize, c: usize, d: usize) -> bool {
        if a == c || a == d || b == c || b == d {
            return false;
        }
        let separated = |i, j, k: usize, l: usize| {
            let x = self.orient(i, j, self.v[k]);
            let y = self.orient(i, j, self.v[l]);
            x.min(y) > self.eps || x.max(y) < -self.eps
        };
        if separated(a, b, c, d) || separated(c, d, a, b) {
            return false;
        }
        // Distinct collinear edges may be separated along their common axis.
        let t = (self.v[b] - self.v[a]).normalized();
        let x = self.v[a].dot(t);
        let y = self.v[b].dot(t);
        let u = self.v[c].dot(t);
        let v = self.v[d].dot(t);
        u.min(v) <= y && u.max(v) >= x
    }
    fn bridge(
        &self,
        ring: &[usize],
        holes: &[Vec<usize>],
        budget: &mut usize,
    ) -> Option<(usize, usize)> {
        // Start at the lowest vertex of this hole. Include already
        // bridged holes in the outer contour when testing visibility.
        let hole = holes.last()?;
        let j = (0..hole.len()).min_by(|&i, &j| {
            self.v[hole[i]]
                .dot(self.up)
                .total_cmp(&self.v[hole[j]].dot(self.up))
        })?;
        let b = hole[j];
        let cost = ring.len() + holes.iter().map(Vec::len).sum::<usize>();
        let mut best = None;
        let mut length = f64::INFINITY;
        for (i, &a) in ring.iter().enumerate() {
            let distance = (self.v[a] - self.v[b]).norm_squared();
            if distance >= length {
                continue;
            }
            *budget = budget.checked_sub(cost)?;
            let mid = (self.v[a] + self.v[b]) * 0.5;
            if self.inside(ring, mid)
                && !holes.iter().any(|h| self.inside(h, mid))
                && !edges(ring)
                    .chain(holes.iter().flat_map(|h| edges(h)))
                    .any(|(c, d)| self.intersects(a, b, c, d))
            {
                best = Some((i, j));
                length = distance;
            }
        }
        best
    }
}

// The caller has validated the indices. Faces are appended in the orientation
// of the plane normal, with positive outer area and negative hole areas.
pub(crate) fn triangulate(
    vertices: &[Vec3],
    mut rings: Vec<Vec<usize>>,
    normal: Vec3,
    faces: &mut Vec<[usize; 3]>,
    budget: &mut usize,
) -> Option<()> {
    if rings.iter().any(|r| r.len() < 3) {
        return None;
    }
    let origin = vertices[*rings.first()?.first()?];
    let extent = rings
        .iter()
        .flatten()
        .map(|&i| (vertices[i] - origin).norm_squared())
        .fold(0., f64::max);
    let plane = Plane {
        v: vertices,
        normal,
        up: (vertices[rings[0][1]] - origin).normalized(),
        eps: extent * 64. * f64::EPSILON,
    };
    let outer = rings.iter().position(|r| plane.area(r) > plane.eps)?;
    let mut ring = rings.swap_remove(outer);
    if rings.iter().any(|r| plane.area(r) >= -plane.eps) {
        return None;
    }
    let area = plane.area(&ring) + rings.iter().map(|r| plane.area(r)).sum::<f64>();
    if area <= plane.eps {
        return None;
    }
    let boundary: Vec<_> = edges(&ring)
        .chain(rings.iter().flat_map(|h| edges(h)))
        .collect();
    for (i, &(a, b)) in boundary.iter().enumerate() {
        *budget = budget.checked_sub(i)?;
        if boundary[..i]
            .iter()
            .any(|&(c, d)| plane.intersects(a, b, c, d))
        {
            return None;
        }
    }
    // With intersections excluded, one point suffices to classify each
    // hole. Reject detached holes and nested contours.
    for (i, hole) in rings.iter().enumerate() {
        let p = vertices[hole[0]];
        *budget = budget.checked_sub(boundary.len())?;
        if !plane.inside(&ring, p)
            || rings
                .iter()
                .enumerate()
                .any(|(j, h)| i != j && plane.inside(h, p))
        {
            return None;
        }
    }
    while !rings.is_empty() {
        let (i, j) = plane.bridge(&ring, &rings, budget)?;
        let mut hole = rings.pop()?;
        hole.rotate_left(j);
        hole.extend([hole[0], ring[i]]);
        ring.splice(i + 1..i + 1, hole);
    }

    let mut remaining = area;
    let tolerance = plane.eps * ring.len() as f64;
    let mut cursor = 0;
    while ring.len() >= 3 {
        let n = ring.len();
        let mut clipped = false;
        for _ in 0..n {
            *budget = budget.checked_sub(1)?;
            let i = cursor % n;
            cursor = i + 1;
            let (a, b, c) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
            let triangle = plane.orient(a, b, plane.v[c]);
            if triangle <= plane.eps {
                continue;
            }
            *budget = budget.checked_sub(n)?;
            if ring.iter().any(|&k| {
                let p = plane.v[k];
                k != a
                    && k != b
                    && k != c
                    && plane.orient(a, b, p) >= -plane.eps
                    && plane.orient(b, c, p) >= -plane.eps
                    && plane.orient(c, a, p) >= -plane.eps
            }) {
                continue;
            }
            if faces.len() >= 65_536 {
                return None;
            }
            faces.push([a, b, c]);
            remaining -= triangle;
            ring.remove(i);
            clipped = true;
            break;
        }
        if !clipped {
            return None;
        }
    }
    (remaining.abs() <= tolerance).then_some(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossing_or_exhausted_contours_never_emit_a_fan() {
        let mut faces = vec![];
        // The crossed boundary still has positive signed area.
        let vertices = [
            Vec3::ZERO,
            Vec3::new(4., 3., 0.),
            Vec3::new(0., 3., 0.),
            Vec3::X,
        ];
        assert!(triangulate(
            &vertices,
            vec![vec![0, 1, 2, 3]],
            Vec3::Z,
            &mut faces,
            &mut (1 << 24)
        )
        .is_none());
        assert!(faces.is_empty());
        assert!(triangulate(
            &vertices,
            vec![vec![0, 3, 1, 2]],
            Vec3::Z,
            &mut faces,
            &mut 2
        )
        .is_none());
        assert!(faces.is_empty());
    }
}
