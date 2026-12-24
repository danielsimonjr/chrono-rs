//! Shared operations on coplanar contact patches in the primitive's frame.
use super::{CollisionMesh, Contact, Frame, Vec3};

// The caller supplies frames normalized by checked_frame.
pub(super) fn local_vertices(
    mesh: &CollisionMesh,
    frame: Frame,
    other: Frame,
) -> Option<Vec<Vec3>> {
    // Compose once, subtracting translations before rotation to avoid
    // cancellation when both objects are far from the world origin.
    let relative = Frame::new(
        other.inverse_transform_point(frame.position),
        other.rotation.conjugate() * frame.rotation,
    );
    let vertices: Vec<_> = mesh
        .vertices()
        .iter()
        .map(|&v| relative.transform_point(v))
        .collect();
    if !vertices.iter().all(|v| v.is_finite()) {
        return None;
    }
    Some(vertices)
}

pub(super) fn clip(points: &[Vec3], distance: impl Fn(Vec3) -> f64) -> Option<Vec<Vec3>> {
    let mut out = Vec::with_capacity(points.len() + 1);
    let Some(&last) = points.last() else {
        return Some(out);
    };
    let mut prev = last;
    let mut a = distance(prev);
    for &point in points {
        let b = distance(point);
        if !b.is_finite() {
            return None;
        }
        if (a < 0. && b > 0.) || (a > 0. && b < 0.) {
            let cut = prev + (point - prev) * (a / (a - b));
            if !cut.is_finite() || !(a - b).is_finite() {
                return None;
            }
            out.push(cut);
        }
        if b <= 0. {
            out.push(point);
        }
        prev = point;
        a = b;
    }
    Some(out)
}

// Order the outer edges of a patch in its own plane. These edges define
// candidate separating axes only. We never fill gaps with the convex hull.
fn hull(mut points: Vec<Vec3>, plane: Vec3, budget: &mut usize) -> Option<Vec<Vec3>> {
    // Drop the dominant normal coordinate. Sorting and orientation must
    // operate on the same projection, including near-collinear grid edges.
    // Otherwise roundoff can turn an interior point into a separating edge.
    let project = |p: Vec3| {
        if plane.x.abs() >= plane.y.abs().max(plane.z.abs()) {
            (p.y, p.z * plane.x.signum())
        } else if plane.y.abs() >= plane.z.abs() {
            (p.z, p.x * plane.y.signum())
        } else {
            (p.x, p.y * plane.z.signum())
        }
    };
    let mut comparisons = 0;
    points.sort_unstable_by(|a, b| {
        comparisons += 1;
        project(*a).partial_cmp(&project(*b)).unwrap()
    });
    *budget = budget.checked_sub(comparisons)?;
    let mut chain: Vec<Vec3> = Vec::new();
    for _ in 0..2 {
        let start = chain.len();
        for &p in &points {
            while chain.len() >= start + 2 {
                let b = chain[chain.len() - 1];
                let a = chain[chain.len() - 2];
                let (x, y) = project(b - a);
                let (dx, dy) = project(p - a);
                let turn = x * dy - y * dx;
                if !turn.is_finite() {
                    return None;
                }
                if turn > 0. {
                    break;
                }
                chain.pop();
            }
            chain.push(p);
        }
        chain.pop();
        points.reverse();
    }
    (chain.len() >= 3).then_some(chain)
}

// Keep a deepest contact, then maximize span, triangle area, and additional
// area. This also removes duplicate witnesses from shared edges and corners.
pub(super) fn reduce(points: &[Contact], tol: f64) -> Vec<Contact> {
    let mut chosen: Vec<Contact> = Vec::with_capacity(4);
    let deepest = points.iter().map(|c| c.depth).fold(f64::INFINITY, f64::min);
    while chosen.len() < 4 {
        let mut best = None;
        let mut score = match chosen.as_slice() {
            [a, b, ..] => tol * (a.point_a - b.point_a).norm(),
            _ => 0.,
        };
        for &c in points {
            let p = c.point_a;
            if chosen.iter().any(|a| (p - a.point_a).norm() <= tol) {
                continue;
            }
            let area = |a: &Contact, b: &Contact| (p - a.point_a).cross(p - b.point_a).norm();
            let value = match chosen.as_slice() {
                [] if c.depth > deepest + tol => continue,
                [] => p.norm() + tol,
                [a] => (p - a.point_a).norm(),
                [a, b] => area(a, b),
                [a, b, d] => {
                    area(a, b) + area(a, d) + area(d, b)
                        - (b.point_a - a.point_a).cross(d.point_a - a.point_a).norm()
                }
                _ => unreachable!(),
            };
            if value > score {
                best = Some(c);
                score = value;
            }
        }
        let Some(next) = best else { break };
        chosen.push(next);
    }
    chosen
}

pub(super) fn to_world(c: Contact, frame: Frame) -> Option<Contact> {
    let hit = Contact {
        point_a: frame.transform_point(c.point_a),
        point_b: frame.transform_point(c.point_b),
        normal: frame.rotation.rotate(c.normal),
        ..c
    };
    (hit.point_a.is_finite()
        && hit.point_b.is_finite()
        && hit.normal.is_finite()
        && hit.depth.is_finite())
    .then_some(hit)
}

// Boxes and cylinders use the hull to choose a separation axis. Capsules
// need only the connected components, so they can skip the hull sort.
pub(super) fn group(
    mesh: &CollisionMesh,
    vertices: &[Vec3],
    hits: Vec<Option<Vec3>>,
    mut visit: impl FnMut(&[usize], &[Vec3], Vec3) -> Option<()>,
) -> Option<()> {
    let mut budget = MAX_WORK;
    components(mesh, hits, &mut budget, |faces, indices, plane, work| {
        let points = indices.iter().map(|&i| vertices[i]).collect();
        let boundary = hull(points, plane, work)?;
        visit(faces, &boundary, plane)
    })
}

pub(super) const MAX_WORK: usize = 1 << 22;

// Group intersecting triangles through welded vertices. Either winding is
// accepted. Share the work limit across all traversals and sorts in a pair.
pub(super) fn components(
    mesh: &CollisionMesh,
    mut hits: Vec<Option<Vec3>>,
    budget: &mut usize,
    mut visit: impl FnMut(&[usize], &[usize], Vec3, &mut usize) -> Option<()>,
) -> Option<()> {
    let mut visited = vec![usize::MAX; mesh.vertices().len()];
    let mut patch = Vec::new();
    let mut indices = Vec::new();
    for start in 0..hits.len() {
        let Some(plane) = hits[start].take() else {
            continue;
        };
        patch.clear();
        patch.push(start);
        indices.clear();
        let mut cursor = 0;
        while cursor < patch.len() {
            for i in mesh.faces()[patch[cursor]] {
                if visited[i] == start {
                    continue;
                }
                visited[i] = start;
                indices.push(i);
                let neighbors = mesh.vertex_faces(i);
                *budget = budget.checked_sub(neighbors.len())?;
                for &j in neighbors {
                    if hits[j]
                        .as_ref()
                        .is_some_and(|hit| plane.cross(*hit).norm() < 1e-10)
                    {
                        hits[j] = None;
                        patch.push(j);
                    }
                }
            }
            cursor += 1;
        }
        visit(&patch, &indices, plane, budget)?;
    }
    Some(())
}

// The deepest points form a convex support feature on this triangle.
// EPA chooses a representative when the support is not unique. Keep the
// SAT depth and project the single-precision choice onto the exact feature.
pub(super) fn deepest(
    contacts: &[Contact],
    triangle: &[Vec3; 3],
    contains: impl Fn(Vec3) -> bool,
    tol: f64,
    preferred: impl FnOnce() -> Option<Vec3>,
) -> Option<Contact> {
    let mut hit = *contacts.iter().min_by(|a, b| a.depth.total_cmp(&b.depth))?;
    let depth = hit.depth;
    let mut ties = contacts.iter().filter(|c| c.depth <= depth + tol);
    if !ties.any(|c| (c.point_a - hit.point_a).norm() > tol) {
        return Some(hit);
    }
    let tied = || contacts.iter().filter(|c| c.depth <= depth + tol);
    let mut center = hit.point_a;
    for (i, c) in tied().enumerate() {
        center += (c.point_a - center) / (i + 1) as f64;
    }
    let mut point = center;
    if let Some(p) = preferred().filter(|p| p.is_finite()) {
        let n = hit.normal;
        let projected = p - n * n.dot(p - hit.point_a);
        let q = projected + n * depth;
        let [a, b, c] = *triangle;
        let plane = (b - a).cross(c - a).normalized();
        if contains(q)
            && super::sphere::projection(triangle, [0, 1, 2], projected, plane)
                .is_some_and(|(_, delta)| delta.norm() <= tol)
        {
            point = projected;
        } else {
            // On an edge or at a corner the nearest point lies on a
            // segment between two tied vertices of the clipped polygon.
            let mut best = f64::INFINITY;
            for (i, x) in tied().enumerate() {
                for y in tied().skip(i + 1) {
                    let edge = y.point_a - x.point_a;
                    if edge.norm() <= tol {
                        continue;
                    }
                    let t = ((p - x.point_a).dot(edge) / edge.norm_squared()).clamp(0., 1.);
                    let candidate = x.point_a + t * edge;
                    let distance = (candidate - p).norm_squared();
                    if distance < best {
                        best = distance;
                        point = candidate;
                    }
                }
            }
        }
    }
    hit.point_a = point;
    hit.point_b = point + hit.normal * depth;
    Some(hit)
}
