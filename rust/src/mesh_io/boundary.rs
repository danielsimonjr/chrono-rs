//! Tetrahedral exterior faces following ChMeshSurface::AddFacesFromBoundary.
//! Face identity is topological, using point IDs rather than proximity.

use super::{Error, MeshData};
use crate::math::Vec3;
use std::collections::{BTreeMap, BTreeSet};

fn sorted<const N: usize>(mut ids: [usize; N]) -> [usize; N] {
    ids.sort_unstable();
    ids
}

fn coordinates<const N: usize>(mesh: &MeshData, ids: [usize; N]) -> Result<[Vec3; N], Error> {
    if ids.iter().any(|&id| id >= mesh.points.len()) {
        return Err(Error::new(0, "point index out of range"));
    }
    let p = ids.map(|id| mesh.points[id]);
    if p.iter().any(|v| !v.is_finite()) {
        return Err(Error::new(0, "non-finite point coordinate"));
    }
    Ok(p)
}

// An edge link consists of the opposite edge in each incident tetrahedron.
// It must be a single path (boundary) or cycle (interior). Checking only the
// boundary would miss two separate closed rings around the same internal edge.
fn check_edge(link: &[[usize; 2]]) -> Result<(), Error> {
    if link.len() == 1 {
        return Ok(());
    }
    let mut neighbors: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for &[a, b] in link {
        neighbors.entry(a).or_default().push(b);
        neighbors.entry(b).or_default().push(a);
    }
    // Face incidence has already limited every vertex degree to at most two.
    let mut stack = vec![link[0][0]];
    while let Some(id) = stack.pop() {
        if let Some(adjacent) = neighbors.remove(&id) {
            stack.extend(adjacent);
        }
    }
    if neighbors.is_empty() {
        Ok(())
    } else {
        Err(Error::new(0, "non-manifold tetrahedral edge"))
    }
}

// Each oriented triangle defines a successor among its two incident edges
// at a vertex. The exterior triangles around each vertex must form one cycle.
fn check_boundary(faces: &[[usize; 3]]) -> Result<(), Error> {
    let mut next = BTreeMap::new();
    for &[a, b, c] in faces {
        for (v, from, to) in [(a, b, c), (b, c, a), (c, a, b)] {
            if next.insert((v, from), to).is_some() {
                return Err(Error::new(0, "non-manifold boundary edge"));
            }
        }
    }
    while let Some((&(v, start), _)) = next.first_key_value() {
        let mut edge = start;
        loop {
            edge = next
                .remove(&(v, edge))
                .ok_or_else(|| Error::new(0, "open boundary edge"))?;
            if edge == start {
                break;
            }
        }
        if next.first_key_value().is_some_and(|(&(id, _), _)| id == v) {
            return Err(Error::new(0, "disconnected boundary at vertex"));
        }
    }
    Ok(())
}

impl MeshData {
    /// Return all exterior tetrahedral faces, wound outward and sorted by
    /// their unordered node triples. Standalone triangles are ignored.
    /// Reject degenerate cells, inconsistent or duplicate face incidences,
    /// disconnected edge fans and pinched boundary vertices. This does not
    /// test for intersections between cells with unrelated point IDs.
    pub fn boundary(&self) -> Result<Vec<[usize; 3]>, Error> {
        let mut faces = BTreeMap::new();
        let mut links: BTreeMap<[usize; 2], Vec<[usize; 2]>> = BTreeMap::new();
        for &tet in &self.tetrahedra {
            let [a, b, c, d] = sorted(tet);
            let p = coordinates(self, [a, b, c, d])?;
            let (x, y, z) = (p[1] - p[0], p[2] - p[0], p[3] - p[0]);
            let det = x.dot(y.cross(z));
            let scale = x.norm().max(y.norm()).max(z.norm());
            if !det.is_finite() || det.abs() <= 16. * f64::EPSILON * scale.powi(3) {
                return Err(Error::new(0, "degenerate tetrahedron"));
            }
            // The oriented boundary of a simplex alternates signs upon
            // deleting successive vertices. Reverse all signs for det < 0.
            for (i, key) in [[b, c, d], [a, c, d], [a, b, d], [a, b, c]]
                .into_iter()
                .enumerate()
            {
                let forward = (det > 0.) == (i % 2 == 0);
                match faces.insert(key, Some(forward)) {
                    None => {}
                    Some(Some(winding)) if winding != forward => {
                        faces.insert(key, None);
                    }
                    Some(Some(_)) => {
                        return Err(Error::new(0, "duplicate or overlapping tetrahedra"))
                    }
                    Some(None) => return Err(Error::new(0, "non-manifold tetrahedral face")),
                }
            }
            for (e, other) in [([a, b], [c, d]), ([a, c], [b, d]), ([a, d], [b, c])] {
                links.entry(e).or_default().push(other);
                links.entry(other).or_default().push(e);
            }
        }
        for link in links.into_values() {
            check_edge(&link)?;
        }
        let mut exterior = Vec::new();
        for (mut ids, winding) in faces {
            if let Some(forward) = winding {
                if !forward {
                    ids.swap(1, 2);
                }
                exterior.push(ids);
            }
        }
        check_boundary(&exterior)?;
        Ok(exterior)
    }

    /// Assemble consistent nodal forces for uniform pressure on oriented
    /// linear triangles. Positive pressure acts opposite the supplied normal.
    /// Open face subsets are supported. Each point receives one force in N
    /// when points are in meters and pressure is in Pa.
    pub fn pressure_load(&self, faces: &[[usize; 3]], pressure: f64) -> Result<Vec<Vec3>, Error> {
        if !pressure.is_finite() {
            return Err(Error::new(0, "non-finite pressure"));
        }
        let mut forces = vec![Vec3::ZERO; self.points.len()];
        let mut seen = BTreeSet::new();
        for &face in faces {
            if !seen.insert(sorted(face)) {
                return Err(Error::new(0, "duplicate pressure face"));
            }
            let [a, b, c] = coordinates(self, face)?;
            let (u, v) = (b - a, c - a);
            let cross = u.cross(v);
            let area2 = cross.norm();
            if !area2.is_finite() || area2 <= 16. * f64::EPSILON * u.norm() * v.norm() {
                return Err(Error::new(0, "degenerate pressure face"));
            }
            // The integral of each linear shape function is area / 3.
            let nodal = cross * (-pressure / 6.);
            for id in face {
                forces[id] += nodal;
                if !forces[id].is_finite() {
                    return Err(Error::new(0, "pressure force overflow"));
                }
            }
        }
        Ok(forces)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pair() -> MeshData {
        MeshData {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Z],
            tetrahedra: vec![[0, 1, 2, 3], [0, 1, 2, 4]],
            ..MeshData::default()
        }
    }

    #[test]
    fn opposite_cell_windings_give_outward_faces_and_zero_net_pressure() {
        let mut mesh = pair();
        let faces = mesh.boundary().unwrap();
        assert_eq!(faces.len(), 6);
        for &face in &faces {
            assert_ne!(sorted(face), [0, 1, 2]);
            let [a, b, c] = face.map(|id| mesh.points[id]);
            let inside = Vec3::new(0.2, 0.2, 0.);
            assert!((b - a).cross(c - a).dot(inside - a) < 0.);
        }
        let load = mesh.pressure_load(&faces, 120.).unwrap();
        let mut resultant = Vec3::ZERO;
        let mut moment = Vec3::ZERO;
        for (&point, force) in mesh.points.iter().zip(load) {
            resultant += force;
            moment += point.cross(force);
        }
        assert!(resultant.norm() < 1e-12 && moment.norm() < 1e-12);
        mesh.tetrahedra.reverse();
        mesh.tetrahedra[0].swap(1, 2);
        assert_eq!(mesh.boundary().unwrap(), faces);
    }

    #[test]
    fn pressure_on_a_face_and_its_reversal() {
        let mesh = pair();
        let pressure = mesh.pressure_load(&[[1, 2, 3]], 12.).unwrap();
        let expected = Vec3::new(-2., -2., -2.);
        assert_eq!(
            pressure,
            [Vec3::ZERO, expected, expected, expected, Vec3::ZERO]
        );
        assert_eq!(pressure, mesh.pressure_load(&[[1, 3, 2]], -12.).unwrap());
        assert!(mesh.pressure_load(&[[0, 1, 2], [2, 0, 1]], 1.).is_err());
        assert!(mesh.pressure_load(&[[0, 1, 0]], 1.).is_err());
        assert!(mesh.pressure_load(&[[0, 1, usize::MAX]], 1.).is_err());
        assert!(mesh.pressure_load(&[], f64::NAN).is_err());
    }

    #[test]
    fn rejects_bad_cells_and_three_cells_per_face() {
        let mut mesh = pair();
        mesh.points.push(Vec3::Z * 2.);
        for cell in [[0, 1, 2, 5], [0, 1, 2, 9], [0, 1, 3, 5], [1, 2, 3, 0]] {
            mesh.tetrahedra.push(cell);
            assert_eq!(mesh.boundary().unwrap_err().line, 0);
            mesh.tetrahedra.pop();
        }
        mesh.tetrahedra[1] = [0, 1, 2, 5];
        assert!(mesh.boundary().is_err());
        mesh.tetrahedra[1] = [1, 2, 3, 0];
        assert!(mesh.boundary().is_err());
    }

    #[test]
    fn rejects_disconnected_edge_and_vertex_fans() {
        let mut mesh = pair();
        mesh.points.extend([-Vec3::X, -Vec3::Y]);
        mesh.tetrahedra[1] = [0, 1, 6, 4];
        assert!(mesh.boundary().is_err());
        mesh.tetrahedra[1] = [0, 5, 6, 4];
        assert!(mesh.boundary().is_err());
    }
}
