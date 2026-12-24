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

// Check shared edges independent of orientation. A midside node belongs to
// exactly one topological edge and cannot also serve as a corner.
#[derive(Default)]
struct Midpoints {
    edges: BTreeMap<[usize; 2], usize>,
    owners: BTreeMap<usize, [usize; 2]>,
    corners: BTreeSet<usize>,
}

impl Midpoints {
    fn insert(&mut self, a: usize, b: usize, mid: usize) -> Result<(), Error> {
        let edge = sorted([a, b]);
        self.corners.extend(edge);
        if a == b
            || self.corners.contains(&mid)
            || self.owners.contains_key(&a)
            || self.owners.contains_key(&b)
            || self.edges.insert(edge, mid).is_some_and(|old| old != mid)
            || self.owners.insert(mid, edge).is_some_and(|old| old != edge)
        {
            return Err(Error::new(0, "inconsistent quadratic midside node"));
        }
        Ok(())
    }
}

// The six Lagrange shapes use corner order (a,b,c) and edge order (ab,bc,ca).
// Differentiation is with respect to b and c, with a = 1 - b - c.
fn quadratic_sample(p: &[Vec3; 6], [a, b, c]: [f64; 3]) -> ([f64; 6], Vec3) {
    let shape = [
        a * (2. * a - 1.),
        b * (2. * b - 1.),
        c * (2. * c - 1.),
        4. * a * b,
        4. * b * c,
        4. * c * a,
    ];
    // Subtract p[0] before differentiating for translation invariance.
    let db =
        (p[1] - p[0]) * (4. * b - 1.) + (p[3] - p[0]) * (4. * (a - b)) + (p[4] - p[5]) * (4. * c);
    let dc =
        (p[2] - p[0]) * (4. * c - 1.) + (p[5] - p[0]) * (4. * (a - c)) + (p[4] - p[3]) * (4. * b);
    (shape, db.cross(dc))
}

impl MeshData {
    fn quadratic_edges(&self) -> Result<Midpoints, Error> {
        let mut mids = Midpoints::default();
        for &ids in &self.quadratic {
            coordinates(self, ids)?;
            let [a, b, c, d, ab, bc, ca, ad, bd, cd] = ids;
            for (i, j, mid) in [
                (a, b, ab),
                (b, c, bc),
                (c, a, ca),
                (a, d, ad),
                (b, d, bd),
                (c, d, cd),
            ] {
                mids.insert(i, j, mid)?;
            }
        }
        Ok(mids)
    }

    /// Place each midside node at the midpoint of its corner edge. This
    /// changes geometry but retains the ten-node displacement interpolation.
    pub fn straighten_edges(&mut self) -> Result<(), Error> {
        if self.quadratic.is_empty() || !self.tetrahedra.is_empty() || !self.triangles.is_empty() {
            return Err(Error::new(0, "expected a quadratic tetrahedral mesh"));
        }
        for ([i, j], mid) in self.quadratic_edges()?.edges {
            self.points[mid] = self.points[i] * 0.5 + self.points[j] * 0.5;
        }
        Ok(())
    }

    /// Return all exterior tetrahedral faces, wound outward and sorted by
    /// their unordered node triples. Standalone triangles are ignored.
    /// Reject degenerate cells, inconsistent or duplicate face incidences,
    /// disconnected edge fans and pinched boundary vertices. This does not
    /// test for intersections between cells with unrelated point IDs.
    pub fn boundary(&self) -> Result<Vec<[usize; 3]>, Error> {
        if !self.quadratic.is_empty() {
            return Err(Error::new(
                0,
                "quadratic tetrahedra require quadratic_boundary",
            ));
        }
        self.boundary_corners(self.tetrahedra.iter().copied())
    }

    /// Extract the exterior of a quadratic tetrahedral mesh. Return outward
    /// corners (a,b,c), followed by the midside nodes on ab, bc and ca.
    /// Mixing linear and quadratic volume elements is unsupported.
    pub fn quadratic_boundary(&self) -> Result<Vec<[usize; 6]>, Error> {
        if !self.tetrahedra.is_empty() {
            return Err(Error::new(0, "linear tetrahedra require boundary"));
        }
        let mids = self.quadratic_edges()?;
        let cells = self.quadratic.iter().map(|t| [t[0], t[1], t[2], t[3]]);
        let exterior = self.boundary_corners(cells)?;
        let edges = mids.edges;
        Ok(exterior
            .into_iter()
            .map(|[a, b, c]| {
                [
                    a,
                    b,
                    c,
                    edges[&sorted([a, b])],
                    edges[&sorted([b, c])],
                    edges[&sorted([c, a])],
                ]
            })
            .collect())
    }

    fn boundary_corners(
        &self,
        cells: impl Iterator<Item = [usize; 4]>,
    ) -> Result<Vec<[usize; 3]>, Error> {
        let mut faces = BTreeMap::new();
        let mut links: BTreeMap<[usize; 2], Vec<[usize; 2]>> = BTreeMap::new();
        for tet in cells {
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

    /// Consistent pressure forces on oriented, six-node triangular faces.
    /// Positive pressure acts inward. Supply corners then midsides as returned
    /// by [Self::quadratic_boundary]. Curved faces use the local area vector
    /// at each quadrature point. The shape times the area vector has degree
    /// four, so the six-point Dunavant rule integrates it exactly.
    pub fn quadratic_pressure_load(
        &self,
        faces: &[[usize; 6]],
        pressure: f64,
    ) -> Result<Vec<Vec3>, Error> {
        if !pressure.is_finite() {
            return Err(Error::new(0, "non-finite pressure"));
        }
        let mut forces = vec![Vec3::ZERO; self.points.len()];
        self.integrate_quadratic(faces, |face, shape, area, weight| {
            for (id, value) in face.into_iter().zip(shape) {
                forces[id] += area * (-pressure * weight * value);
            }
        })?;
        if forces.iter().any(|f| !f.is_finite()) {
            return Err(Error::new(0, "pressure force overflow"));
        }
        Ok(forces)
    }

    /// Integrate uniform scalar flux over six-node triangles. Positive flux
    /// enters the body regardless of winding. The six-point rule samples
    /// the true local area, approximating the integral on curved surfaces.
    /// On a triangle with edge nodes at the midpoints, the three midside nodes each receive one third
    /// of the total source and the corners receive zero.
    pub fn quadratic_surface_flux(
        &self,
        faces: &[[usize; 6]],
        flux: f64,
    ) -> Result<Vec<f64>, Error> {
        if !flux.is_finite() {
            return Err(Error::new(0, "non-finite flux"));
        }
        self.quadratic_flux(faces, |area, weight| area.norm() * (flux * weight))
    }

    /// Integrate a uniform world flux vector on six-node triangles.
    /// For heat flux q in W/m² and outward winding, positive nodal power
    /// enters the body. The local density is `-q · n`. Reversing a face
    /// reverses its contribution. The six-point rule integrates the product
    /// of the quadratic shape and the oriented area vector exactly, even
    /// on a curved face. Supply corners then midsides as in [Self::quadratic_boundary].
    pub fn quadratic_directional_flux(
        &self,
        faces: &[[usize; 6]],
        flux: Vec3,
    ) -> Result<Vec<f64>, Error> {
        if !flux.is_finite() {
            return Err(Error::new(0, "non-finite flux"));
        }
        self.quadratic_flux(faces, |area, weight| -area.dot(flux) * weight)
    }

    fn quadratic_flux(
        &self,
        faces: &[[usize; 6]],
        density: impl Fn(Vec3, f64) -> f64,
    ) -> Result<Vec<f64>, Error> {
        let mut sources = vec![0.0; self.points.len()];
        self.integrate_quadratic(faces, |face, shape, area, weight| {
            let power = density(area, weight);
            for (id, value) in face.into_iter().zip(shape) {
                sources[id] += power * value;
            }
        })?;
        if sources.iter().any(|s| !s.is_finite()) {
            return Err(Error::new(0, "surface flux overflow"));
        }
        Ok(sources)
    }

    fn integrate_quadratic(
        &self,
        faces: &[[usize; 6]],
        mut add: impl FnMut([usize; 6], [f64; 6], Vec3, f64),
    ) -> Result<(), Error> {
        let mut seen = BTreeSet::new();
        let mut mids = Midpoints::default();
        for &face in faces {
            let p = coordinates(self, face)?;
            let [a, b, c, ab, bc, ca] = face;
            if !seen.insert(sorted([a, b, c])) {
                return Err(Error::new(0, "duplicate surface face"));
            }
            mids.insert(a, b, ab)?;
            mids.insert(b, c, bc)?;
            mids.insert(c, a, ca)?;
            let normal = (p[1] - p[0]).cross(p[2] - p[0]);
            let size = normal.norm();
            if !size.is_finite()
                || size <= 16. * f64::EPSILON * (p[1] - p[0]).norm() * (p[2] - p[0]).norm()
            {
                return Err(Error::new(0, "degenerate surface face"));
            }
            let normal = normal / size;
            // Repeated barycentric coordinate and weight on a triangle
            // of area 1/2, three permutations per row.
            for (u, w) in [
                (0.445948490915965, 0.11169079483900573),
                (0.091576213509771, 0.054975871827660935),
            ] {
                let v = 1. - 2. * u;
                for bary in [[v, u, u], [u, v, u], [u, u, v]] {
                    let (shape, area) = quadratic_sample(&p, bary);
                    if !area.is_finite() || area.dot(normal) <= 16. * f64::EPSILON * size {
                        return Err(Error::new(0, "folded or degenerate surface face"));
                    }
                    add(face, shape, area, w);
                }
            }
        }
        Ok(())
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
        self.integrate_linear(faces, |id, cross, _| {
            forces[id] += cross * (-pressure / 6.);
        })?;
        if forces.iter().any(|f| !f.is_finite()) {
            return Err(Error::new(0, "pressure force overflow"));
        }
        Ok(forces)
    }

    /// Integrate a uniform scalar flux per unit area over linear triangles.
    /// Positive flux enters the body regardless of winding. A heat flux in
    /// W/m² and coordinates in m give a vector of nodal powers in W.
    pub fn surface_flux(&self, faces: &[[usize; 3]], flux: f64) -> Result<Vec<f64>, Error> {
        if !flux.is_finite() {
            return Err(Error::new(0, "non-finite flux"));
        }
        self.linear_flux(faces, |_, area2| area2 * (flux / 6.))
    }

    /// Integrate a uniform world flux vector q over oriented linear triangles.
    /// With outward winding, `-q · n` is the incoming flux density.
    /// A heat flux in W/m² returns nodal powers in W. See [Self::surface_flux]
    /// for an orientation-independent scalar normal flux.
    pub fn directional_flux(&self, faces: &[[usize; 3]], flux: Vec3) -> Result<Vec<f64>, Error> {
        if !flux.is_finite() {
            return Err(Error::new(0, "non-finite flux"));
        }
        self.linear_flux(faces, |cross, _| -cross.dot(flux) / 6.)
    }

    fn linear_flux(
        &self,
        faces: &[[usize; 3]],
        density: impl Fn(Vec3, f64) -> f64,
    ) -> Result<Vec<f64>, Error> {
        let mut sources = vec![0.0; self.points.len()];
        self.integrate_linear(faces, |id, cross, area2| {
            sources[id] += density(cross, area2);
        })?;
        if sources.iter().any(|s| !s.is_finite()) {
            return Err(Error::new(0, "surface flux overflow"));
        }
        Ok(sources)
    }

    fn integrate_linear(
        &self,
        faces: &[[usize; 3]],
        mut add: impl FnMut(usize, Vec3, f64),
    ) -> Result<(), Error> {
        let mut seen = BTreeSet::new();
        for &face in faces {
            if !seen.insert(sorted(face)) {
                return Err(Error::new(0, "duplicate surface face"));
            }
            let [a, b, c] = coordinates(self, face)?;
            let (u, v) = (b - a, c - a);
            let cross = u.cross(v);
            let area2 = cross.norm();
            if !area2.is_finite() || area2 <= 16. * f64::EPSILON * u.norm() * v.norm() {
                return Err(Error::new(0, "degenerate surface face"));
            }
            // The integral of each linear shape function is area / 3.
            for id in face {
                add(id, cross, area2);
            }
        }
        Ok(())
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

    fn quadratic_pair() -> MeshData {
        let mut mesh = pair();
        mesh.tetrahedra.clear();
        for (i, j) in [
            (0, 1),
            (1, 2),
            (2, 0),
            (0, 3),
            (1, 3),
            (2, 3),
            (0, 4),
            (1, 4),
            (2, 4),
        ] {
            mesh.points.push((mesh.points[i] + mesh.points[j]) * 0.5);
        }
        mesh.quadratic = vec![
            [0, 1, 2, 3, 5, 6, 7, 8, 9, 10],
            [0, 1, 2, 4, 5, 6, 7, 11, 12, 13],
        ];
        mesh
    }

    #[test]
    fn quadratic_exterior_preserves_edge_order_and_cancels_shared_faces() {
        let mesh = quadratic_pair();
        assert!(mesh.boundary().is_err());
        let faces = mesh.quadratic_boundary().unwrap();
        assert_eq!(faces.len(), 6);
        for face in &faces {
            let [a, b, c, ab, bc, ca] = face.map(|i| mesh.points[i]);
            assert_eq!(ab, (a + b) * 0.5);
            assert_eq!(bc, (b + c) * 0.5);
            assert_eq!(ca, (c + a) * 0.5);
            assert!((b - a).cross(c - a).dot(Vec3::new(0.2, 0.2, 0.) - a) < 0.);
        }
        let load = mesh
            .quadratic_pressure_load(&[[0, 1, 2, 5, 6, 7]], 12.)
            .unwrap();
        for &f in &load[..3] {
            assert!(f.norm() < 1e-12);
        }
        for &f in &load[5..8] {
            assert!((f + 2. * Vec3::Z).norm() < 1e-12);
        }
    }

    #[test]
    fn curved_pressure_integrates_varying_normal_and_balances_closed_surface() {
        let mut mesh = quadratic_pair();
        mesh.quadratic.truncate(1);
        let h = 0.1;
        mesh.points[5].z = h;
        // z(x,y) = 4 h x (1-x-y). Integrate p (dz/dx,dz/dy,-1).
        let face = [0, 1, 2, 5, 6, 7];
        let load = mesh.quadratic_pressure_load(&[face], 12.).unwrap();
        let sum = load.iter().fold(Vec3::ZERO, |acc, &f| acc + f);
        assert!((sum - Vec3::new(0., -8. * h, -6.)).norm() < 1e-12);
        let reverse = mesh
            .quadratic_pressure_load(&[[0, 2, 1, 7, 6, 5]], -12.)
            .unwrap();
        for (a, b) in load.into_iter().zip(reverse) {
            assert!((a - b).norm() < 1e-12);
        }
        let faces = mesh.quadratic_boundary().unwrap();
        let forces = mesh.quadratic_pressure_load(&faces, 12.).unwrap();
        let mut total = Vec3::ZERO;
        let mut moment = Vec3::ZERO;
        for (&p, f) in mesh.points.iter().zip(forces) {
            total += f;
            moment += p.cross(f);
        }
        assert!(total.norm() < 1e-12 && moment.norm() < 1e-12);
    }

    #[test]
    fn rejects_inconsistent_midsides_and_mixed_volume_elements() {
        let mut mesh = quadratic_pair();
        mesh.points.push(mesh.points[5]);
        mesh.quadratic[1][4] = 14;
        assert!(mesh.quadratic_boundary().is_err());
        mesh.quadratic[1][4] = 5;
        mesh.tetrahedra.push([0, 1, 2, 3]);
        assert!(mesh.quadratic_boundary().is_err());
        assert!(mesh.boundary().is_err());
        let face = [0, 1, 2, 5, 6, 7];
        assert!(mesh.quadratic_pressure_load(&[face, face], 1.).is_err());
        assert!(mesh
            .quadratic_pressure_load(&[face, [1, 0, 3, 14, 8, 9]], 1.)
            .is_err());
        assert!(mesh
            .quadratic_pressure_load(&[[0, 1, 2, 0, 6, 7]], 1.)
            .is_err());
        assert!(mesh
            .quadratic_pressure_load(&[[0, 1, 2, 5, 6, 99]], 1.)
            .is_err());
        assert!(mesh.quadratic_pressure_load(&[face], f64::NAN).is_err());
    }

    #[test]
    fn linear_flux_conserves_total_power_independent_of_winding() {
        let mesh = pair();
        let power = mesh.surface_flux(&[[0, 1, 2], [0, 1, 3]], 12.).unwrap();
        assert_eq!(power, [4., 4., 2., 2., 0.]);
        assert_eq!(power.iter().sum::<f64>(), 12.);
        let cooling = mesh.surface_flux(&[[0, 2, 1], [3, 1, 0]], -12.).unwrap();
        for (a, b) in power.iter().zip(cooling) {
            assert_eq!(*a, -b);
        }
        let faces = mesh.boundary().unwrap();
        let total: f64 = mesh.surface_flux(&faces, 3.).unwrap().iter().sum();
        assert!((total - 3. * (2. + 3_f64.sqrt())).abs() < 1e-12);
        assert!(mesh.surface_flux(&[[0, 1, 2], [2, 1, 0]], 1.).is_err());
        assert!(mesh.surface_flux(&[[0, 1, 0]], 1.).is_err());
        assert!(mesh.surface_flux(&[], f64::NAN).is_err());
    }

    #[test]
    fn quadratic_flux_matches_linear_total_on_straight_faces() {
        let mesh = quadratic_pair();
        let face = [0, 1, 2, 5, 6, 7];
        let sources = mesh.quadratic_surface_flux(&[face], 12.).unwrap();
        for &power in &sources[..3] {
            assert!(power.abs() < 1e-12);
        }
        for &power in &sources[5..8] {
            assert!((power - 2.).abs() < 1e-12);
        }
        let faces = mesh.quadratic_boundary().unwrap();
        let total: f64 = mesh
            .quadratic_surface_flux(&faces, -3.)
            .unwrap()
            .iter()
            .sum();
        assert!((total + 3. * (2. + 3_f64.sqrt())).abs() < 1e-12);
        assert!(mesh.quadratic_surface_flux(&[face, face], 1.).is_err());
        assert!(mesh.quadratic_surface_flux(&[face], f64::INFINITY).is_err());
        assert!(mesh
            .quadratic_surface_flux(&[[0, 1, 2, 0, 6, 7]], 1.)
            .is_err());
    }

    #[test]
    fn curved_flux_uses_local_area_and_ignores_winding() {
        let mut mesh = quadratic_pair();
        // z = k x²/2, area = integral from 0 to 1 of (1-x) sqrt(1+k² x²).
        let k: f64 = 0.2;
        mesh.points[1].z = k / 2.;
        mesh.points[5].z = k / 8.;
        mesh.points[6].z = k / 8.;
        let end = (1. + k * k).sqrt();
        let area = (end + k.asinh() / k) / 2. - (end.powi(3) - 1.) / (3. * k * k);
        let heating = mesh
            .quadratic_surface_flux(&[[0, 1, 2, 5, 6, 7]], 1.)
            .unwrap();
        let cooling = mesh
            .quadratic_surface_flux(&[[0, 2, 1, 7, 6, 5]], -1.)
            .unwrap();
        assert!((heating.iter().sum::<f64>() - area).abs() < 1e-8);
        for (a, b) in heating.iter().zip(cooling) {
            assert!((a + b).abs() < 1e-12);
        }
    }
}
