//! Vertical ray intersections for SCM collision meshes, following
//! `chrono_vehicle/terrain/gpu/SCMRaycastGpuKernels.cu`.
use super::Grid;
use crate::{
    geometry::Aabb,
    math::{Frame, Vec3},
    surface::TriangleMesh,
};
use std::{ops::Range, sync::Arc};

const MAX_ELEMENTS: usize = 1 << 18;

/// An indexed triangle surface in body center-of-mass coordinates. Clones share geometry.
#[derive(Clone, Debug)]
pub struct Mesh {
    surface: Arc<TriangleMesh>,
    margin: f64,
    face_radii: Option<Arc<[f64]>>,
    // The envelope of a rounded mesh in metres, None for a plain one.
    envelope: Option<f64>,
}

impl Mesh {
    /// Supply up to 262,144 vertices and 262,144 nondegenerate triangles.
    /// Indices start at zero. The nonnegative collision margin is in metres.
    pub fn new(vertices: Vec<Vec3>, triangles: Vec<[usize; 3]>, margin: f64) -> Option<Self> {
        if vertices.len() > MAX_ELEMENTS
            || triangles.len() > MAX_ELEMENTS
            || !margin.is_finite()
            || margin < 0.
        {
            return None;
        }
        Some(Self {
            surface: Arc::new(TriangleMesh::new(vertices, triangles).ok()?),
            margin,
            face_radii: None,
            envelope: None,
        })
    }

    /// The mesh as `ChCollisionSystemBullet::RayHit` meets it: each face moved toward the ray
    /// origin (`cbtChTriangleShape::rayTest`), a cylinder around each edge and a sphere at each
    /// vertex, all with the radius `sweep + envelope`, and the hit moved back by `envelope` along the
    /// normal of the part that it meets. `sweep` is the swept-sphere radius of the collision mesh
    /// and `envelope` the envelope of its model, in metres. [`Self::new`] gives the hits of
    /// `EnableRaycastGpuReference`, which moves the hit of a face only. The limits are those of
    /// [`Self::new`]; without a radius the mesh is the plain one.
    pub fn rounded(
        vertices: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
        sweep: f64,
        envelope: f64,
    ) -> Option<Self> {
        if !(sweep >= 0. && envelope >= 0.) {
            return None;
        }
        let mesh = Mesh::new(vertices, triangles, sweep + envelope)?;
        if mesh.margin > 0. {
            return mesh.with_envelope(envelope);
        }
        Some(mesh)
    }

    /// The mesh as a rounded one with its margin as the radius, `envelope` of which is the envelope.
    pub(super) fn with_envelope(self, envelope: f64) -> Option<Self> {
        (self.face_radii.is_none() && self.margin > 0. && (0. ..=self.margin).contains(&envelope))
            .then_some(Mesh {
                envelope: Some(envelope),
                ..self
            })
    }

    pub fn vertices(&self) -> &[Vec3] {
        self.surface.vertices()
    }

    pub fn triangles(&self) -> &[[usize; 3]] {
        self.surface.faces()
    }

    /// Give each triangle a swept radius in metres, in triangle order.
    /// The reference ray cast adds the winning radius to the common margin
    /// after comparing raw crossings. Rounded Bullet meshes use a different
    /// intersection rule and cannot take this option.
    pub fn with_face_radii(mut self, radii: Vec<f64>) -> Option<Self> {
        if self.is_rounded()
            || radii.len() != self.triangles().len()
            || !radii
                .iter()
                .all(|&r| r >= 0. && (self.margin + r).is_finite())
        {
            return None;
        }
        self.face_radii = Some(radii.into());
        Some(self)
    }

    /// The optional swept radii supplied to [Self::with_face_radii].
    pub fn face_radii(&self) -> Option<&[f64]> {
        self.face_radii.as_deref()
    }

    /// The common margin, excluding any per-face radius.
    pub fn margin(&self) -> f64 {
        self.margin
    }

    /// True for a mesh of [`Self::rounded`] with a radius above zero.
    pub fn is_rounded(&self) -> bool {
        self.envelope.is_some()
    }

    /// The envelope of a rounded mesh in metres, which is a part of [`Self::margin`]; None for a plain mesh.
    pub fn envelope(&self) -> Option<f64> {
        self.envelope
    }

    /// Emit each upward ray crossing as (node, raw Z, corrected Z). The grid
    /// selects the lowest raw crossing before using its margin correction.
    pub(super) fn rasterize(
        &self,
        frame: Frame,
        grid: &Grid,
        remaining: &mut usize,
        mut emit: impl FnMut(usize, f64, f64),
    ) -> Option<()> {
        if let Some(envelope) = self.envelope {
            let (vertices, faces) = (self.vertices(), self.triangles());
            let r = self.margin;
            let world = project(vertices, faces, r, frame, grid, remaining)?;
            for face in faces {
                let corners = face.map(|id| world[id]);
                let [xs, ys] = padded_range(grid, corners, r)?;
                for y in ys {
                    let row = y.checked_mul(grid.columns)?;
                    for x in xs.clone() {
                        let index = row.checked_add(x)?;
                        if let Some((z, slope)) = rounded_entry(corners, r, grid.point(index)) {
                            let hit = z - envelope * slope;
                            if !hit.is_finite() {
                                return None;
                            }
                            emit(index, z, hit);
                        }
                    }
                }
            }
            return Some(());
        }
        rasterize_surface(
            self.vertices(),
            self.triangles(),
            |i| self.margin + self.face_radii().map_or(0., |r| r[i]),
            frame,
            grid,
            remaining,
            emit,
        )
    }
}

/// Node ranges below a triangle that is `pad` larger on every side.
fn padded_range(grid: &Grid, corners: [Vec3; 3], pad: f64) -> Option<[Range<usize>; 2]> {
    let mut bounds = Aabb::default();
    for p in corners {
        bounds.include(p);
    }
    let pad = Vec3::splat(pad);
    grid.range(bounds.min - pad, bounds.max + pad)
}

/// The vertices in grid axes. Takes all projected boxes out of the shared grid budget
/// before any triangle emits a hit, and leaves the budget intact on rejection.
fn project(
    vertices: &[Vec3],
    triangles: &[[usize; 3]],
    pad: f64,
    frame: Frame,
    grid: &Grid,
    remaining: &mut usize,
) -> Option<Vec<Vec3>> {
    if !frame.position.is_finite()
        || !frame.rotation.is_finite()
        || frame.rotation.norm() < f64::MIN_POSITIVE
    {
        return None;
    }
    let frame = Frame::new(frame.position, frame.rotation);
    let mut world = Vec::new();
    world.try_reserve_exact(vertices.len()).ok()?;
    for &v in vertices {
        let p = frame.transform_point(v);
        if !p.is_finite() {
            return None;
        }
        world.push(p);
    }

    let mut available = *remaining;
    for face in triangles {
        let [xs, ys] = padded_range(grid, face.map(|id| world[id]), pad)?;
        available = available.checked_sub(xs.len().checked_mul(ys.len())?)?;
    }
    *remaining = available;
    Some(world)
}

/// Height at which an upward ray at the XY of `ray` enters the solid of all points
/// within `r` of the triangle, and the Z part of the unit outward normal there.
fn rounded_entry(corners: [Vec3; 3], r: f64, ray: Vec3) -> Option<(f64, f64)> {
    let [a, b, c] = corners;
    let mut best = (f64::INFINITY, 0.);
    let mut meet = |z: f64, slope: f64| {
        if z < best.0 {
            best = (z, slope);
        }
    };
    let (ab, ac) = (b - a, c - a);
    // The face below the triangle: the ray, moved back by r along the normal, crosses
    // the triangle itself.
    let mut n = ab.cross(ac).normalized();
    if n.z > 0. {
        n = -n;
    }
    if n.z < -1e-9 {
        let p = ray - n * r - a;
        let signed = ab.x * ac.y - ab.y * ac.x;
        let u = (p.x * ac.y - p.y * ac.x) / signed;
        let v = (ab.x * p.y - ab.y * p.x) / signed;
        if u >= 0. && v >= 0. && u + v <= 1. {
            meet(a.z + u * ab.z + v * ac.z + n.z * r, n.z);
        }
    }
    for (p, q) in [(a, b), (b, c), (c, a)] {
        let edge = q - p;
        let w = Vec3::new(ray.x - p.x, ray.y - p.y, 0.);
        // |(w + s Z) x E|^2 = r^2 |E|^2
        let (c0, c1) = (w.cross(edge), Vec3::Z.cross(edge));
        let (aa, bb, ee) = (c1.dot(c1), c0.dot(c1), edge.dot(edge));
        let disc = bb * bb - aa * (c0.dot(c0) - r * r * ee);
        if aa > 0. && disc >= 0. {
            let s = (-bb - disc.sqrt()) / aa;
            let along = (w.dot(edge) + s * edge.z) / ee;
            if (0. ..=1.).contains(&along) {
                meet(p.z + s, (s - along * edge.z) / r);
            }
        }
        let height = r * r - w.dot(w);
        if height >= 0. {
            meet(p.z - height.sqrt(), -height.sqrt() / r);
        }
    }
    (best.0 < f64::INFINITY).then_some(best)
}

// The body's rigid collision surface and an optional SCM-specific override
// use the same projection. The rigid surface has zero collision margin.
pub(super) fn rasterize_surface(
    vertices: &[Vec3],
    triangles: &[[usize; 3]],
    margin: impl Fn(usize) -> f64,
    frame: Frame,
    grid: &Grid,
    remaining: &mut usize,
    mut emit: impl FnMut(usize, f64, f64),
) -> Option<()> {
    let world = project(vertices, triangles, 0., frame, grid, remaining)?;
    for (i, &face) in triangles.iter().enumerate() {
        let [a, b, c] = face.map(|id| world[id]);
        let [xs, ys] = padded_range(grid, [a, b, c], 0.)?;
        if xs.is_empty() || ys.is_empty() {
            continue;
        }
        let (ab, ac) = (b - a, c - a);
        let normal = ab.cross(ac);
        if !normal.is_finite() {
            return None;
        }
        // Möller–Trumbore with unit +Z direction. Both barycentric
        // numerators and the determinant use the same XY winding.
        if normal.z.abs() < 1e-9 {
            continue;
        }
        let inverse = 1. / normal.z;
        // The kernel orients the normal toward the ray origin below the
        // mesh, then adds the margin along that normal for either winding.
        let correction = margin(i) * normal.normalized().z.abs();
        for y in ys {
            let row = y.checked_mul(grid.columns)?;
            for x in xs.clone() {
                let index = row.checked_add(x)?;
                let p = grid.point(index) - a;
                let u = (p.x * ac.y - p.y * ac.x) * inverse;
                let v = (ab.x * p.y - ab.y * p.x) * inverse;
                if !u.is_finite() || !v.is_finite() {
                    return None;
                }
                // Keep shared edges covered after rotation and projection.
                const EPS: f64 = 32. * f64::EPSILON;
                if u < -EPS || v < -EPS || u + v > 1. + EPS {
                    continue;
                }
                let z = a.z + u * ab.z + v * ac.z;
                let corrected = z - correction;
                if !z.is_finite() || !corrected.is_finite() {
                    return None;
                }
                emit(index, z, corrected);
            }
        }
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::super::{primitive, MAX_TESTS};
    use super::*;
    use crate::{math::Quat, soil::Soil};

    fn grid() -> Grid {
        Grid::new(Vec3::new(-1., -1., 0.), 5, 4, 1., Soil::default()).unwrap()
    }

    // The solid of all points within r of a triangle, entered from below: the face moved by r along its normal, a
    // cylinder around an edge and a sphere at a vertex, for either winding.
    #[test]
    fn rounded_mesh_has_faces_cylinders_and_spheres() {
        let r = 0.1;
        let v = [Vec3::Z, Vec3::new(3., 0., 1.), Vec3::new(0., 3., 1.)];
        let entry = |v: [Vec3; 3], x: f64, y: f64| {
            rounded_entry(v, r, Vec3::new(x, y, 0.)).map(|hit| hit.0)
        };
        for corners in [v, [v[0], v[2], v[1]]] {
            for (x, y, z) in [
                (0.5, 0.5, 0.9),
                (1., -0.06, 1. - 0.08),
                (-0.06, 0., 1. - 0.08),
                (3.06, 0., 1. - 0.08),
            ] {
                assert!((entry(corners, x, y).unwrap() - z).abs() < 1e-14, "{x} {y}");
            }
            assert!(entry(corners, 1., -0.11).is_none());
            assert!(entry(corners, -0.08, -0.08).is_none());
        }
        // A face at 45 degrees is r / cos(45) lower, and a vertical one leaves its edges.
        let tilted = [Vec3::ZERO, Vec3::new(3., 0., 3.), Vec3::new(0., 3., 0.)];
        let z = entry(tilted, 1., 1.).unwrap();
        assert!((z - (1. - r * 2f64.sqrt())).abs() < 1e-14, "{z}");
        let upright = [Vec3::ZERO, Vec3::new(3., 0., 0.), Vec3::new(0., 0., 3.)];
        assert!((entry(upright, 1., 0.06).unwrap() + 0.08).abs() < 1e-15);
        // Without a radius the hits are those of the plain mesh.
        let mesh = Mesh::rounded(v.to_vec(), vec![[0, 1, 2]], 0., 0.).unwrap();
        assert!(!mesh.is_rounded() && mesh.envelope().is_none());
        for (sweep, envelope) in [(-r, r), (r, -r), (-r, 0.), (0., f64::NAN)] {
            assert!(Mesh::rounded(v.to_vec(), vec![[0, 1, 2]], sweep, envelope).is_none());
        }
    }

    // Rays of ChCollisionSystemBullet::RayHit at single triangles of a collision mesh, with and without an envelope. The
    // convex cast of Bullet stops within 1e-7 m of the surface.
    #[test]
    fn rounded_hits_match_the_compiled_rays() {
        const SWEEP: f64 = 0.005;
        const CAST: f64 = 1e-7;
        let mut mesh = None;
        let (mut hits, mut rays, mut largest) = ([0; 2], 0, 0_f64);
        for line in include_str!("../../tests/scm-rounded-rays.csv").lines() {
            let v: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
            if v[0] == 0. {
                let corners: Vec<Vec3> = v[4..]
                    .chunks(3)
                    .map(|p| Vec3::new(p[0], p[1], p[2]))
                    .collect();
                mesh = Some(Mesh::rounded(corners, vec![[0, 1, 2]], SWEEP, v[3]).unwrap());
                continue;
            }
            let mesh = mesh.as_ref().unwrap();
            let grid = Grid::new(Vec3::new(v[1], v[2], 0.), 1, 1, 1., Soil::default()).unwrap();
            let mut entry = (f64::INFINITY, 0.);
            let mut remaining = MAX_TESTS;
            mesh.rasterize(Frame::IDENTITY, &grid, &mut remaining, |_, raw, hit| {
                if raw < entry.0 {
                    entry = (raw, hit);
                }
            })
            .unwrap();
            rays += 1;
            assert_eq!(entry.0.is_finite(), v[3] == 1., "{line}");
            if v[3] == 1. {
                let error = (entry.1 - v[4]).abs();
                assert!(error < CAST, "{line}: {}", entry.1);
                largest = largest.max(error);
                hits[usize::from(mesh.envelope().unwrap() > 0.)] += 1;
            }
        }
        assert!(hits[0] > 200 && hits[1] > 400, "{rays} rays, {hits:?} hits");
        println!("{rays} rays, {hits:?} hits, largest {largest:e} m");
    }

    #[test]
    fn rigid_geometry_uses_ref_while_override_and_moment_arm_use_com() {
        use crate::{geometry::CollisionMesh, physics::Body};
        // Two grid nodes, one below COM and the other below REF.
        let vertices = vec![
            Vec3::new(-0.2, -0.2, -0.1),
            Vec3::new(0.2, -0.2, -0.1),
            Vec3::new(0., 0.2, -0.1),
        ];
        let surface = TriangleMesh::new(vertices.clone(), vec![[0, 1, 2]]).unwrap();
        let mut body = Body::new(1., Vec3::Z * 0.08).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        body.reference_to_com = Frame::new(-Vec3::Y, Quat::IDENTITY);
        body.mesh = Some(CollisionMesh::new(surface).unwrap());
        let run = |mut body: Body, mesh: Option<Mesh>, column: usize| {
            let mut terrain = Grid::new(Vec3::ZERO, 2, 1, 1., Soil::default()).unwrap();
            terrain.add_body(0, mesh, None).unwrap();
            let trial = terrain
                .trial(std::slice::from_mut(&mut body), 0.001)
                .unwrap();
            assert_eq!(trial.stats.active, 1);
            let (i, cell) = trial.updates[0];
            assert_eq!(i, column);
            assert!((cell.level + 0.02).abs() < 1e-12);
            let load = trial.loads[0];
            assert!(load.force.z > 0.);
            let arm = Vec3::X * (column as f64) - body.position;
            assert!((load.torque - arm.cross(load.force)).norm() < 1e-12);
        };
        run(body.clone(), None, 1);
        run(
            body.clone(),
            Some(Mesh::new(vertices, vec![[0, 1, 2]], 0.).unwrap()),
            0,
        );
        body.mesh = None;
        body.radius = 0.1;
        run(body, None, 1);
    }

    #[test]
    fn rotated_face_reports_both_heights_for_either_winding() {
        let pose = Frame::new(
            Vec3::new(0.25, 0.25, 6.),
            Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_4),
        );
        let vertices = vec![Vec3::ZERO, Vec3::X * (3. * 2_f64.sqrt()), Vec3::Y * 3.];
        for face in [[0, 1, 2], [0, 2, 1]] {
            let mesh = Mesh::new(vertices.clone(), vec![face], 0.2).unwrap();
            let mut hits = Vec::new();
            let mut remaining = MAX_TESTS;
            mesh.rasterize(pose, &grid(), &mut remaining, |i, z, adjusted| {
                hits.push((i, z, adjusted))
            })
            .unwrap();
            assert_eq!(hits.len(), 3);
            for ((i, z, adjusted), (index, expected)) in
                hits.into_iter().zip([(12, 5.25), (13, 4.25), (17, 5.25)])
            {
                assert_eq!(i, index);
                assert!((z - expected).abs() < 1e-12);
                assert!((adjusted - expected + 0.2 / 2_f64.sqrt()).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn edges_and_overlapping_layers_are_included_but_vertical_faces_are_skipped() {
        let vertices = vec![
            Vec3::new(0., 0., -3.),
            Vec3::new(2., 0., -3.),
            Vec3::new(0., 2., -3.),
            Vec3::new(0., 0., 4.),
            Vec3::new(2., 0., 4.),
            Vec3::new(0., 2., 4.),
        ];
        let mesh = Mesh::new(vertices, vec![[3, 4, 5], [0, 1, 3], [0, 2, 1]], 0.5).unwrap();
        let mut hits = Vec::new();
        let mut remaining = MAX_TESTS;
        mesh.rasterize(
            Frame::IDENTITY,
            &grid(),
            &mut remaining,
            |i, z, adjusted| hits.push((i, z, adjusted)),
        )
        .unwrap();
        assert_eq!(hits.len(), 12);
        for (row, expected) in hits.as_chunks::<6>().0.iter().zip([4., -3.]) {
            for (&hit, i) in row.iter().zip([6, 7, 8, 11, 12, 16]) {
                assert_eq!(hit, (i, expected, expected - 0.5));
            }
        }
        let distant = Frame::new(Vec3::X * 100., Quat::IDENTITY);
        mesh.rasterize(distant, &grid(), &mut remaining, |_, _, _| panic!())
            .unwrap();
    }

    #[test]
    fn validates_mesh_and_reuses_storage() {
        let vertices = vec![Vec3::ZERO, Vec3::X, Vec3::Y];
        let face = [0, 1, 2];
        let mesh = Mesh::new(vertices.clone(), vec![face], 0.05).unwrap();
        let copy = mesh.clone();
        assert_eq!(copy.vertices(), vertices);
        assert_eq!(copy.triangles(), [face]);
        assert_eq!(copy.margin(), 0.05);
        assert!(Arc::ptr_eq(&mesh.surface, &copy.surface));
        for triangles in [
            vec![],
            vec![[0, 0, 1]],
            vec![[0, 1, 3]],
            vec![face; MAX_ELEMENTS + 1],
        ] {
            assert!(Mesh::new(vertices.clone(), triangles, 0.).is_none());
        }
        for last in [Vec3::X * 2., Vec3::Z * f64::INFINITY] {
            assert!(Mesh::new(vec![Vec3::ZERO, Vec3::X, last], vec![face], 0.).is_none());
        }
        for margin in [-0.01, f64::NAN, f64::INFINITY] {
            assert!(Mesh::new(vertices.clone(), vec![face], margin).is_none());
        }
        let invalid = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.),
        };
        let mut remaining = MAX_TESTS;
        assert!(mesh
            .rasterize(invalid, &grid(), &mut remaining, |_, _, _| panic!())
            .is_none());
    }

    #[test]
    fn excessive_grid_work_is_rejected_before_emission() {
        let grid = Grid::new(Vec3::ZERO, 64, 64, 1., Soil::default()).unwrap();
        let mesh = Mesh::new(
            vec![Vec3::ZERO, Vec3::X * 64., Vec3::Y * 64.],
            vec![[0, 1, 2]; MAX_TESTS / (64 * 64) + 1],
            0.,
        )
        .unwrap();
        let mut remaining = MAX_TESTS;
        assert!(mesh
            .rasterize(Frame::IDENTITY, &grid, &mut remaining, |_, _, _| panic!())
            .is_none());
        assert_eq!(remaining, MAX_TESTS);
    }

    #[test]
    fn primitives_and_meshes_share_the_candidate_budget() {
        let grid = grid();
        let count = grid.columns * grid.rows;
        let mut remaining = 3 * count - 1;
        let mut body = crate::physics::Body::new(1., Vec3::ZERO).unwrap();
        body.radius = 10.;
        primitive::rasterize(&body, &grid, &mut remaining, |_, _| {}).unwrap();
        assert_eq!(remaining, 2 * count - 1);

        // Each triangle's box covers every node, including rays that miss.
        let mesh = Mesh::new(
            vec![
                Vec3::new(-5., -5., 0.),
                Vec3::new(4., -5., 0.),
                Vec3::new(-5., 4., 0.),
            ],
            vec![[0, 1, 2]; 2],
            0.,
        )
        .unwrap();
        assert!(mesh
            .rasterize(Frame::IDENTITY, &grid, &mut remaining, |_, _, _| panic!())
            .is_none());
        assert_eq!(remaining, 2 * count - 1);
        remaining += 1;
        mesh.rasterize(Frame::IDENTITY, &grid, &mut remaining, |_, _, _| {})
            .unwrap();
        assert_eq!(remaining, 0);
        assert!(primitive::rasterize(&body, &grid, &mut remaining, |_, _| panic!()).is_none());

        // A disjoint X range costs nothing, even when all rows overlap.
        body.position.x = 100.;
        primitive::rasterize(&body, &grid, &mut remaining, |_, _| panic!()).unwrap();
        mesh.rasterize(body.frame(), &grid, &mut remaining, |_, _, _| panic!())
            .unwrap();
        assert_eq!(remaining, 0);
    }
}
