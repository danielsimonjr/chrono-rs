//! Vertical ray intersections for SCM collision meshes, following
//! `chrono_vehicle/terrain/gpu/SCMRaycastGpuKernels.cu`.
use super::Grid;
use crate::{
    geometry::Aabb,
    math::{Frame, Vec3},
    surface::TriangleMesh,
};
use std::sync::Arc;

const MAX_ELEMENTS: usize = 1 << 18;

/// An indexed triangle surface in body center-of-mass coordinates. Clones share geometry.
#[derive(Clone, Debug)]
pub struct Mesh {
    surface: Arc<TriangleMesh>,
    margin: f64,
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
        })
    }

    pub fn vertices(&self) -> &[Vec3] {
        self.surface.vertices()
    }

    pub fn triangles(&self) -> &[[usize; 3]] {
        self.surface.faces()
    }

    pub fn margin(&self) -> f64 {
        self.margin
    }

    /// Emit each upward ray crossing as (node, raw Z, corrected Z). The grid
    /// selects the lowest raw crossing before using its margin correction.
    pub(super) fn rasterize(
        &self,
        frame: Frame,
        grid: &Grid,
        remaining: &mut usize,
        emit: impl FnMut(usize, f64, f64),
    ) -> Option<()> {
        rasterize_surface(
            self.vertices(),
            self.triangles(),
            self.margin,
            frame,
            grid,
            remaining,
            emit,
        )
    }
}

// The body's rigid collision surface and an optional SCM-specific override
// use the same projection. The rigid surface has zero collision margin.
pub(super) fn rasterize_surface(
    vertices: &[Vec3],
    triangles: &[[usize; 3]],
    margin: f64,
    frame: Frame,
    grid: &Grid,
    remaining: &mut usize,
    mut emit: impl FnMut(usize, f64, f64),
) -> Option<()> {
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

    // Reserve all projected boxes against the shared grid budget before
    // any triangle emits a hit. Leave the budget intact on rejection.
    let ranges = |face: [usize; 3]| {
        let mut bounds = Aabb::default();
        for id in face {
            bounds.include(world[id]);
        }
        grid.range(bounds.min, bounds.max)
    };
    let mut available = *remaining;
    for &face in triangles {
        let [xs, ys] = ranges(face)?;
        available = available.checked_sub(xs.len().checked_mul(ys.len())?)?;
    }
    if available == *remaining {
        return Some(());
    }
    *remaining = available;

    for &face in triangles {
        let [xs, ys] = ranges(face)?;
        if xs.is_empty() || ys.is_empty() {
            continue;
        }
        let [a, b, c] = face.map(|id| world[id]);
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
        let correction = margin * normal.normalized().z.abs();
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
