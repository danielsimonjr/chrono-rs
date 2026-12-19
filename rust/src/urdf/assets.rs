//! Resolve URDF collision meshes from caller-supplied triangle data.
use super::{Result, Robot, Shape};
use crate::{geometry::CollisionMesh, math::Vec3, surface::TriangleMesh};
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::Arc,
};

use super::collision::MAX_MESH_SAMPLES;

// Retain source samples once per file so a public Shape edited after
// attachment cannot be paired with incompatible triangle connectivity.
type Scale = [u64; 3];

fn key(p: Vec3) -> Scale {
    [p.x, p.y, p.z].map(|v| if v == 0. { 0 } else { v.to_bits() })
}

#[derive(Clone, Debug)]
struct Asset {
    samples: Arc<[Vec3]>,
    scaled: BTreeMap<Scale, CollisionMesh>,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Surfaces(BTreeMap<String, Asset>);

impl Surfaces {
    // Called only after all ground-sampling checks pass. Replacing an
    // attachment always discards its previous topology, even if the new
    // mesh has identical vertex samples but too many faces for contact.
    fn replace(
        &mut self,
        filename: &str,
        live: &BTreeSet<(&str, Scale)>,
        scales: &[Vec3],
        samples: &[Vec3],
        faces: &[[usize; 3]],
    ) {
        let mut vertices_left = MAX_MESH_SAMPLES;
        let mut faces_left = MAX_MESH_SAMPLES;
        self.0.retain(|name, asset| {
            asset.scaled.retain(|scale, mesh| {
                if !live.contains(&(name.as_str(), *scale)) {
                    return false;
                }
                vertices_left -= mesh.vertices().len();
                faces_left -= mesh.faces().len();
                true
            });
            !asset.scaled.is_empty()
        });
        if faces.is_empty() || samples.len() > CollisionMesh::MAX_ELEMENTS {
            return;
        }
        let mut scaled = BTreeMap::new();
        // Bound construction work even when an extreme scale degenerates
        // only the last of many triangles. Failed attempts spend this
        // call's work allowance but do not permanently reserve storage.
        for &scale in scales {
            if samples.len() > vertices_left || faces.len() > faces_left {
                break;
            }
            vertices_left -= samples.len();
            faces_left -= faces.len();
            let vertices = samples
                .iter()
                .map(|p| Vec3::new(p.x * scale.x, p.y * scale.y, p.z * scale.z))
                .collect();
            // Preserve the face indices. A reflection reverses the front
            // side used for mesh pairs. Primitive contacts remain two-sided.
            let Some(mesh) = TriangleMesh::new(vertices, faces.to_vec())
                .ok()
                .and_then(CollisionMesh::new)
            else {
                continue;
            };
            if mesh.vertices().len() == samples.len() {
                scaled.insert(key(scale), mesh);
            }
        }
        if !scaled.is_empty() {
            self.0.insert(
                filename.to_owned(),
                Asset {
                    samples: Arc::from(samples),
                    scaled,
                },
            );
        }
    }
}

impl Robot {
    pub(super) fn collision_mesh(&self, shape: &Shape) -> Option<&CollisionMesh> {
        let Shape::Mesh {
            filename,
            scale,
            vertices,
        } = shape
        else {
            return None;
        };
        let asset = self.surfaces.0.get(filename)?;
        let mesh = asset.scaled.get(&key(*scale))?;
        (vertices.as_slice() == asset.samples.as_ref()).then_some(mesh)
    }

    /// Attach or replace all collision meshes with this exact URDF filename.
    /// No file or package lookup is performed. Return the number of distinct
    /// positions per instance, ordered by first encounter in the face list.
    ///
    /// Positions remain in asset coordinates. Each instance applies its own
    /// scale and origin when sampled. The robot may hold at most 250,000
    /// samples across all mesh instances. Errors leave every instance intact.
    ///
    /// Also retain indexed surfaces for rigid contact when possible. Equal
    /// scales share geometry. Up to 250,000 vertices and 250,000 faces can be
    /// retained across unique file/scale pairs. Oversized or degenerate
    /// scaled surfaces still support ground sampling. Scales are processed
    /// in collider order, with the same limits on attempted construction.
    pub fn attach_mesh(&mut self, filename: &str, mesh: &TriangleMesh) -> Result<usize> {
        let mut available = MAX_MESH_SAMPLES;
        let mut instances = 0;
        let mut scales = Vec::new();
        let mut distinct = BTreeSet::new();
        let mut live = BTreeSet::new();
        let mut largest = Vec3::ZERO;
        for collider in self.links.iter().flat_map(|link| &link.collisions) {
            if let Shape::Mesh {
                filename: name,
                scale,
                vertices,
            } = &collider.shape
            {
                if name != filename {
                    available = available
                        .checked_sub(vertices.len())
                        .ok_or("mesh sample limit exceeded")?;
                    if self.collision_mesh(&collider.shape).is_some() {
                        live.insert((name.as_str(), key(*scale)));
                    }
                    continue;
                }
                super::collision::validate_scale(*scale)?;
                if distinct.insert(key(*scale)) {
                    scales.push(*scale);
                }
                instances += 1;
                largest.x = largest.x.max(scale.x.abs());
                largest.y = largest.y.max(scale.y.abs());
                largest.z = largest.z.max(scale.z.abs());
            }
        }
        if instances == 0 {
            return Err("no collision mesh with that filename".into());
        }

        // TriangleMesh guarantees finite coordinates and valid face indices.
        // Exact positions may be repeated across texture seams or STL facets.
        let limit = available / instances;
        let mut seen = BTreeMap::new();
        let mut samples = Vec::new();
        let keep_faces = mesh.faces().len() <= CollisionMesh::MAX_ELEMENTS;
        let mut faces = Vec::new();
        for face in mesh.faces() {
            let mut remapped = [0; 3];
            for (dst, &index) in remapped.iter_mut().zip(face) {
                let p = mesh.vertices()[index];
                let id = *seen.entry(key(p)).or_insert(samples.len());
                if id == samples.len() {
                    if samples.len() >= limit {
                        return Err("mesh sample limit exceeded".into());
                    }
                    if !Vec3::new(p.x * largest.x, p.y * largest.y, p.z * largest.z).is_finite() {
                        return Err("scaled collision mesh vertex overflow".into());
                    }
                    samples.push(p);
                }
                *dst = id;
            }
            if keep_faces {
                faces.push(remapped);
            }
        }
        self.surfaces
            .replace(filename, &live, &scales, &samples, &faces);

        for collider in self.links.iter_mut().flat_map(|link| &mut link.collisions) {
            if let Shape::Mesh {
                filename: name,
                vertices,
                ..
            } = &mut collider.shape
            {
                if name == filename {
                    vertices.clone_from(&samples);
                }
            }
        }
        Ok(samples.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = "package://parts/a.obj";

    fn robot() -> Robot {
        Robot::parse(r#"<robot name="assembly">
            <link name="a">
                <collision><geometry><mesh filename="package://parts/a.obj"/></geometry></collision>
                <collision><geometry><mesh filename="a.obj"/></geometry></collision>
            </link>
            <link name="b">
                <collision><geometry><mesh filename="package://parts/a.obj" scale="2 3 4"/></geometry></collision>
            </link>
            <joint name="weld" type="fixed"><parent link="a"/><child link="b"/></joint>
        </robot>"#).unwrap()
    }

    fn samples(robot: &Robot, link: usize, collider: usize) -> &[Vec3] {
        let Shape::Mesh { vertices, .. } = &robot.links[link].collisions[collider].shape else {
            panic!("expected mesh");
        };
        vertices
    }

    fn surface(robot: &Robot, link: usize, collider: usize) -> Option<&CollisionMesh> {
        robot.collision_mesh(&robot.links[link].collisions[collider].shape)
    }

    fn repeated(faces: usize) -> TriangleMesh {
        TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]; faces]).unwrap()
    }

    #[test]
    fn only_referenced_positions_in_face_order_match_exact_filenames() {
        let mut robot = robot();
        let near = Vec3::new(1e-12, 0., 0.);
        let mesh = TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, -Vec3::ZERO, near, Vec3::Z],
            vec![[1, 2, 0], [3, 4, 2]],
        )
        .unwrap();
        assert_eq!(robot.attach_mesh(FILE, &mesh).unwrap(), 4);
        for id in 0..2 {
            assert_eq!(samples(&robot, id, 0), [Vec3::X, Vec3::Y, Vec3::ZERO, near]);
        }
        assert!(samples(&robot, 0, 1).is_empty());
        let retained = surface(&robot, 0, 0).unwrap();
        assert_eq!(retained.vertices(), samples(&robot, 0, 0));
        assert_eq!(retained.faces(), [[0, 1, 2], [2, 3, 1]]);
        assert!(surface(&robot, 0, 1).is_none());
        assert!(robot.attach_mesh("A.obj", &mesh).is_err());
    }

    #[test]
    fn nonuniform_reflected_scales_share_only_matching_geometry() {
        let mut robot = robot();
        let mut reflected = robot.links[1].collisions[0].clone();
        let Shape::Mesh { scale, .. } = &mut reflected.shape else {
            unreachable!()
        };
        scale.x = -2.;
        robot.links[0].collisions.push(reflected.clone());
        reflected.origin.position = Vec3::Z * 11.;
        robot.links[1].collisions.push(reflected);
        let mesh = TriangleMesh::new(vec![Vec3::X, Vec3::Y, Vec3::Z], vec![[0, 1, 2]]).unwrap();
        robot.attach_mesh(FILE, &mesh).unwrap();
        assert_eq!(surface(&robot, 0, 0).unwrap().vertices(), mesh.vertices());
        assert_eq!(
            surface(&robot, 1, 0).unwrap().vertices(),
            [Vec3::X * 2., Vec3::Y * 3., Vec3::Z * 4.]
        );
        let scaled = surface(&robot, 0, 2).unwrap();
        assert!(std::ptr::eq(scaled, surface(&robot, 1, 1).unwrap()));
        assert_eq!(
            scaled.vertices(),
            [-Vec3::X * 2., Vec3::Y * 3., Vec3::Z * 4.]
        );
        assert_eq!(scaled.faces(), [[0, 1, 2]]);
        assert_eq!(samples(&robot, 1, 1), mesh.vertices());
    }

    #[test]
    fn edited_public_samples_or_scale_invalidate_the_surface() {
        let mut robot = robot();
        let mesh = repeated(1);
        robot.attach_mesh(FILE, &mesh).unwrap();
        let snapshot = robot.clone();
        let shape = &mut robot.links[0].collisions[0].shape;
        let Shape::Mesh { vertices, .. } = shape else {
            unreachable!()
        };
        vertices[0] = Vec3::Z;
        assert!(surface(&robot, 0, 0).is_none());
        assert!(surface(&snapshot, 0, 0).is_some());
        assert!(surface(&robot, 1, 0).is_some());
        robot.attach_mesh(FILE, &mesh).unwrap();
        assert!(surface(&robot, 0, 0).is_some());
        let Shape::Mesh { scale, .. } = &mut robot.links[0].collisions[0].shape else {
            unreachable!()
        };
        *scale = Vec3::new(1e-200, 1e-200, 1.);
        assert!(surface(&robot, 0, 0).is_none());
        // Finite scaled samples are legal even when the triangle area
        // underflows. Other instances can still use their own surfaces.
        assert_eq!(robot.attach_mesh(FILE, &mesh).unwrap(), 3);
        assert_eq!(samples(&robot, 0, 0), mesh.vertices());
        assert!(surface(&robot, 0, 0).is_none());
        assert!(surface(&robot, 1, 0).is_some());
    }

    #[test]
    fn oversized_replacement_releases_old_topology_without_losing_samples() {
        let mut robot = robot();
        robot.attach_mesh(FILE, &repeated(1)).unwrap();
        robot.attach_mesh(FILE, &repeated(2)).unwrap();
        assert_eq!(surface(&robot, 1, 0).unwrap().faces().len(), 2);
        let huge = repeated(CollisionMesh::MAX_ELEMENTS + 1);
        assert_eq!(robot.attach_mesh(FILE, &huge).unwrap(), 3);
        for id in 0..2 {
            assert_eq!(samples(&robot, id, 0), huge.vertices());
            assert!(surface(&robot, id, 0).is_none());
        }
    }

    #[test]
    fn global_face_limit_counts_unique_scales_and_reuses_replaced_capacity() {
        let mut robot = robot();
        let mut instance = robot.links[0].collisions[0].clone();
        robot.links[0].collisions.push(instance.clone());
        let Shape::Mesh { scale, .. } = &mut instance.shape else {
            unreachable!()
        };
        scale.x = 3.;
        robot.links[0].collisions.push(instance);
        let large = repeated(MAX_MESH_SAMPLES / 4 + 1);
        robot.attach_mesh("a.obj", &large).unwrap();
        robot.attach_mesh(FILE, &large).unwrap();
        // File order in the links assigns two surfaces to FILE.
        assert!(surface(&robot, 0, 1).is_some());
        assert!(surface(&robot, 0, 0).is_some());
        assert!(surface(&robot, 0, 2).is_some());
        assert!(surface(&robot, 0, 3).is_some());
        assert!(surface(&robot, 1, 0).is_none());
        assert_eq!(samples(&robot, 1, 0), large.vertices());
        robot.attach_mesh("a.obj", &repeated(1)).unwrap();
        robot.attach_mesh(FILE, &large).unwrap();
        assert!(surface(&robot, 1, 0).is_some());
    }

    #[test]
    fn scale_overflow_on_second_instance_does_not_replace_first() {
        let mut robot = robot();
        let mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]).unwrap();
        robot.attach_mesh(FILE, &mesh).unwrap();
        let huge = TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X * f64::MAX, Vec3::Y],
            vec![[0, 1, 2]],
        )
        .unwrap();
        assert!(robot.attach_mesh(FILE, &huge).is_err());
        for id in 0..2 {
            assert_eq!(samples(&robot, id, 0), mesh.vertices());
            assert_eq!(surface(&robot, id, 0).unwrap().faces(), mesh.faces());
        }
    }

    #[test]
    fn budget_counts_instances_and_releases_replaced_samples() {
        let mut robot = robot();
        let mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]).unwrap();
        let Shape::Mesh { vertices, .. } = &mut robot.links[0].collisions[1].shape else {
            unreachable!();
        };
        vertices.resize(MAX_MESH_SAMPLES - 5, Vec3::ZERO);
        assert!(robot.attach_mesh(FILE, &mesh).is_err());
        assert!(samples(&robot, 0, 0).is_empty());
        assert!(samples(&robot, 1, 0).is_empty());
        assert_eq!(robot.attach_mesh("a.obj", &mesh).unwrap(), 3);
        assert_eq!(robot.attach_mesh(FILE, &mesh).unwrap(), 3);
    }
}
