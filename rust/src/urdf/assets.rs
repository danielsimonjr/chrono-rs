//! Resolve URDF collision meshes from caller-supplied triangle data.
use super::{Result, Robot, Shape};
use crate::{math::Vec3, surface::TriangleMesh};
use std::collections::BTreeSet;

use super::collision::MAX_MESH_SAMPLES;

impl Robot {
    /// Attach or replace all collision meshes with this exact URDF filename.
    /// No file or package lookup is performed. Return the number of distinct
    /// positions per instance, ordered by first encounter in the face list.
    ///
    /// Positions remain in asset coordinates. Each instance applies its own
    /// scale and origin when sampled. The robot may hold at most 250,000
    /// samples across all mesh instances. Errors leave every instance intact.
    pub fn attach_mesh(&mut self, filename: &str, mesh: &TriangleMesh) -> Result<usize> {
        let mut available = MAX_MESH_SAMPLES;
        let mut instances = 0;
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
                    continue;
                }
                super::collision::validate_scale(*scale)?;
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
        let bits = |v: f64| if v == 0. { 0 } else { v.to_bits() };
        let mut seen = BTreeSet::new();
        let mut samples = Vec::new();
        for &index in mesh.faces().iter().flatten() {
            let p = mesh.vertices()[index];
            if !seen.insert([bits(p.x), bits(p.y), bits(p.z)]) {
                continue;
            }
            if samples.len() >= limit {
                return Err("mesh sample limit exceeded".into());
            }
            if !Vec3::new(p.x * largest.x, p.y * largest.y, p.z * largest.z).is_finite() {
                return Err("scaled collision mesh vertex overflow".into());
            }
            samples.push(p);
        }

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
        assert!(robot.attach_mesh("A.obj", &mesh).is_err());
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
