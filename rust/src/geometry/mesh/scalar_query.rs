//! Single-step scalar Bullet contact generation for box and cylinder children.
use super::CollisionMesh;
use crate::geometry::scalar::{Transform, V};
use crate::geometry::{Contact, ManifoldPoint, MeshContactOptions, TrianglePair};
use crate::math::{Frame, Vec3};

struct Bounds {
    min: V,
    max: V,
}

impl Bounds {
    // Both cbtBoxShape and cbtCylinderShape use cbtTransformAabb.
    fn primitive(frame: &Transform, outer: V) -> Self {
        let [x, y, z] = frame
            .rows
            .map(|V(x, y, z)| V(x.abs(), y.abs(), z.abs()).dot(outer));
        let extent = V(x, y, z);
        Self {
            min: frame.origin - extent,
            max: frame.origin + extent,
        }
    }

    fn overlaps_triangle(&self, [a, b, c]: [V; 3], envelope: f32, sweep: f32) -> bool {
        // cbtChTriangleShape::getAabb applies the two offsets separately.
        // Touching bounds are included by both the tree and the leaf test.
        let axis = |x: f32, y: f32, z: f32, lo: f32, hi: f32| {
            x.min(y).min(z) - envelope - sweep <= hi && x.max(y).max(z) + envelope + sweep >= lo
        };
        axis(a.0, b.0, c.0, self.min.0, self.max.0)
            && axis(a.1, b.1, c.1, self.min.1, self.max.1)
            && axis(a.2, b.2, c.2, self.min.2, self.max.2)
    }
}

impl CollisionMesh {
    pub(crate) fn scalar_query(
        &self,
        mesh_frame: Frame,
        primitive_frame: Frame,
        half: Vec3,
        cylinder: bool,
        options: MeshContactOptions,
    ) -> Option<Vec<Contact>> {
        // Bullet dispatches compounds with their triangle children first.
        let mesh_first = self.faces().len() > 1 || options.mesh_first?;
        let (a, b) = if mesh_first {
            (mesh_frame, primitive_frame)
        } else {
            (primitive_frame, mesh_frame)
        };
        let em = options.mesh_envelope as f32;
        let ep = options.primitive_envelope as f32;
        let sweep = options.sweep as f32;
        let rounding = options.rounding as f32;
        let mesh_margin = sweep + em;
        let primitive_margin = rounding + ep;
        let threshold = f64::from(0.3 * mesh_margin.min(primitive_margin));
        let report_margin = f64::from(sweep) + f64::from(rounding);

        // Both Bullet constructors install the default margin, adjust it
        // to the smallest dimension, then accept Chrono's full margin.
        // Preserve each subtraction and restoration in scalar precision.
        let outer = [half.x, half.y, half.z].map(|x| x as f32 + ep);
        let safe = 0.1 * outer.into_iter().fold(f32::INFINITY, f32::min);
        let [x, y, z] = outer.map(|s| f64::from(s - 0.04 + 0.04 - safe + safe - primitive_margin));
        let half = Vec3::new(x, y, z);
        // cbtCompoundCollisionAlgorithm first queries the local child tree,
        // then tests each candidate in world space. Single faces dispatch
        // directly to the convex solver and do not use either child test.
        let compound = if self.faces().len() > 1 {
            let mesh = Transform::new(mesh_frame)?;
            let primitive = Transform::new(primitive_frame)?;
            let outer = V::narrow(half) + V(primitive_margin, primitive_margin, primitive_margin);
            let local = Bounds::primitive(&mesh.inverse_product(&primitive), outer);
            let world = Bounds::primitive(&primitive, outer);
            Some((mesh, local, world))
        } else {
            None
        };
        let mut contacts = Vec::new();
        for face in self.faces() {
            let pair = TrianglePair {
                triangle: face.map(|i| self.vertices()[i]),
                mesh_frame,
                primitive_frame,
                half,
                cylinder,
                mesh_first,
                mesh_margin: mesh_margin.into(),
                primitive_margin: primitive_margin.into(),
            };
            if !pair.valid(threshold) {
                return None;
            }
            if let Some((mesh, local, world)) = &compound {
                let triangle = pair.triangle.map(V::narrow);
                if !local.overlaps_triangle(triangle, em, sweep)
                    || !world.overlaps_triangle(triangle.map(|v| mesh.apply(v)), em, sweep)
                {
                    continue;
                }
            }
            let Some(hit) = pair.scalar_contact(threshold) else {
                continue;
            };
            let cached =
                ManifoldPoint::from_world(a, b, hit.point_a, hit.point_b, hit.normal_on_b)?;
            let refreshed = cached.refresh(a, b, threshold, report_margin)?;
            if !refreshed.reported {
                continue;
            }
            // The solver always receives mesh first. Undo only the collision
            // envelopes, retaining the physical sweep and rounded corners.
            let (p, q, n) = if mesh_first {
                (refreshed.point_a, refreshed.point_b, -hit.normal_on_b)
            } else {
                (refreshed.point_b, refreshed.point_a, hit.normal_on_b)
            };
            // ChCollisionSystemBullet uses ChVector3::Normalize before envelope removal.
            let normal = n * n.norm_squared().sqrt().recip();
            contacts.push(Contact {
                normal,
                point_a: p - normal * f64::from(em),
                point_b: q + normal * f64::from(ep),
                depth: refreshed.distance + f64::from(em) + f64::from(ep),
                effective_radius: 0.1,
            });
        }
        // A two-leaf Bullet DBVT visits the second child first (LIFO).
        if self.faces().len() == 2 {
            contacts.reverse();
        }
        Some(contacts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn rotated_child_needs_both_local_and_world_bounds() {
        // A broad triangle and a small box, separated along the plane normal.
        // At 45 degrees the projection onto every coordinate axis overlaps.
        for plane_in_world in [false, true] {
            let rotation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_4);
            let mesh = Transform::new(Frame::new(Vec3::new(1., 2., 3.), rotation)).unwrap();
            let mut triangle = [V(-2., -2., 0.), V(2., -2., 0.), V(0., 2., 0.)];
            let mut primitive = Transform::new(Frame::IDENTITY).unwrap();
            let offset = V(0., 0., 0.5);
            if plane_in_world {
                triangle = triangle.map(|p| mesh.inverse_rotate(p));
                primitive.origin = mesh.origin + offset;
            } else {
                primitive.origin = mesh.apply(offset);
            }
            let half = V(0.1, 0.2, 0.1);
            let local = Bounds::primitive(&mesh.inverse_product(&primitive), half);
            let world = Bounds::primitive(&primitive, half);
            let vertices = triangle.map(|v| mesh.apply(v));
            assert_eq!(local.overlaps_triangle(triangle, 0., 0.), plane_in_world);
            assert_eq!(world.overlaps_triangle(vertices, 0., 0.), !plane_in_world);
            assert!(local.overlaps_triangle(triangle, 0.1, 0.4));
            assert!(world.overlaps_triangle(vertices, 0.1, 0.4));
        }
    }
}
