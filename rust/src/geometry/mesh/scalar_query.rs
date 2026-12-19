//! Single-step scalar Bullet contact generation for box and cylinder children.
use super::CollisionMesh;
use crate::geometry::{Contact, ManifoldPoint, MeshContactOptions, TrianglePair};
use crate::math::{Frame, Vec3};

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
        let mut contacts = Vec::new();
        for face in self.faces() {
            let pair = TrianglePair {
                triangle: face.map(|i| self.vertices()[i]),
                mesh_frame,
                primitive_frame,
                half: Vec3::new(x, y, z),
                cylinder,
                mesh_first,
                mesh_margin: mesh_margin.into(),
                primitive_margin: primitive_margin.into(),
            };
            if !pair.valid(threshold) {
                return None;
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
            let normal = n.normalized();
            contacts.push(Contact {
                normal,
                point_a: p - normal * f64::from(em),
                point_b: q + normal * f64::from(ep),
                depth: refreshed.distance + f64::from(em) + f64::from(ep),
                effective_radius: 0.1,
            });
        }
        Some(contacts)
    }
}
